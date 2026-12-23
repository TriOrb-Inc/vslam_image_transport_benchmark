"""撮影stampを識別子にし、送信ホストの単調時計上で配信と姿勢受信を照合する。"""
from __future__ import annotations

from collections import Counter
import threading
import time

import numpy as np

from .pose_log import valid_pose


MS = 1_000_000
MAX_EVENTS = 250_000
MAX_SAMPLES = 1_000_000


def _stats(milliseconds):
    if not len(milliseconds):
        return None
    median, p95 = np.percentile(milliseconds, [50, 95])
    return dict(count=len(milliseconds), mean=float(np.mean(milliseconds)), p50=float(median),
                p95=float(p95), max=float(np.max(milliseconds)))


def _series(first, last, period, samples, ages, arrivals, latencies):
    """Peak-preserving bins for the live chart; exports also carry the original events."""
    end = max(last, arrivals[-1] if arrivals else last)
    width = max(period, (end - first) // 400 + 1)
    bins = (end - first) // width + 1

    def peak(times, values):
        result = np.full(bins, -np.inf)
        if len(values):
            indices = (np.asarray(times, dtype=np.int64) - first) // width
            np.maximum.at(result, indices, values)
        return [float(v) if np.isfinite(v) else None for v in result]

    age = peak(samples[len(samples) - len(ages):], ages)
    delay = peak(arrivals, latencies)
    return [dict(t_ms=i * width / MS, aoi_ms=age[i], e2e_ms=delay[i]) for i in range(bins)]


class TimingTrace:
    """Keep only small events. Match at snapshot time even when callbacks race."""

    def __init__(self, settings):
        self.settings = settings
        self._images = []
        self._poses = []
        self._lock = threading.Lock()
        self._error = None

    def fail(self, message):
        with self._lock:
            self._error = message

    def _append(self, target, event):
        with self._lock:
            if len(target) >= MAX_EVENTS:
                self._error = f"計測上限（各{MAX_EVENTS}件）を超えました。記録を打ち切りました。"
                return
            target.append(event)

    def image(self, stamp_ns: int, sent_ns: int, fallback=False):
        self._append(self._images, (stamp_ns, sent_ns, fallback))

    def pose(self, stamp_ns: int, received_ns: int):
        self._append(self._poses, (stamp_ns, received_ns))

    def snapshot(self, details=False):
        with self._lock:
            images, poses, error = self._images.copy(), self._poses.copy(), self._error
        settings = self.settings
        # A repeated image stamp cannot uniquely identify an observation.
        counts = Counter(stamp for stamp, _, _ in images)
        starts = {stamp: sent for stamp, sent, _ in images if counts[stamp] == 1}
        first = min((sent for _, sent, _ in images), default=0)
        last = max((sent for _, sent, _ in images), default=0)
        matched = set()
        arrivals, latencies, updates, pose_records = [], [], [], []
        newest = None
        duplicates = unmatched = late = invalid_order = 0
        for stamp, received in poses:
            sent = starts.get(stamp)
            if sent is None or received < sent:
                unmatched += 1
                invalid_order += int(sent is not None)
                status = "unmatched" if sent is None else "before_source"
            elif stamp in matched:
                duplicates += 1
                status = "duplicate"
            else:
                matched.add(stamp)
                arrivals.append(received)
                latencies.append((received - sent) / MS)
                # Late results still have a latency. They never replace fresher information.
                if newest is not None and stamp < newest:
                    late += 1
                    status = "out_of_order"
                else:
                    newest = stamp
                    updates.append((received, sent))
                    status = "matched"
            if details:
                pose_records.append(dict(stamp_ns=str(stamp), received_monotonic_ns=str(received),
                                         match=status, e2e_ms=(received - sent) / MS
                                         if status in ("matched", "out_of_order") else None))

        # Do not let a long drain or the user-selected tail change the sampling window.
        period = settings["period_ms"] * MS
        size = (last - first) // period + 1 if images else 0
        if size > MAX_SAMPLES:
            size = MAX_SAMPLES
            error = f"AoIの集計を先頭{MAX_SAMPLES}周期に制限しました。集計周期を長くしてください。"
        samples = first + np.arange(size, dtype=np.int64) * period
        ages = np.array([], dtype=float)
        if updates:
            received, source = np.asarray(updates, dtype=np.int64).T
            indices = np.searchsorted(received, samples, side="right") - 1
            valid = indices >= 0
            ages = (samples[valid] - source[indices[valid]]) / MS
        metrics = dict(
            source_frames=len(images), ambiguous_source_frames=len(images) - len(starts),
            fallback_frames=sum(int(x[2]) for x in images),
            received_poses=len(poses), matched_poses=len(matched),
            unmatched_poses=unmatched, before_source_poses=invalid_order,
            duplicate_poses=duplicates, out_of_order_poses=late,
            without_pose_frames=len(starts) - len(matched),
            first_pose_ms=(updates[0][0] - first) / MS if updates else None,
            e2e_ms=_stats(latencies), aoi_ms=_stats(ages),
            update_interval_ms=_stats(np.diff([t for t, _ in updates]) / MS),
            series=_series(first, last, period, samples, ages, arrivals, latencies) if images else [],
            over_threshold_pct=float(np.mean(ages > settings["threshold_ms"]) * 100) if len(ages) else None,
            no_pose_samples=size - len(ages), sample_count=size, error=error,
        )
        if not details:
            return metrics
        trace = dict(
            images=[dict(stamp_ns=str(stamp), sent_monotonic_ns=str(sent),
                         origin="callback" if fallback else "dds") for stamp, sent, fallback in images],
            poses=pose_records, aoi_start_monotonic_ns=str(first) if images else None,
            period_ms=settings["period_ms"],
            aoi_ms=[None] * (size - len(ages)) + ages.tolist(),
        )
        return metrics, trace


class TimingMonitor:
    """Observe one pre-transport image topic and the returned estimate, independent of JPEG preview."""

    initial = pose_log = None

    def __init__(self, reference, settings, trace, *, initial=None, pose_log=None, on_error=None):
        import rclpy
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
        from nav_msgs.msg import Odometry
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Image, CompressedImage

        self.trace = trace
        self.initial = initial
        self.pose_log = pose_log
        self._on_error = on_error
        self._type = settings["message_type"]
        self._source = reference["source"]
        self._stop = threading.Event()
        self._context = Context()
        self._node = self._executor = self._thread = None
        rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        try:
            self._node = rclpy.create_node("benchmark_timing", context=self._context)
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(self._node)
            # The local bag player publishes reliable images. Losing a fragment of a
            # large frame here would also discard an otherwise valid pose match.
            if trace is not None or initial is None:
                self._node.create_subscription(
                    Image if reference["type"] == "sensor_msgs/msg/Image" else CompressedImage,
                    reference["target"], self._image,
                    QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
            pose_type = {"pose": PoseStamped, "pose_covariance": PoseWithCovarianceStamped,
                         "odometry": Odometry, "transform": TransformStamped}[self._type]
            self._pose_subscription = self._node.create_subscription(
                pose_type,
                settings["topic"], self._pose,
                QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
            self._thread = threading.Thread(target=self._spin, name="ros-timing", daemon=True)
            self._thread.start()
        except Exception:
            self.close()
            raise

    def wait_for_publisher(self, timeout=5.0):
        """Let DDS match an existing estimator before short bags can start playing."""
        deadline = time.monotonic() + timeout
        while not self._pose_subscription.get_publisher_count():
            remaining = deadline - time.monotonic()
            if remaining <= 0 or self._stop.wait(min(remaining, 0.05)):
                return False
        return True

    def _spin(self):
        try:
            while not self._stop.is_set() and self._context.ok():
                self._executor.spin_once(timeout_sec=0.05)
        except Exception as exc:
            if not self._stop.is_set():
                message = f"計測用の購読が停止しました: {exc}"
                if self.trace is not None:
                    self.trace.fail(message)
                if self._on_error is not None:
                    self._on_error(message)

    @staticmethod
    def _stamp(msg):
        s = msg.header.stamp
        return s.sec * 1_000_000_000 + s.nanosec

    def _image(self, msg, info):
        # rosbag2 and this observer run on the same host. Translate the local
        # DDS write time to monotonic time; header.stamp belongs to the old bag.
        wall = time.time_ns()
        now = time.monotonic_ns()
        source = info.get("source_timestamp") if isinstance(info, dict) else getattr(info, "source_timestamp", None)
        age = wall - source if source else -1
        valid = 0 <= age <= 10_000_000_000
        sent = now - age if valid else now
        stamp = self._stamp(msg)
        if self.initial is not None:
            # The controlled publisher registers every stamp before publishing.
            stamp = self.initial.main_stamp(stamp)
        elif self.pose_log is not None:
            self.pose_log.image(self._source, stamp, stamp, "main", sent_monotonic_ns=sent)
        if self.trace is not None and stamp is not None:
            self.trace.image(stamp, sent, not valid)

    def _pose(self, msg):
        now = time.monotonic_ns()
        stamp = self._stamp(msg)
        if self.pose_log is not None:
            matched = self.pose_log.pose(msg, now)
            if matched and matched[0] == "preparation":
                self.initial.accept(stamp, matched[1], now)
                return
            if (self.initial is not None and not self.initial.measuring and not matched
                    and valid_pose(msg, self._type)):
                self.initial.observe_unmatched(stamp)
        if self.trace is not None and valid_pose(msg, self._type):
            if self.initial is not None:
                stamp = self.initial.main_stamp(stamp)
            if stamp is not None:
                self.trace.pose(stamp, now)

    def close(self):
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2)
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=2)
        if self._node is not None:
            self._node.destroy_node()
        if self._context.ok():
            self._context.shutdown()
