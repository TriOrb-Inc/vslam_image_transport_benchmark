"""Native rosbag2 playback and an independent, bounded ROS image preview.

ROS imports are deliberately lazy: bag discovery and the Web UI also work on a
machine without ROS. Waiting for localization uses a controlled image publisher.
"""

from __future__ import annotations

import copy
import importlib.util
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import threading
import time
import uuid
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Callable

from .counts import encoding_rates, frame_counts
from .dds import history_rates, shm_environment, validate_dds
from .initial_pose import InitialPose
from .pose_log import PoseLog
from .pose_topics import resolve_pose_type
from .run_results import DEFAULT_RESULTS_DIR, display_path, load_latest, prepare_run_directory, result_path, save_run
from .settings import DdsSettings, DelaySettings, H264Settings, InitialPoseSettings, TimingSettings
from .timing import TimingMonitor, TimingTrace


IMAGE_TYPE = "sensor_msgs/msg/Image"
COMPRESSED_IMAGE_TYPE = "sensor_msgs/msg/CompressedImage"


class _PreviewMonitor:
    """Subscribe to output topics; preview encoding never runs in the player."""

    def __init__(
        self,
        mappings: list[dict[str, str]],
        on_frame: Callable[[str, dict[str, Any], bytes | None], None],
        on_error: Callable[[str], None],
    ) -> None:
        import cv2
        import numpy as np
        import rclpy
        from cv_bridge import CvBridge
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import CompressedImage, Image

        self._cv2 = cv2
        self._np = np
        self._bridge = CvBridge()
        self._on_frame = on_frame
        self._on_error = on_error
        self._last_encoded: dict[str, float] = {}
        self._stop = threading.Event()
        self._context = Context()
        self._node = None
        self._executor = None
        self._thread = None
        try:
            rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
            self._node = rclpy.create_node(
                "image_transport_benchmark_preview", context=self._context
            )
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(self._node)
            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            self._subscriptions = []
            for mapping in mappings:
                msg_type = Image if mapping["type"] == IMAGE_TYPE else CompressedImage
                target = mapping["target"]
                self._subscriptions.append(
                    self._node.create_subscription(
                        msg_type,
                        target,
                        lambda msg, topic=target: self._receive(topic, msg),
                        qos,
                    )
                )
            self._thread = threading.Thread(
                target=self._spin, name="ros-image-preview", daemon=True
            )
            self._thread.start()
        except Exception:
            self.close()
            raise

    def _spin(self) -> None:
        try:
            while not self._stop.is_set() and self._context.ok():
                self._executor.spin_once(timeout_sec=0.1)
        except Exception as exc:
            if not self._stop.is_set():
                self._on_error(f"画像プレビューの購読が停止しました: {exc}")

    def _receive(self, topic: str, msg: Any) -> None:
        stamp = msg.header.stamp
        info = {
            "frame_id": msg.header.frame_id,
            "stamp_sec": stamp.sec + stamp.nanosec / 1_000_000_000,
            "stamp_ns": str(stamp.sec * 1_000_000_000 + stamp.nanosec),
            "last_received_at": time.time(),
        }
        if hasattr(msg, "encoding"):
            info.update(width=msg.width, height=msg.height, encoding=msg.encoding)
        else:
            info["encoding"] = msg.format

        now = time.monotonic()
        if now - self._last_encoded.get(topic, float("-inf")) < 0.25:
            self._on_frame(topic, info, None)
            return
        self._last_encoded[topic] = now
        jpeg = None
        try:
            if hasattr(msg, "encoding"):
                if msg.encoding.lower() in ("mono8", "8uc1", "mono16", "16uc1", "32fc1"):
                    pixels = self._bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
                else:
                    pixels = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            else:
                pixels = self._bridge.compressed_imgmsg_to_cv2(msg, desired_encoding="bgr8")
            if pixels is None or not pixels.size:
                raise ValueError("画像データが空です")
            info.update(width=int(pixels.shape[1]), height=int(pixels.shape[0]))
            if pixels.dtype == self._np.uint16:
                pixels = (pixels / 256).astype(self._np.uint8)
            elif pixels.dtype != self._np.uint8:
                pixels = self._np.nan_to_num(pixels)
                pixels = self._cv2.normalize(
                    pixels, None, 0, 255, self._cv2.NORM_MINMAX, self._cv2.CV_8U
                )
            scale = min(1.0, 640 / pixels.shape[1], 480 / pixels.shape[0])
            if scale < 1:
                pixels = self._cv2.resize(
                    pixels,
                    (max(1, round(pixels.shape[1] * scale)), max(1, round(pixels.shape[0] * scale))),
                    interpolation=self._cv2.INTER_AREA,
                )
            success, encoded = self._cv2.imencode(
                ".jpg", pixels, [self._cv2.IMWRITE_JPEG_QUALITY, 78]
            )
            if not success:
                raise ValueError("JPEGへの変換に失敗しました")
            jpeg = encoded.tobytes()
            info["preview_error"] = None
        except Exception as exc:
            # A codec failure must not affect ROS playback or other cameras.
            info["preview_error"] = str(exc)
        self._on_frame(topic, info, jpeg)

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=3)
        if self._executor is not None:
            try:
                self._executor.shutdown(timeout_sec=2)
            except Exception as exc:
                self._on_error(f"プレビューexecutor終了処理: {exc}")
            self._executor = None
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception as exc:
                self._on_error(f"プレビューノード終了処理: {exc}")
            self._node = None
        if self._context.ok():
            try:
                self._context.shutdown()
            except Exception as exc:
                self._on_error(f"ROS context終了処理: {exc}")


@dataclass
class _Run:
    temporary: tempfile.TemporaryDirectory
    dds_history: Any = None
    player_env: dict[str, str] = field(default_factory=dict)
    output_shm_kib: int | None = None
    process: subprocess.Popen | None = None
    monitor: _PreviewMonitor | None = None
    timing_monitor: TimingMonitor | None = None
    trace: TimingTrace | None = None
    pose_log: PoseLog | None = None
    initial: InitialPose | None = None
    tail_ms: int = 0
    frame_records: list[dict] | None = None
    records_lock: threading.Lock = field(default_factory=threading.Lock)
    stop_requested: threading.Event = field(default_factory=threading.Event)
    cancelled: threading.Event = field(default_factory=threading.Event)
    finished: threading.Event = field(default_factory=threading.Event)
    log_thread: threading.Thread | None = None
    watcher: threading.Thread | None = None
    transport: Any = None
    preparation_transport: Any = None
    transport_id: str = field(default_factory=lambda: uuid.uuid4().hex[:12])
    failure: str | None = None
    drain_timeout: float = 15.0
    started_monotonic: float = field(default_factory=time.monotonic)


class RosRuntime:
    """Own at most one player process, including its complete shutdown lifecycle."""

    _STOP_TIMEOUT = 5.0

    def __init__(self, results_dir: Path = DEFAULT_RESULTS_DIR) -> None:
        self._lock = threading.RLock()
        self._operation_lock = threading.RLock()
        self._session: _Run | None = None
        self._closed = False
        self._logs: deque[str] = deque(maxlen=80)
        self._previews: dict[str, bytes] = {}
        self._status = self._empty_status()
        self._results_dir = results_dir
        self._restored_details = {}
        previous = load_latest(results_dir)
        if previous:
            self._logs.extend(previous.pop("logs", []))
            # Keep potentially large traces out of the one-second status poll.
            for key in ("timing_trace", "frame_records"):
                if key in previous:
                    self._restored_details[key] = previous.pop(key)
            self._status.update(previous)

    @staticmethod
    def _empty_status() -> dict[str, Any]:
        return {
            "state": "idle",
            "bag_id": None,
            "rate": 1.0,
            "publish_clock": False,
            "error": None,
            "streams": [],
            "preview_enabled": False,
            "evaluations": [],
            "pid": None,
            "run_id": None,
            "result_file": None,
            "result_save_error": None,
            "mode": "raw",
            "delay": DelaySettings().dict(),
            "h264": H264Settings().dict(),
            "dds": DdsSettings().dict(),
            "dds_history": None,
            "timing": TimingSettings().dict(),
            "initial_pose": InitialPoseSettings().dict(),
            "initial_pose_metrics": None,
            "pose_log": None,
            "timing_metrics": None,
            "slam_counts": None,
            "transport": {"streams": [], "receiver_commands": []},
            "started_at": None,
            "finished_at": None,
            "elapsed_sec": 0.0,
        }

    @staticmethod
    def availability() -> tuple[bool, str | None]:
        if shutil.which("ros2") is None:
            return False, "ros2が見つかりません。ROS 2 Jazzyコンテナを起動してください。"
        for name in ("rclpy", "rosbag2_py", "sensor_msgs", "cv_bridge", "cv2"):
            try:
                found = importlib.util.find_spec(name)
            except (ImportError, ValueError, AttributeError):
                found = None
            if found is None:
                return False, f"ROS実行環境に {name} がありません。Dockerイメージを再ビルドしてください。"
        return True, None

    def status(self, *, details: bool = False) -> dict[str, Any]:
        with self._lock:
            result = copy.deepcopy(self._status)
            result["logs"] = list(self._logs)
            if details:
                result.update(self._restored_details)
            run = self._session
        if run is not None and result["state"] in ("starting", "playing", "draining", "stopping"):
            result["elapsed_sec"] = round(time.monotonic() - run.started_monotonic, 3)
            if run.transport is not None:
                try:
                    result["transport"] = run.transport.snapshot()
                except Exception as exc:
                    result["transport"]["telemetry_error"] = str(exc)
        if run is not None and run.initial is not None:
            result["initial_pose_metrics"] = run.initial.snapshot()
        if run is not None and run.pose_log is not None:
            result["pose_log"] = run.pose_log.snapshot()
        if run is not None and run.trace is not None:
            if details:
                result["timing_metrics"], result["timing_trace"] = run.trace.snapshot(details=True)
            else:
                result["timing_metrics"] = run.trace.snapshot()
        if details and run is not None and run.transport is not None:
            with run.records_lock:
                result["frame_records"] = (run.frame_records if run.frame_records is not None
                                           else self._frame_records(run))
        if run is not None and run.dds_history is not None:
            result["dds_history"] = run.dds_history.snapshot()
        history_rates(result)
        encoding_rates(result)
        result["frame_counts"] = frame_counts(result)
        return result

    def _save_result(self) -> None:
        """Called under _lock after final measurements or a diagnostic update."""
        path = result_path(self._results_dir, self._status["run_id"])
        # Restored legacy reports keep their original location on diagnostic updates.
        if self._session is None and self._status["result_file"] == display_path(self._results_dir / path.name):
            path = self._results_dir / path.name
        self._status.update(result_file=display_path(path), result_save_error=None)
        try:
            save_run(path, self.status(details=True))
        except Exception as exc:
            # Storage errors must never strand the watcher or change playback outcome.
            message = f"実験結果のJSONを自動保存できませんでした。{exc}"
            self._status.update(result_file=None, result_save_error=message)
            self._logs.append(message)

    def remember_evaluations(self, run_id: str, evaluations: list[dict]) -> None:
        # Keep /status, /run-export and subsequent counter imports in step with the report.
        with self._lock:
            if self._status["run_id"] == run_id:
                self._status["evaluations"] = evaluations

    def attach_counters(self, run_id: str, counters: dict) -> dict:
        with self._operation_lock:
            with self._lock:
                if not run_id or run_id != self._status["run_id"]:
                    raise ValueError("診断JSONの対象となる試行を確認してください。")
                if self._status["state"] not in ("finished", "stopped"):
                    raise ValueError("配信が終了してから診断JSONを読み込んでください。")
                remote = counters.get("external_receivers")
                if remote and (self._status["mode"] != "h264" or
                               self._status["h264"]["decoder"] != "external" or
                               set(remote) - {item["target"] for item in self._status["streams"]}):
                    raise ValueError("外部デコーダーを使った試行の配信先topicを指定してください。")
                self._status["slam_counts"] = dict(counters)
                self._save_result()
            return self.status()

    def _transport_error(self, run: _Run, message: str) -> None:
        """変換ノードが失敗した場合はbagを止め、成功扱いを防ぐ。"""
        if run.stop_requested.is_set() or run.finished.is_set():
            return
        with self._lock:
            if self._session is not run:
                return
            run.failure = message
            run.cancelled.set()
        self._log(run, message)
        if run.process is not None:
            self._signal_group(run.process, signal.SIGINT)

    def _make_transport(self, run: _Run, mappings, mode, delay, h264, *, preparation=False):
        """ROS依存を必要なモードだけで読み込み、単一実行に所有させる。"""
        from .transport import TransportSession
        return TransportSession(
            Path(run.temporary.name) / ("preparation" if preparation else "main"),
            mappings, mode, delay, h264,
            lambda message: self._log(run, message),
            lambda message: self._transport_error(run, message),
            session_id=run.transport_id,
            output_shm_kib=run.output_shm_kib,
            player_env=run.player_env,
        )

    @staticmethod
    def _frame_records(run):
        records = run.transport.frame_records()
        if run.initial and run.initial.offset_ns:
            for row in records:
                row["header_stamp_ns"] = row["stamp_ns"]
                row["stamp_ns"] = str(int(row["stamp_ns"]) - run.initial.offset_ns)
        return records

    def preview(self, topic: str) -> bytes | None:
        with self._lock:
            return self._previews.get(topic)

    def _log(self, run: _Run, message: str) -> None:
        with self._lock:
            if self._session is run:
                self._logs.append(message.rstrip()[:4096])

    def _frame(
        self, run: _Run, topic: str, info: dict[str, Any], jpeg: bytes | None
    ) -> None:
        with self._lock:
            if (self._session is not run or run.finished.is_set()
                    or (run.initial and not run.initial.measuring)):
                return
            for stream in self._status["streams"]:
                if stream["target"] == topic:
                    if run.initial and run.initial.main_stamp(int(info["stamp_ns"]), stream["source"]) is None:
                        return  # The preview JPEG can finish after the preparation phase.
                    stream["received_frames"] += 1
                    stream.update(info)
                    if jpeg is not None:
                        self._previews[topic] = jpeg
                        stream["preview_available"] = True
                    return

    def start(
        self,
        bag_path: Path,
        bag_id: str,
        mappings: list[dict[str, str]],
        rate: float = 1.0,
        publish_clock: bool = False,
        experiment: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        with self._operation_lock:
            if self._closed:
                raise RuntimeError("ROS実行環境は終了しています。")
            if self._session is not None and not self._session.finished.is_set():
                raise RuntimeError("すでに配信中です。停止してから再生してください。")
            available, error = self.availability()
            if not available:
                raise RuntimeError(error)
            if not mappings:
                raise ValueError("配信する画像トピックを選択してください。")

            options = experiment or {}
            mode = options.get("mode", "raw")
            if mode not in ("raw", "delay", "h264"):
                raise ValueError("配信モードが不正です。")
            delay = DelaySettings(**options.get("delay", {})).dict()
            h264 = H264Settings(**options.get("h264", {})).dict()
            dds = DdsSettings(**options.get("dds", {})).resolve(mode)
            external = mode == "h264" and h264["decoder"] == "external"
            validate_dds(dds, external=external)
            initial = InitialPoseSettings(**options.get("initial_pose", {})).dict()
            wait = initial["mode"] != "off"
            timing = TimingSettings(**options.get("timing", {})).resolve(mappings, mode, wait)
            receive = timing["enabled"] or timing["save_poses"] or wait
            if receive and timing["message_type"] == "auto":
                timing["requested_message_type"] = "auto"
                timing["message_type"] = resolve_pose_type(timing["topic"])
            if mode != "raw" and any(mapping["type"] != IMAGE_TYPE for mapping in mappings):
                raise ValueError("遅延・H.264モードにはraw Imageが必要です。")

            run_id = uuid.uuid4().hex
            try:
                folder = prepare_run_directory(self._results_dir, run_id)
            except OSError:
                # Preserve the existing retry on final save for temporarily unavailable storage.
                if (self._results_dir / run_id).exists() or (self._results_dir / run_id).is_symlink():
                    raise
                folder = None
            run = _Run(temporary=tempfile.TemporaryDirectory(prefix="image-benchmark-"))
            run.output_shm_kib = dds["output_shm_kib"]
            if wait:
                run.initial = InitialPose(initial, timing["reference_source"], run.cancelled)
            if timing["enabled"] or timing["save_poses"]:
                run.tail_ms = timing["tail_ms"]
            if mode == "delay":
                extra = max(delay["per_topic_delay_ms"].values(), default=0)
                run.drain_timeout += (delay["delay_ms"] + extra + delay["jitter_ms"]) / 1000
            with self._lock:
                self._session = run
                self._logs.clear()
                self._previews.clear()
                self._restored_details.clear()
                self._status = self._empty_status()
                self._status.update(
                    state="starting", bag_id=bag_id, rate=rate,
                    publish_clock=publish_clock,
                    run_id=run_id,
                    mode=mode, delay=delay, h264=h264, dds=dds, timing=timing, initial_pose=initial,
                    pose_qos={"reliability": "best_effort", "depth": 100, "durability": "volatile"}
                             if receive else None,
                    camera_numbers=options.get("camera_numbers", {}),
                    source_frame_rates=options.get("source_frame_rates", {}),
                    frame_rate_fallback_sources=options.get("frame_rate_fallback_sources", []),
                    expected_source_frames=options.get("expected_source_frames", {}),
                    started_at=datetime.now(timezone.utc).isoformat(),
                    ros_environment={name: os.environ.get(name, "") for name in (
                        "ROS_DISTRO", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "RMW_IMPLEMENTATION"
                    )},
                    static_peers_configured=bool(os.environ.get("ROS_STATIC_PEERS", "").strip()),
                    preview_enabled=not external,
                    streams=[
                        {
                            **mapping,
                            "expected_frames": options.get("expected_source_frames", {}).get(mapping["source"]),
                            "received_frames": None if external else 0,
                            "preview_available": False,
                            "preview_error": None,
                            "width": None,
                            "height": None,
                            "encoding": None,
                            "frame_id": None,
                            "stamp_sec": None,
                            "last_received_at": None,
                        }
                        for mapping in mappings
                    ],
                )
            try:
                work_dir = Path(run.temporary.name)
                run.player_env = shm_environment(work_dir, dds["player_shm_kib"])
                if dds["statistics"]:
                    from .dds_history import DdsHistory
                    run.dds_history = DdsHistory(mappings, work_dir, lambda msg: self._log(run, msg))
                    run.dds_history.start()
                player_mappings = mappings
                codec_options = {**h264, "frame_rates": options.get("source_frame_rates", {})}
                if mode != "raw":
                    if wait:
                        transport = run.preparation_transport = self._make_transport(
                            run, mappings, mode, delay, {**codec_options, "queue_policy": "fifo"}, preparation=True)
                    else:
                        transport = run.transport = self._make_transport(run, mappings, mode, delay, codec_options)
                    transport.start()
                    if run.failure:
                        raise RuntimeError(run.failure)
                    player_mappings = transport.player_mappings
                if not external:
                    run.monitor = _PreviewMonitor(
                        mappings,
                        lambda topic, info, jpeg: self._frame(run, topic, info, jpeg),
                        lambda message: self._log(run, message),
                    )
                if receive:
                    reference = next(m for m in player_mappings if m["source"] == timing["reference_source"])
                    if timing["enabled"]:
                        run.trace = TimingTrace(timing)
                    monitor_options = {}
                    if wait or timing["save_poses"]:
                        settings = {key: self._status[key] for key in (
                            "bag_id", "rate", "publish_clock", "mode", "delay", "h264", "dds", "timing",
                            "initial_pose", "pose_qos", "started_at")}
                        settings["mappings"] = mappings
                        run.pose_log = PoseLog(self._results_dir / run_id, run_id,
                                               settings, timing["save_poses"], timing["reference_source"],
                                               timing["message_type"], reserved=folder is not None)
                        monitor_options = dict(initial=run.initial, pose_log=run.pose_log,
                                               on_error=lambda msg: self._transport_error(run, msg))
                    run.timing_monitor = TimingMonitor(reference, timing, run.trace, **monitor_options)
                    if not run.timing_monitor.wait_for_publisher():
                        self._log(run, f"姿勢トピック {timing['topic']} の接続を5秒以内に確認できませんでした。"
                                       "再生中も購読を続けます。")
                if run.dds_history is not None:
                    for observer in (run.monitor, run.timing_monitor):
                        if observer is not None:
                            run.dds_history.exclude_local(observer._node)
                    if not wait:
                        run.dds_history.start_main()
                if wait:
                    def replay():
                        from .image_player import ImagePlayer
                        from .isolated_player import IsolatedPlayer
                        args = (bag_path, player_mappings, publish_clock, run.cancelled)
                        strict = initial["mode"] == "repeat"
                        source = (IsolatedPlayer(*args, strict_stamps=strict, environment=run.player_env)
                                  if run.player_env else ImagePlayer(*args, strict_stamps=strict))
                        with source as player:
                            run.initial.play(player, run.pose_log, rate, lambda counts: self._begin_main(
                                run, counts, mappings, mode, delay, codec_options))
                else:
                    replay = None
                    self._start_native(run, bag_path, mappings, player_mappings, rate, publish_clock)
                with self._lock:
                    self._status.update(state="playing", pid=run.process.pid if run.process else None)
                run.watcher = threading.Thread(
                    target=self._watch, args=(run, replay), name="rosbag-lifecycle", daemon=True
                )
                run.watcher.start()
            except Exception as exc:
                try:
                    if run.process is not None:
                        self._terminate(run)
                finally:
                    try:
                        self._cleanup(run)
                    finally:
                        self._finish(run, failure=str(exc))
                raise RuntimeError(f"配信を開始できませんでした: {exc}") from exc
            return self.status()

    def _start_native(self, run, bag_path, mappings, player_mappings, rate, publish_clock):
        # JSON is also valid YAML and avoids another runtime dependency.
        qos_path = Path(run.temporary.name) / "qos.json"
        qos_path.write_text(
            json.dumps({
                mapping["source"]: {
                    "history": "keep_last", "depth": 5,
                    "reliability": "reliable", "durability": "volatile",
                }
                for mapping in mappings
            }),
            encoding="utf-8",
        )
        command = [
            "ros2", "bag", "play", str(bag_path), "--storage", "sqlite3",
            "--rate", str(rate), "--delay", "2",
            "--disable-keyboard-controls", "--read-ahead-queue-size", "20",
            "--wait-for-all-acked", "2000",
            "--qos-profile-overrides-path", str(qos_path),
        ]
        if publish_clock:
            command.extend(["--clock", "40"])
        command.extend(["--topics", *(mapping["source"] for mapping in mappings)])
        command.extend([
            "--remap",
            *(f"{mapping['source']}:={mapping['target']}" for mapping in player_mappings),
        ])
        environment = os.environ.copy()
        environment.update(run.player_env)
        environment.update(
            PYTHONUNBUFFERED="1", ROS_LOG_DIR=str(Path(run.temporary.name) / "ros-logs")
        )
        run.process = subprocess.Popen(
            command,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
            start_new_session=True,
            env=environment,
        )
        if run.failure:
            raise RuntimeError(run.failure)
        run.log_thread = threading.Thread(
            target=self._drain_logs, args=(run,), name="rosbag-output", daemon=True
        )
        run.log_thread.start()

    def _close_preparation(self, run):
        transport = run.preparation_transport
        if transport is not None:
            transport.close()
            run.preparation_transport = None
            with self._lock:
                self._status["preparation_transport"] = transport.snapshot()

    def _begin_main(self, run, counts, mappings, mode, delay, codec_options):
        self._log(run, "初回姿勢を確認しました。準備画像の送出完了後に本計測を開始します。")
        if run.preparation_transport is not None:
            run.preparation_transport.drain(run.drain_timeout, run.cancelled)
            self._close_preparation(run)
            if run.cancelled.is_set():
                return
            # Fresh workers keep codec/GOP, queue and bandwidth stats independent.
            # The same private image topics keep the publisher and observer connected.
            run.transport = self._make_transport(run, mappings, mode, delay, codec_options)
            run.transport.start()
            if run.cancelled.wait(2):  # Match DDS peers before the first measured image.
                return
        with self._lock:
            self._status["expected_source_frames"] = counts
            for stream in self._status["streams"]:
                stream["expected_frames"] = counts[stream["source"]]
        if run.dds_history is not None:
            # Raw playback keeps the same writer across both phases. Give
            # asynchronous history notices a chance to arrive before switching.
            if mode == "raw" and run.cancelled.wait(0.2):
                return
            run.dds_history.start_main()

    def _drain_logs(self, run: _Run) -> None:
        try:
            if run.process.stdout is not None:
                for line in run.process.stdout:
                    self._log(run, line)
        except (OSError, ValueError):
            pass

    def _cleanup(self, run: _Run) -> None:
        if run.dds_history is not None:
            try:
                run.dds_history.close()
            except Exception as exc:
                self._log(run, f"DDS統計の終了処理に失敗しました。{exc}")
        if run.timing_monitor is not None:
            try:
                run.timing_monitor.close()
            except Exception as exc:
                run.failure = run.failure or f"姿勢購読の終了処理に失敗しました: {exc}"
            run.timing_monitor = None
        try:
            self._close_preparation(run)
        except Exception as exc:
            run.failure = run.failure or f"準備用変換ノードの終了処理に失敗しました: {exc}"
        if run.transport is not None:
            try:
                run.transport.close(abort=True)
            except Exception as exc:
                run.failure = run.failure or f"変換ノードの終了処理に失敗しました: {exc}"
                self._log(run, run.failure)
            finally:
                try:
                    snapshot = run.transport.snapshot()
                    with self._lock:
                        if self._session is run:
                            self._status["transport"] = snapshot
                except Exception as exc:
                    self._log(run, f"変換ノードの最終計測値取得: {exc}")
                with run.records_lock:
                    try:
                        records = getattr(run.transport, "frame_records", None)
                        run.frame_records = self._frame_records(run) if records else []
                    except (OSError, ValueError) as exc:
                        run.frame_records = []
                        run.failure = run.failure or f"フレーム記録の読み出しに失敗しました: {exc}"
        if run.monitor is not None:
            try:
                run.monitor.close()
            except Exception as exc:
                self._log(run, f"プレビュー終了処理: {exc}")
            run.monitor = None
        if run.log_thread is not None and run.log_thread.is_alive():
            run.log_thread.join(timeout=2)
        if run.process is not None and run.process.stdout is not None:
            try:
                run.process.stdout.close()
            except OSError as exc:
                self._log(run, f"プレイヤーログ終了処理: {exc}")
        try:
            run.temporary.cleanup()
        except OSError as exc:
            self._log(run, f"一時ファイル削除: {exc}")

    def _watch(self, run: _Run, replay=None) -> None:
        return_code = None
        failure = None
        try:
            if replay is not None:
                replay()
                return_code = 0
            while return_code is None:
                try:
                    return_code = run.process.wait(timeout=0.2)
                    break
                except subprocess.TimeoutExpired:
                    if run.failure:
                        self._terminate(run)
            if return_code == 0 and run.transport is not None and not run.stop_requested.is_set() and not run.failure:
                with self._lock:
                    if self._session is run:
                        self._status.update(state="draining", pid=None)
                self._log(run, "bag再生完了。変換・遅延キューの送出完了を待っています。")
                run.transport.drain(run.drain_timeout, run.stop_requested)
            if return_code == 0 and run.tail_ms and not run.cancelled.is_set():
                with self._lock:
                    if self._session is run and not run.stop_requested.is_set():
                        self._status.update(state="draining", pid=None)
                self._log(run, f"配信完了。姿勢の受信を{run.tail_ms} ms待ちます。")
                run.cancelled.wait(run.tail_ms / 1000)
        except Exception as exc:
            if not run.stop_requested.is_set():
                failure = str(exc)
            try:
                self._terminate(run)
            except Exception as terminate_error:
                failure = f"{failure}; プレイヤー終了処理: {terminate_error}"
        finally:
            try:
                self._cleanup(run)
            except Exception as exc:
                failure = f"{failure}; {exc}" if failure else str(exc)
            self._finish(run, return_code, failure)

    def _finish(self, run: _Run, return_code: int | None = None, failure: str | None = None) -> None:
        with self._lock:
            try:
                if self._session is not run:
                    return
                self._status["pid"] = None
                self._status["finished_at"] = datetime.now(timezone.utc).isoformat()
                self._status["elapsed_sec"] = round(time.monotonic() - run.started_monotonic, 3)
                if failure is not None or run.failure is not None:
                    self._status.update(state="error", error=failure or run.failure)
                elif run.stop_requested.is_set():
                    self._status["state"] = "stopped"
                elif return_code == 0:
                    self._status["state"] = "finished"
                else:
                    self._status.update(
                        state="error",
                        error=f"ros2 bag playが終了コード {return_code} で終了しました。ログを確認してください。",
                    )
                if run.initial is not None:
                    run.initial.finish(self._status["state"], self._status["error"])
                if run.pose_log is not None:
                    try:
                        run.pose_log.close(self._status["state"], run.initial.snapshot() if run.initial else {})
                        error = run.pose_log.snapshot()["error"]
                    except Exception as exc:
                        error = f"姿勢ログの保存に失敗しました。{exc}"
                    if error:
                        self._logs.append(error)
                        self._status.update(state="error", error=self._status["error"] or error)
                self._save_result()
            finally:
                # Observing a terminal state must also mean start() can succeed.
                run.finished.set()

    @staticmethod
    def _signal_group(process: subprocess.Popen, sig: signal.Signals) -> None:
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            pass

    def _terminate(self, run: _Run) -> None:
        if run.process is None or run.process.poll() is not None:
            return
        self._signal_group(run.process, signal.SIGINT)
        try:
            run.process.wait(timeout=self._STOP_TIMEOUT)
        except subprocess.TimeoutExpired:
            self._signal_group(run.process, signal.SIGKILL)
            run.process.wait(timeout=self._STOP_TIMEOUT)

    def stop(self) -> dict[str, Any]:
        with self._operation_lock:
            with self._lock:
                run = self._session
                if run is None or run.finished.is_set():
                    return self.status()
                run.stop_requested.set()
                run.cancelled.set()
                self._status["state"] = "stopping"
            self._terminate(run)
            # The watcher owns cleanup. Waiting prevents overlapping ROS contexts
            # or new players racing with the preceding player's subscriptions.
            run.finished.wait()
            return self.status()

    def close(self) -> None:
        with self._operation_lock:
            self.stop()
            self._closed = True
