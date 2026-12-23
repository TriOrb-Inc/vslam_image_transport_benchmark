"""時刻付き姿勢の検証、基準画像との照合、評価用 TUM と全受信履歴の保存。"""
from __future__ import annotations

from collections import Counter
from contextlib import ExitStack
import csv
import json
import math
from pathlib import Path
import threading
from typing import NamedTuple

from .run_results import display_path


POSE_TYPES = {
    "pose": "geometry_msgs/msg/PoseStamped",
    "pose_covariance": "geometry_msgs/msg/PoseWithCovarianceStamped",
    "odometry": "nav_msgs/msg/Odometry",
    "transform": "geometry_msgs/msg/TransformStamped",
}
NS = 1_000_000_000
MAX_REFERENCE_STAMPS = 250_000
FIELDS = ("run_id", "phase", "header_stamp_ns", "source_stamp_ns", "received_monotonic_ns",
          "frame_id", "child_frame_id", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw",
          "match", "valid", "reason")


def _extract(msg, message_type):
    if message_type == "transform":
        p, q = msg.transform.translation, msg.transform.rotation
    else:
        pose = msg.pose if message_type == "pose" else msg.pose.pose
        p, q = pose.position, pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    stamp = msg.header.stamp
    reason = ""
    if stamp.sec < 0 or not 0 <= stamp.nanosec < NS:
        reason = "invalid_stamp"
    elif not all(map(math.isfinite, values)):
        reason = "non_finite"
    elif abs(math.hypot(*values[3:]) - 1) > 1e-6:
        reason = "invalid_quaternion"
    return stamp.sec * NS + stamp.nanosec, values, reason


def valid_pose(msg, message_type: str) -> bool:
    return not _extract(msg, message_type)[2]


class _Image(NamedTuple):
    phase: str
    source: int
    sent: int | None


class _Selection:
    """For TUM, keep one frame pair and a strictly increasing sequence of source stamps."""

    def __init__(self):
        self.frames = None
        self.last = None
        self.saved_stamps = set()
        self.excluded = Counter()

    def check(self, image, frames, invalid, match):
        reason = invalid
        if not reason:
            if match != "matched":
                reason = match
            elif image.phase == "preparation":
                reason = "preparation"
            elif image.source < 0:
                reason = "invalid_source_stamp"
            elif self.frames is not None and frames != self.frames:
                reason = "frame_changed"
            elif image.source in self.saved_stamps:
                reason = "duplicate"
            elif self.last is not None and image.source < self.last:
                reason = "out_of_order"
        if reason:
            self.excluded[reason] += 1
        else:
            self.frames = frames
            self.last = image.source
            self.saved_stamps.add(image.source)
        return reason


class PoseLog:
    """共有の姿勢購読から初回定位判定と照合を行う。ROS のメッセージ本体は保持しない。"""

    def __init__(self, directory: Path, run_id: str, settings: dict, save_poses: bool,
                 reference_topic: str, message_type: str, *, reserved: bool = False):
        self._ros_type = POSE_TYPES[message_type]
        self._message_type = message_type
        self._run_id = run_id
        self._settings = settings
        self._reference = reference_topic
        self._lock = threading.Lock()
        self._closed = False
        self._error = None
        self._images: dict[int, _Image | None] = {}
        self._reference_ranges = {}
        self._selection = _Selection()
        self._received = 0
        self._trajectory = None
        self._files = ExitStack()
        self._spool = self._rows = self._stamps = None
        mode = settings.get("initial_pose", {}).get("mode", "off")
        self._phase = "main" if mode == "off" else "preparation"
        self._active = save_poses or mode != "off"
        self._directory = directory if save_poses or mode == "repeat" else None
        if self._directory is None:
            return
        if not reserved:
            directory.mkdir(parents=True, exist_ok=False)
        elif directory.is_symlink() or any(p.name != "resources" for p in directory.iterdir()):
            raise FileExistsError(f"姿勢ログの保存先を確認してください。{directory}")
        try:
            if save_poses:
                self._spool = self._files.enter_context(
                    (directory / ".observations.tmp").open("x+", encoding="utf-8", newline=""))
                self._rows = csv.writer(self._spool)
                self._metadata("recording", {})
            if mode == "repeat":
                output = self._files.enter_context(
                    (directory / "image_stamps.csv").open("x", encoding="utf-8", newline=""))
                self._stamps = csv.writer(output)
                self._stamps.writerow(("topic", "phase", "source_stamp_ns", "header_stamp_ns"))
        except Exception:
            self._files.close()
            raise

    def image(self, topic: str, header_stamp_ns: int, source_stamp_ns: int, phase: str,
              sent_monotonic_ns: int | None = None) -> None:
        if not self._active:
            return
        with self._lock:
            if self._closed:
                return
            if self._stamps is not None:
                try:
                    self._stamps.writerow((topic, phase, source_stamp_ns, header_stamp_ns))
                except OSError as exc:
                    self._error = f"画像時刻の保存に失敗しました。{exc}"
                    self._stamps = None
            if topic != self._reference:
                return
            self._phase = phase
            if self._spool is None and phase == "main":
                # Wait-only runs need no per-frame storage after localization.
                return
            interval = self._reference_ranges.setdefault(
                phase, dict(first_source_stamp_ns=str(source_stamp_ns), count=0))
            interval["last_source_stamp_ns"] = str(source_stamp_ns)
            interval["count"] += 1
            if header_stamp_ns in self._images:
                self._images[header_stamp_ns] = None  # ambiguous even if the source stamps agree
            elif len(self._images) >= MAX_REFERENCE_STAMPS:
                self._error = f"基準画像の照合上限（{MAX_REFERENCE_STAMPS}件）を超えました。"
            else:
                self._images[header_stamp_ns] = _Image(phase, source_stamp_ns, sent_monotonic_ns)

    def _match(self, stamp, received):
        if stamp not in self._images:
            return None, "unmatched"
        image = self._images[stamp]
        if image is None:
            return None, "ambiguous_source"
        if image.sent is not None and received < image.sent:
            return None, "before_source"
        return image, "matched"

    def pose(self, msg, received_monotonic_ns: int) -> tuple[str, int] | None:
        """Return the reference's phase and original stamp. Timing handles late/duplicate poses."""
        if not self._active:
            return None
        stamp, values, invalid = _extract(msg, self._message_type)
        frames = msg.header.frame_id, getattr(msg, "child_frame_id", "")
        with self._lock:
            if self._closed:
                return None
            self._received += 1
            image, match = self._match(stamp, received_monotonic_ns)
            if self._spool is None and image is None:
                return None
            reason = self._selection.check(image, frames, invalid, match)
            if self._rows is not None:
                try:
                    self._rows.writerow((stamp, received_monotonic_ns, self._phase, *frames, invalid,
                                         *(format(value, ".17g") for value in values)))
                except OSError as exc:
                    self._error = f"姿勢の保存に失敗しました。{exc}"
                    self._rows = None
            if image and reason in ("", "preparation", "duplicate", "out_of_order"):
                return image.phase, image.source
            return None

    def _export(self):
        # DDS may deliver the estimate before the observer's image callback. A later
        # image may also make a formerly unique stamp ambiguous. Resolve both races
        # in reception order, streaming the small observation rows from disk.
        self._spool.seek(0)
        selected = _Selection()
        pending = self._directory / ".trajectory.tmp"
        with ((self._directory / "observations.csv").open("x", encoding="utf-8", newline="") as output,
              pending.open("x", encoding="ascii") as tum):
            rows = csv.writer(output)
            rows.writerow(FIELDS)
            for stamp, received, phase, parent, child, invalid, *values in csv.reader(self._spool):
                image, match = self._match(int(stamp), int(received))
                reason = selected.check(image, (parent, child), invalid, match)
                source = image.source if image else None
                rows.writerow((self._run_id, image.phase if image else phase, stamp, source,
                               received, parent, child, *values, match, int(not invalid), reason))
                if not reason:
                    sec, nsec = divmod(source, NS)
                    tum.write(f"{sec}.{nsec:09d} {' '.join(values)}\n")
        if selected.saved_stamps:
            path = self._directory / "trajectory.txt"
            path.hardlink_to(pending)
            self._trajectory = display_path(path)
        pending.unlink()
        self._selection = selected
        Path(self._spool.name).unlink()

    def _snapshot(self):
        has_output = self._spool is not None and (not self._closed or self._trajectory is not None)
        return dict(directory=display_path(self._directory) if self._directory else None,
                    message_type=self._message_type, error=self._error, received=self._received,
                    saved=len(self._selection.saved_stamps) if has_output else 0,
                    trajectory_file=self._trajectory, excluded=dict(self._selection.excluded))

    def snapshot(self):
        with self._lock:
            return self._snapshot()

    def _metadata(self, state, metrics):
        frames = self._selection.frames
        metadata = dict(self._snapshot(), schema_version=1, run_id=self._run_id, state=state,
                        settings=self._settings, ros_type=self._ros_type, reference_topic=self._reference,
                        frame_id=frames[0] if frames else None, child_frame_id=frames[1] if frames else None,
                        units=dict(position="m", quaternion="xyzw", tum_time="source_seconds",
                                   received_time="monotonic_ns"),
                        reference_images=self._reference_ranges,
                        image_stamps_file="image_stamps.csv" if self._stamps else None,
                        initial_pose_metrics=metrics)
        pending = self._directory / ".metadata.tmp"
        with pending.open("x", encoding="utf-8") as f:
            json.dump(metadata, f, ensure_ascii=False, indent=2, allow_nan=False)
        pending.replace(self._directory / "metadata.json")

    def close(self, state: str, initial_pose_metrics: dict) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            try:
                with self._files:
                    if self._rows is not None:
                        self._export()
            except (OSError, csv.Error) as exc:
                self._error = f"姿勢ログの出力に失敗しました。{exc}"
            finally:
                self._images.clear()
            if self._spool is not None:
                try:
                    self._metadata("error" if self._error else state, initial_pose_metrics)
                except OSError as exc:
                    self._error = f"姿勢ログのメタデータ保存に失敗しました。{exc}"
