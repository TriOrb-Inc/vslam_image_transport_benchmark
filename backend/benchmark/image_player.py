"""ROS image playback with a controllable boundary before the measured run.

The native player remains in use when initial localization is disabled. Here
we index only row IDs and timestamps, so advancing to the next camera set does
not require sending (or reading the pixels of) the intervening images.
"""

from __future__ import annotations

from contextlib import ExitStack
from dataclasses import dataclass
import heapq
from itertools import islice
from pathlib import Path
import sqlite3
import struct
import threading
import time
from typing import Callable

from .catalog import BagCatalog


_SECOND = 1_000_000_000
_CLOCK_PERIOD_NS = _SECOND // 40
_STAMP = {b"\x00\x00": struct.Struct(">iI"), b"\x00\x01": struct.Struct("<iI")}


@dataclass(frozen=True, slots=True)
class Frame:
    source: str
    stamp_ns: int       # Original sensor acquisition time (header.stamp).
    timestamp_ns: int   # Bag record time, used only for playback and /clock.
    row_id: int
    file_index: int = 0


ImageCallback = Callable[[Frame, int], None]


def _stamp_ns(header: bytes, source: str) -> int:
    # Both Image and CompressedImage start with Header. CDR encapsulation is
    # four bytes, followed by a signed seconds field and unsigned nanoseconds.
    codec = _STAMP.get(header[:2])
    if len(header) < 12 or codec is None:
        raise ValueError(f"{source} の画像のCDRヘッダーを読み取れません。")
    sec, nsec = codec.unpack_from(header, 4)
    if nsec >= _SECOND:
        raise ValueError(f"{source} の画像のheader.stampが不正です。")
    return sec * _SECOND + nsec


def _time_parts(stamp_ns: int) -> tuple[int, int]:
    sec, nsec = divmod(stamp_ns, _SECOND)
    if not -(2**31) <= sec < 2**31:
        raise ValueError("時刻の補正後にROSの時刻範囲を超えました。")
    return sec, nsec


def _order(frame: Frame) -> tuple[int, int, int]:
    return frame.timestamp_ns, frame.file_index, frame.row_id


class ImagePlayer:
    """One watcher thread owns the read-only bags and all ROS publishers."""

    def __init__(self, bag_path: Path, mappings: list[dict], publish_clock: bool,
                 cancelled: threading.Event, *, strict_stamps: bool = False) -> None:
        self._path = bag_path.resolve()
        self._mappings = mappings
        self._publish_clock = publish_clock
        self._cancelled = cancelled
        self._strict_stamps = strict_stamps
        self._resources = ExitStack()
        self._connections: list[sqlite3.Connection] = []
        self._frames: dict[str, list[Frame]] = {m["source"]: [] for m in mappings}
        self._cursor = dict.fromkeys(self._frames, 0)
        self._advance_target: int | None = None
        self._prepared: dict[str, set[int]] = {src: set() for src in self._frames}
        self._publishers = {}
        self._clock = None
        self._last_clock_ns = None

    def __enter__(self) -> ImagePlayer:
        try:
            self._index()
            if not self._cancelled.is_set():
                self._open_ros()
                self._cancelled.wait(2.0)  # Same discovery delay as ros2 bag play.
            return self
        except BaseException:
            self._resources.close()
            raise

    def __exit__(self, *exc) -> None:
        self._resources.close()

    def _index(self) -> None:
        files = BagCatalog(self._path.parent)._files(self._path)
        for file_index, path in enumerate(files):
            if self._cancelled.is_set():
                return
            db = sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)
            self._resources.callback(db.close)
            self._connections.append(db)
            db.execute("BEGIN")  # Keep the same snapshot for lookup and playback.
            topics = {key: name for key, name in db.execute("SELECT id,name FROM topics")
                      if name in self._frames}
            if not topics:
                continue
            params = ",".join("?" for _ in topics)
            for row_id, key, timestamp in db.execute(
                f"SELECT id,topic_id,timestamp FROM messages WHERE topic_id IN ({params})",
                tuple(topics),
            ):
                if self._cancelled.is_set():
                    return
                source = topics[key]
                with db.blobopen("messages", "data", row_id, readonly=True) as blob:
                    stamp = _stamp_ns(blob.read(12), source)
                self._frames[source].append(Frame(source, stamp, timestamp, row_id, file_index))
        for source, frames in self._frames.items():
            if not frames:
                raise ValueError(f"初期定位用の画像がありません。対象トピック {source}")
            frames.sort(key=_order)

    def _open_ros(self) -> None:
        import rclpy
        from rclpy.context import Context
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import CompressedImage, Image

        context = Context()
        rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
        self._resources.callback(context.try_shutdown)
        node = rclpy.create_node("image_transport_benchmark_player", context=context)
        self._resources.callback(node.destroy_node)
        for mapping in self._mappings:
            kind = Image if mapping["type"] == "sensor_msgs/msg/Image" else CompressedImage
            # Keep last 5, reliable, volatile, as in the native player's QoS file.
            self._publishers[mapping["source"]] = node.create_publisher(kind, mapping["target"], 5)
        if self._publish_clock:
            from rosgraph_msgs.msg import Clock

            self._clock = node.create_publisher(Clock, "/clock", 1)
            self._clock_message = Clock()

    def group(self, reference_source: str, advance: bool = False) -> list[Frame]:
        """Consume a complete camera set, leaving all cursors untouched on EOF."""
        if self._cancelled.is_set() or any(n == 0 for n in self.remaining_counts().values()):
            return []
        ref = self._frames[reference_source]
        start = self._cursor[reference_source]
        if advance:
            target = self._advance_target
            if target is None or ref[-1].stamp_ns < target:
                return []
            start = min(range(start, len(ref)), key=lambda i: abs(ref[i].stamp_ns - target))
        else:
            target = ref[start].stamp_ns
        stamp = ref[start].stamp_ns
        selected = {reference_source: start}
        for source, frames in self._frames.items():
            if source != reference_source:
                selected[source] = min(range(self._cursor[source], len(frames)),
                                       key=lambda i: abs(frames[i].stamp_ns - stamp))
        self._advance_target = target + 2 * _SECOND
        self._cursor = {source: i + 1 for source, i in selected.items()}
        return [self._frames[source][i] for source, i in selected.items()]

    def remaining_counts(self) -> dict[str, int]:
        return {src: len(frames) - self._cursor[src] for src, frames in self._frames.items()}

    def next_stamps(self) -> dict[str, int]:
        return {src: frames[self._cursor[src]].stamp_ns for src, frames in self._frames.items()
                if self._cursor[src] < len(frames)}

    def _payload(self, frame: Frame, offset_ns: int) -> bytes:
        db = self._connections[frame.file_index]
        data, = db.execute("SELECT data FROM messages WHERE id=?", (frame.row_id,)).fetchone()
        if not offset_ns:
            return data
        stamp = _STAMP[data[:2]].pack(*_time_parts(frame.stamp_ns + offset_ns))
        return b"".join((data[:4], stamp, memoryview(data)[12:]))

    def _tick(self, timestamp_ns: int) -> None:
        if self._clock is None or (self._last_clock_ns is not None and timestamp_ns <= self._last_clock_ns):
            return
        msg = self._clock_message
        msg.clock.sec, msg.clock.nanosec = _time_parts(timestamp_ns)
        self._clock.publish(msg)
        self._last_clock_ns = timestamp_ns

    def publish_group(self, group: list[Frame], offset_ns: int, on_image: ImageCallback) -> None:
        if self._cancelled.is_set():
            return
        # Validate and load the entire set before sending the first camera.
        if len(group) != len(self._frames) or {f.source for f in group} != self._frames.keys():
            raise ValueError("初期定位用の画像が全カメラ分揃っていません。")
        for frame in group:
            if frame.stamp_ns + offset_ns in self._prepared[frame.source]:
                raise ValueError(f"{frame.source} の初期定位画像で時刻が重複しました。")
        payloads = [self._payload(frame, offset_ns) for frame in group]
        self._tick(min(frame.timestamp_ns for frame in group) + offset_ns)
        for frame, payload in zip(group, payloads):
            stamp = frame.stamp_ns + offset_ns
            self._prepared[frame.source].add(stamp)
            on_image(frame, stamp)
            self._publishers[frame.source].publish(payload)

    def _check_stamps(self, offset_ns: int) -> None:
        for source, frames in self._frames.items():
            reserved = self._prepared[source]
            previous = max(reserved, default=None)
            for frame in islice(frames, self._cursor[source], None):
                stamp = frame.stamp_ns + offset_ns
                if stamp in reserved or (self._strict_stamps and previous is not None and stamp <= previous):
                    raise ValueError(f"{source} の画像時刻が重複または逆行し、準備画像と本編を区別できません。")
                previous = stamp

    def play_remaining(self, rate: float, offset_ns: int, on_image: ImageCallback) -> None:
        """Schedule from bag time, preserving recording jitter and inter-camera offsets."""
        self._check_stamps(offset_ns)
        streams = (islice(frames, self._cursor[src], None) for src, frames in self._frames.items())
        start_ns = None
        for frame in heapq.merge(*streams, key=_order):
            if self._cancelled.is_set():
                return
            payload = self._payload(frame, offset_ns)
            if start_ns is None:
                first_ns = frame.timestamp_ns
                start_ns = next_tick = time.monotonic_ns()
            due = start_ns + round((frame.timestamp_ns - first_ns) / rate)
            while not self._cancelled.is_set():
                now = time.monotonic_ns()
                if self._clock is not None and now >= next_tick:
                    virtual = first_ns + round((now - start_ns) * rate)
                    self._tick(min(virtual, frame.timestamp_ns) + offset_ns)
                    next_tick = now + _CLOCK_PERIOD_NS
                if now >= due:
                    break
                wake = min(due, next_tick) if self._clock is not None else due
                self._cancelled.wait((wake - now) / _SECOND)
            if self._cancelled.is_set():
                return
            on_image(frame, frame.stamp_ns + offset_ns)
            self._publishers[frame.source].publish(payload)
            self._cursor[frame.source] += 1
        if start_ns is not None:
            self._tick(frame.timestamp_ns + offset_ns)

    def wait_acked(self) -> None:
        from rclpy.duration import Duration

        deadline = time.monotonic() + 2.0
        for publisher in self._publishers.values():
            while not self._cancelled.is_set():
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError("画像配信の受信確認が2秒以内に完了しませんでした。")
                if publisher.wait_for_all_acked(Duration(seconds=min(0.1, remaining))):
                    break
