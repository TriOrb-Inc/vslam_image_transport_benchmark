"""Separate localization images and their delayed replies from the measured run."""
from __future__ import annotations

import copy
import threading
import time

SECOND = 1_000_000_000


class InitialPose:
    def __init__(self, settings, reference, cancelled: threading.Event):
        self.mode = settings["mode"]
        self.timeout = settings["timeout_sec"]
        self.reference = reference
        self.cancelled = cancelled
        self._lock = threading.RLock()
        self._accepted = threading.Event()
        self._first_ns = None
        self._preparation = {}
        self._previous = set()
        self.measuring = False
        self.offset_ns = 0
        self._metrics = dict(state="starting", sent_groups=0, wait_ms=None, error=None,
                             groups=[], skipped_frames=0, skipped_by_source={},
                             first_pose_source_stamp_ns=None, first_pose_header_stamp_ns=None,
                             main_first_stamps_ns={}, stamp_offset_ns="0")

    def snapshot(self):
        with self._lock:
            result = copy.deepcopy(self._metrics)
            if result["state"] == "waiting":
                result["wait_ms"] = (time.monotonic_ns() - self._first_ns) / 1e6
            return result

    def finish(self, state, error=None):
        with self._lock:
            if self._metrics["state"] in ("starting", "waiting"):
                if self._first_ns is not None:
                    self._metrics["wait_ms"] = (time.monotonic_ns() - self._first_ns) / 1e6
                self._metrics.update(state=state, error=error)

    def observe_unmatched(self, stamp):
        # Some estimators keep publishing the last result while idle. Even if
        # replaying the same bag, that stamp cannot prove a new localization.
        with self._lock:
            if self._metrics["state"] in ("starting", "waiting") and len(self._previous) < 250_000:
                self._previous.add(stamp)

    def accept(self, header_ns, source_ns, received_ns):
        """Called only for valid poses matched to a published reference image."""
        with self._lock:
            if self._metrics["state"] != "waiting" or self.cancelled.is_set():
                return
            elapsed = received_ns - self._first_ns
            if (not 0 <= elapsed < self.timeout * SECOND or header_ns in self._previous
                    or header_ns not in self._preparation.get(self.reference, ())):
                return
            self._metrics.update(state="ready", wait_ms=elapsed / 1e6,
                                 first_pose_source_stamp_ns=str(source_ns),
                                 first_pose_header_stamp_ns=str(header_ns))
            self._accepted.set()

    def main_stamp(self, stamp, source=None):
        """Use original bag time for the timing trace, including out-of-order results."""
        with self._lock:
            if self.measuring and stamp not in self._preparation.get(source or self.reference, ()):
                return stamp - self.offset_ns
            return None

    def _send(self, player, group, log, original_counts):
        sent_ns = None

        def register(frame, stamp):
            nonlocal sent_ns
            now = time.monotonic_ns()
            with self._lock:
                if sent_ns is None:
                    sent_ns = now
                    if self._first_ns is None:
                        self._first_ns = now
                        self._metrics["state"] = "waiting"
                self._preparation.setdefault(frame.source, set()).add(stamp)
            log.image(frame.source, stamp, frame.stamp_ns, "preparation", sent_monotonic_ns=now)

        player.publish_group(group, self.offset_ns, register)
        if sent_ns is None:
            return
        with self._lock:
            m = self._metrics
            m["sent_groups"] += 1
            m["stamp_offset_ns"] = str(self.offset_ns)
            m["groups"].append(dict(
                sent_monotonic_ns=str(sent_ns),
                source_stamps_ns={f.source: str(f.stamp_ns) for f in group},
                header_stamps_ns={f.source: str(f.stamp_ns + self.offset_ns) for f in group}))
            consumed = m["sent_groups"] if self.mode == "advance" else 1
            remaining = player.remaining_counts()
            m["skipped_by_source"] = {s: total - remaining[s] - consumed
                                      for s, total in original_counts.items()}
            m["skipped_frames"] = sum(m["skipped_by_source"].values())
        return sent_ns

    def play(self, player, log, rate, begin_main):
        counts = player.remaining_counts()
        group = player.group(self.reference)
        if self.cancelled.is_set():
            return
        last = self._send(player, group, log, counts)
        interval = {"repeat": SECOND, "advance": 2 * SECOND}.get(self.mode)
        while not self.cancelled.is_set() and not self._accepted.is_set():
            now = time.monotonic_ns()
            remaining = self.timeout - (now - self._first_ns) / SECOND
            if remaining <= 0:
                message = f"初回の有効な姿勢を{self.timeout:g}秒以内に受信できませんでした。"
                with self._lock:
                    if self._accepted.is_set():
                        break
                    self.finish("timeout", message)
                raise TimeoutError(message)
            if interval is not None:
                if now - last >= interval:
                    if self.mode == "advance":
                        group = player.group(self.reference, advance=True)
                        if not group:
                            interval = None  # Short bag. Keep the original timeout.
                            continue
                    else:
                        self.offset_ns += SECOND
                    last = self._send(player, group, log, counts)
                    continue
                remaining = min(remaining, (last + interval - now) / SECOND)
            self._accepted.wait(min(0.05, remaining))
        if self.cancelled.is_set():
            return
        player.wait_acked()
        if self.cancelled.is_set():
            return
        begin_main(player.remaining_counts())
        if self.cancelled.is_set():
            return
        with self._lock:
            self._metrics["main_first_stamps_ns"] = {
                s: str(t) for s, t in player.next_stamps().items() if t is not None}
            self._previous.clear()
            self.measuring = True

        def register(frame, stamp):
            log.image(frame.source, stamp, frame.stamp_ns, "main",
                      sent_monotonic_ns=time.monotonic_ns())

        player.play_remaining(rate, self.offset_ns, register)
        if not self.cancelled.is_set():
            player.wait_acked()
