"""Own measured ROS transport workers independently of the rosbag player.

Each worker is a small C++ node. FFmpeg packets use the standard
ffmpeg_image_transport_msgs message, so the receiver may run on another host.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import threading
import time
from typing import Any, Callable
import uuid

from .dds import shm_environment


MAX_BACKLOG_MS = 30_000
MAX_FRAME_RECORDS = 100_000  # Per camera, in publish order.
MAX_RUN_RECORDS = 200_000


def worker_executable() -> str:
    """Resolve the installed ROS executable without starting a ROS node."""
    override = os.environ.get("BENCHMARK_TRANSPORT_EXECUTABLE")
    if override:
        candidate = Path(override)
    else:
        from ament_index_python.packages import get_package_prefix
        candidate = Path(get_package_prefix("benchmark_transport")) / "lib/benchmark_transport/stream_worker"
    if not candidate.is_file() or not os.access(candidate, os.X_OK):
        raise RuntimeError("benchmark_transport の実行ファイルがありません。Dockerイメージを再ビルドしてください。")
    return str(candidate)


def availability() -> tuple[bool, str | None]:
    try:
        worker_executable()
        return True, None
    except (ImportError, LookupError, OSError, RuntimeError) as exc:
        return False, f"遅延・H.264用ROSコンポーネントが利用できません: {exc}"


def receiver_configuration(mappings: list[dict[str, str]], h264: dict | None = None,
                           *, output_shm_kib: int | None = None) -> dict:
    """Return stable topics and commands that can be used before playback starts."""
    streams = [
        {"source": item["source"], "target": item["target"], "packet_topic": item["target"] + "/ffmpeg"}
        for item in mappings
    ]
    shm = ["--shm-kib", str(output_shm_kib)] if output_shm_kib else []
    return {
        "streams": streams,
        "receiver_commands": [shlex.join([
            "python3", "-m", "benchmark.receiver", "--input", stream["packet_topic"],
            "--output", stream["target"], *shm,
        ]) for stream in streams],
        "decoder": (h264 or {}).get("decoder", "local"),
    }


@dataclass
class _Worker:
    config: dict
    role: str
    index: int
    process: subprocess.Popen | None = None
    log_thread: threading.Thread | None = None
    draining: bool = False
    cached: dict = field(default_factory=dict)


class TransportSession:
    """Start, measure, drain and stop one experiment's camera transports."""

    def __init__(self, work_dir: Path, mappings: list[dict[str, str]], mode: str,
                 delay: dict, h264: dict, on_log: Callable[[str], None],
                 on_error: Callable[[str], None], *, session_id: str | None = None,
                 output_shm_kib: int | None = None, player_env: dict[str, str] | None = None):
        self.work_dir = Path(work_dir)
        self.mappings = [dict(item) for item in mappings]
        self.mode = mode
        self.delay = dict(delay)
        self.h264 = dict(h264)
        self._on_log = on_log
        self._on_error = on_error
        self._workers: list[_Worker] = []
        self._stop = threading.Event()
        self._watcher: threading.Thread | None = None
        self._failure: str | None = None
        self._lock = threading.RLock()
        self._id = session_id or uuid.uuid4().hex[:12]
        self.player_mappings = [
            {**item, "target": f"/benchmark/run_{self._id}/camera_{index}/image"}
            for index, item in enumerate(mappings)
        ]
        self._output_shm_kib = output_shm_kib
        self._player_env = dict(player_env or {})
        self._receiver = receiver_configuration(mappings, h264, output_shm_kib=output_shm_kib)
        # A single sender-side worker serializes all H.264 payloads onto the
        # existing public topics. With no cap the original direct path is used.
        self._limited = mode == "h264" and h264.get("bandwidth_kbps", 0) > 0
        bandwidth_streams = []
        selection = self._limited and h264.get("queue_policy", "fifo") != "fifo"
        selected_streams = []
        feedback = f"/benchmark/run_{self._id}/link_completed"
        for index, item in enumerate(mappings):
            if mode == "delay":
                jitter_mode = delay.get("jitter_mode", "independent")
                settings = {
                    "delay_ms": delay["delay_ms"] + delay.get("per_topic_delay_ms", {}).get(item["source"], 0),
                    "dispatch_mode": delay.get("dispatch_mode", "timer"),
                    "jitter_ms": delay["jitter_ms"], "jitter_mode": jitter_mode,
                    "seed": delay["seed"] if jitter_mode == "common" else (delay["seed"] + index) % 4294967296,
                    "queue_size": delay["queue_size"],
                    "max_buffer_bytes": int(delay["max_buffer_mb"] * 1024 * 1024) // len(mappings),
                }
                self._add_worker(index, "sender", "delay", self.player_mappings[index]["target"], item["target"], settings)
            elif mode == "h264":
                packet_topic = item["target"] + "/ffmpeg"
                if h264.get("decoder", "local") == "local":
                    self._add_worker(index, "receiver", "decoder", packet_topic, item["target"], {})
                # Phase is in encoded frames, not a delay or a shift of header.stamp.
                offset = (index * h264["gop_size"] // len(mappings)
                          if h264.get("keyframe_mode") == "staggered" else 0)
                self._receiver["streams"][index]["keyframe_offset"] = offset
                codec_settings = {**h264, "keyframe_offset": offset,
                                  "frame_rate": h264.get("frame_rates", {}).get(item["source"], 20.0)}
                settings = {"h264": codec_settings}
                if self._limited:
                    internal = self.player_mappings[index]["target"] + "/encoded"
                    bandwidth_streams.append({"input_topic": internal, "output_topic": packet_topic})
                    packet_topic = internal
                    settings["expected_receiver"] = f"benchmark_{self._id}_bandwidth_0"
                raw = self.player_mappings[index]["target"]
                if selection:
                    selected_streams.append({"input_topic": raw, "output_topic": raw + "/selected"})
                    raw += "/selected"
                self._add_worker(index, "sender", "encoder", raw, packet_topic, settings)
            else:
                raise ValueError(f"未知のtransport mode: {mode}")
        if self._limited:
            buffer_bytes = int(h264.get("max_buffer_mb", 256)) * 1024 * 1024
            if selection:
                self._add_worker(0, "selection", "selection", "", "", {
                    "streams": selected_streams, "feedback_topic": feedback,
                    "queue_policy": h264["queue_policy"], "max_wait_ms": h264.get("max_wait_ms", 200),
                    "sync_cameras": h264.get("sync_cameras", True), "max_buffer_bytes": buffer_bytes,
                })
            self._add_worker(0, "bandwidth", "bandwidth", "", "", {
                "streams": bandwidth_streams,
                "bandwidth_kbps": h264["bandwidth_kbps"],
                "max_buffer_bytes": buffer_bytes,
                **({"feedback_topic": feedback} if selection else {}),
                "max_backlog_ms": MAX_BACKLOG_MS,
            })

    def _add_worker(self, index: int, role: str, mode: str, input_topic: str,
                    output_topic: str, settings: dict) -> None:
        prefix = self.work_dir / f"{role}-{index}"
        config = {
            **settings, "mode": mode, "input_topic": input_topic, "output_topic": output_topic,
            "node_name": f"benchmark_{self._id}_{role}_{index}",
            "stats_path": str(prefix) + ".stats.json", "ready_path": str(prefix) + ".ready",
            "drain_path": str(prefix) + ".drain", "config_path": str(prefix) + ".json",
        }
        if role in ("sender", "bandwidth"):
            limit = MAX_RUN_RECORDS if role == "bandwidth" else min(MAX_FRAME_RECORDS, MAX_RUN_RECORDS // len(self.mappings))
            config.update(records_path=str(prefix) + ".frames.jsonl", max_frame_records=limit)
        self._workers.append(_Worker(config, role, index))

    def start(self) -> None:
        executable = worker_executable()
        self.work_dir.mkdir(parents=True, exist_ok=True)
        try:
            for worker in self._workers:
                Path(worker.config["config_path"]).write_text(json.dumps(worker.config), encoding="utf-8")
                env = {**os.environ, "ROS_LOG_DIR": str(self.work_dir / "transport-logs")}
                if worker.config["mode"] in ("delay", "decoder"):
                    env.update(shm_environment(self.work_dir, self._output_shm_kib))
                if worker.role == "selection":
                    # This second raw publisher is on the player's side of the codec.
                    env.update(self._player_env)
                worker.process = subprocess.Popen(
                    [executable, worker.config["config_path"]], stdin=subprocess.DEVNULL,
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                    encoding="utf-8", errors="replace", bufsize=1, start_new_session=True,
                    env=env,
                )
                worker.log_thread = threading.Thread(target=self._read_log, args=(worker,), daemon=True)
                worker.log_thread.start()
            deadline = time.monotonic() + 25
            while True:
                for worker in self._workers:
                    if worker.process.poll() is not None:
                        raise RuntimeError(self._process_error(worker))
                if all(Path(worker.config["ready_path"]).is_file() for worker in self._workers):
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError("ROS transportの起動が25秒以内に完了しませんでした。")
                self._stop.wait(0.05)
            self._check_sender_settings()
            if self.mode == "h264":
                connection_deadline = min(deadline, time.monotonic() + 10)
                senders = [worker for worker in self._workers if worker.role in ("selection", "sender", "bandwidth")]
                while not all(self._read_stats(worker).get("receiver_connected") for worker in senders):
                    for worker in self._workers:
                        if worker.process.poll() is not None:
                            raise RuntimeError(self._process_error(worker))
                    if time.monotonic() >= connection_deadline:
                        raise RuntimeError("H.264受信ノードへのDDS接続が10秒以内に成立しませんでした。受信コマンドを先に起動し、ROS_DOMAIN_IDとネットワーク設定を確認してください。")
                    self._stop.wait(0.05)
            self._watcher = threading.Thread(target=self._watch, name="transport-watch", daemon=True)
            self._watcher.start()
        except Exception:
            self.close()
            raise

    def _check_sender_settings(self) -> None:
        # Each worker writes its first stats snapshot before creating the ready file.
        # A stale native executable silently ignores unfamiliar configuration keys.
        if self.mode == "h264" and self.h264.get("keyframe_mode") == "staggered":
            key = "keyframe_offset"
        elif self.mode == "delay" and self.delay.get("dispatch_mode") == "immediate":
            key = "dispatch_mode"
        else:
            return
        for worker in self._workers:
            if worker.role != "sender":
                continue
            settings = worker.config["h264"] if self.mode == "h264" else worker.config
            actual = self._read_stats(worker).get(key)
            if actual != settings[key]:
                raise RuntimeError(
                    f"カメラ{worker.index + 1}の送信設定を確認できませんでした。"
                    f"{key} の指定値は {settings[key]}、実測値は {actual} です。"
                    "benchmark_transport を再ビルドしてください。"
                )

    def _read_log(self, worker: _Worker) -> None:
        try:
            for line in worker.process.stdout:
                self._on_log(f"[{worker.role}:{worker.index}] {line.rstrip()}")
        except (OSError, ValueError):
            pass

    def _read_stats(self, worker: _Worker) -> dict:
        with self._lock:
            try:
                value = json.loads(Path(worker.config["stats_path"]).read_text(encoding="utf-8"))
                if isinstance(value, dict):
                    worker.cached = value
            except (OSError, ValueError):
                pass
            return dict(worker.cached)

    def _process_error(self, worker: _Worker) -> str:
        details = self._read_stats(worker)
        return details.get("error") or f"{worker.role}[{worker.index}] が予期せず終了しました (code={worker.process.poll()})"

    def _watch(self) -> None:
        while not self._stop.wait(0.1):
            for worker in self._workers:
                code = worker.process.poll()
                if code is not None and (code != 0 or not worker.draining):
                    message = self._process_error(worker)
                    with self._lock:
                        if self._failure is not None:
                            return
                        self._failure = message
                    self._on_error(message)
                    return

    def snapshot(self) -> dict[str, Any]:
        result = {**self._receiver, "mode": self.mode, "error": self._failure}
        result["streams"] = [
            {**stream, "input_topic": self.player_mappings[index]["target"]}
            for index, stream in enumerate(self._receiver["streams"])
        ]
        for worker in self._workers:
            stats = self._read_stats(worker)
            if worker.role in ("selection", "bandwidth"):
                result[worker.role] = {key: value for key, value in stats.items() if key != "streams"}
                for stream, counters in zip(result["streams"], stats.get("streams", [])):
                    stream[worker.role] = counters
            else:
                result["streams"][worker.index][worker.role] = stats
        return result

    def frame_records(self) -> list[dict]:
        """Join encoder and link records by stream and packet PTS, even for repeated image stamps."""
        records = []
        packets = {}
        for worker in self._workers:
            if worker.role not in ("sender", "bandwidth"):
                continue
            path = Path(worker.config["records_path"])
            try:
                with path.open(encoding="utf-8") as frames:
                    for line in frames:
                        if not line.endswith("\n"):  # Incomplete write during playback or forced termination.
                            break
                        row = json.loads(line)
                        if worker.role == "sender":
                            row["source"] = self.mappings[worker.index]["source"]
                            records.append(row)
                            if self._limited:
                                packets[worker.index, row["pts"]] = row
                        else:
                            # The limiter is always created after all the encoders.
                            packet = packets.pop((row.pop("camera"), row.pop("pts")), None)
                            if packet is not None:
                                packet.update(row)
            except FileNotFoundError:
                continue
        return records

    def drain(self, timeout: float, stop_event: threading.Event) -> bool:
        """Stop after input settles and all queued/encoded frames are emitted.

        Drain raw selection with its feedback path intact, finish encoding,
        then drain the shared link and flush the decoders.
        A user stop interrupts the wait and is handled by the caller's cleanup.
        """
        deadline = time.monotonic() + timeout + (MAX_BACKLOG_MS / 1000 if self._limited else 0)
        if any(w.role == "selection" for w in self._workers):
            # One group may still be on the wire and another waiting to start.
            deadline += MAX_BACKLOG_MS / 1000
        for role in ("selection", "sender", "bandwidth", "receiver"):
            workers = [worker for worker in self._workers if worker.role == role]
            for worker in workers:
                worker.draining = True
                Path(worker.config["drain_path"]).touch()
            while workers:
                if stop_event.is_set():
                    return False
                if self._failure:
                    raise RuntimeError(self._failure)
                pending = []
                for worker in workers:
                    code = worker.process.poll()
                    if code is None:
                        pending.append(worker)
                    elif code != 0 or self._read_stats(worker).get("state") != "finished":
                        raise RuntimeError(self._process_error(worker))
                workers = pending
                if workers and time.monotonic() >= deadline:
                    raise RuntimeError("transportの残り画像の送出が期限内に完了しませんでした。")
                if workers:
                    stop_event.wait(0.05)
        return True

    def close(self, abort: bool = True) -> None:
        """Release every child, retaining final counters for later status calls."""
        self._stop.set()
        for worker in self._workers:
            self._read_stats(worker)
            if worker.process is not None and worker.process.poll() is None:
                try:
                    os.killpg(worker.process.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        deadline = time.monotonic() + 3
        for worker in self._workers:
            if worker.process is None:
                continue
            try:
                worker.process.wait(timeout=max(0.01, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(worker.process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                worker.process.wait(timeout=2)
            if worker.log_thread is not None:
                worker.log_thread.join(timeout=1)
            if worker.process.stdout is not None:
                worker.process.stdout.close()
            self._read_stats(worker)
        if self._watcher is not None and self._watcher is not threading.current_thread():
            self._watcher.join(timeout=1)
