"""Receive H.264 on a SLAM host and republish its original raw Image topic."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import tempfile
import uuid

from .transport import worker_executable
from .dds import shm_environment


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, help="FFMPEGPacket topic, e.g. /camera/image/ffmpeg")
    parser.add_argument("--output", required=True, help="Decoded sensor_msgs/Image topic")
    parser.add_argument("--shm-kib", type=int, help="Fast DDS SHM segment per decoder in KiB (512–131072)")
    parser.add_argument("--stats-output", type=Path, help="Keep receiver counters as an atomically updated JSON file")
    args = parser.parse_args()
    topic = re.compile(r"/[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*\Z")
    if not topic.fullmatch(args.input) or not topic.fullmatch(args.output) or args.input == args.output:
        parser.error("inputとoutputには異なる有効な絶対topic名を指定してください。")
    executable = worker_executable()
    with tempfile.TemporaryDirectory(prefix="benchmark-receiver-") as directory:
        root = Path(directory)
        stats_path = args.stats_output.resolve() if args.stats_output else root / "stats.json"
        stats_path.parent.mkdir(parents=True, exist_ok=True)
        config = {
            "mode": "decoder", "node_name": "benchmark_receiver_" + uuid.uuid4().hex[:12],
            "input_topic": args.input, "output_topic": args.output,
            "stats_path": str(stats_path), "ready_path": str(root / "ready"),
            "drain_path": str(root / "drain"),
        }
        path = root / "config.json"
        path.write_text(json.dumps(config), encoding="utf-8")
        try:
            overrides = shm_environment(root, args.shm_kib)
        except ValueError as exc:
            parser.error(str(exc))
        process = subprocess.Popen([executable, str(path)], start_new_session=True,
                                   env={**os.environ, **overrides})
        def stop(signum, _frame):
            try:
                os.killpg(process.pid, signum)
            except ProcessLookupError:
                pass
        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)
        try:
            return process.wait()
        finally:
            if process.poll() is None:
                stop(signal.SIGTERM, None)
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    stop(signal.SIGKILL, None)
                    process.wait(timeout=2)


if __name__ == "__main__":
    raise SystemExit(main())
