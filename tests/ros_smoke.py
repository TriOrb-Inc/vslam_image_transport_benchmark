#!/usr/bin/env python3
"""Exercise real Jazzy playback, DDS remapping, preview, and player shutdown.

Run inside the image, on an isolated ROS domain:
    docker compose run --rm -e ROS_DOMAIN_ID=89 benchmark python3 tests/ros_smoke.py
Add --bag /app/assets/rosbag/example.db3 to also replay an existing bag read-only.
This file is intentionally not a pytest module; ROS is only needed when invoked.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys
import tempfile
import time


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "backend"))

SOURCE = "/benchmark_smoke/source"
TARGET = "/benchmark_smoke/output"
IMAGE_TYPE = "sensor_msgs/msg/Image"
FIRST_STAMP_NS = 1_700_000_000_000_000_000
FRAME_INTERVAL_NS = 50_000_000
FRAME_COUNT = 20


def create_bag(directory: Path) -> Path:
    """Write a small bag with predictable pixels and recorded header timestamps."""
    import rosbag2_py
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Image

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(directory), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    try:
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=0, name=SOURCE, type=IMAGE_TYPE, serialization_format="cdr",
        ))
        for index in range(FRAME_COUNT):
            stamp = FIRST_STAMP_NS + index * FRAME_INTERVAL_NS
            message = Image()
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 10**9)
            message.header.frame_id = "smoke_camera"
            message.height, message.width = 24, 32
            message.encoding, message.step = "mono8", 32
            message.data = bytes([index]) * (32 * 24)
            writer.write(SOURCE, serialize_message(message), stamp)
    finally:
        writer.close()
    # Test the supplied assets' standalone .db3 shape, without relying on metadata.
    return next(directory.glob("*.db3"))


class Observer:
    """A separate ROS context verifies the published message independently of preview."""

    def __init__(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Image

        self.context = Context()
        rclpy.init(context=self.context, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("image_benchmark_smoke_observer", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.messages = []
        self.subscription = self.node.create_subscription(
            Image, TARGET, self._receive, qos_profile_sensor_data,
        )

    def _receive(self, message):
        # Bound retained image memory across successive playback checks.
        if len(self.messages) < 64:
            self.messages.append(message)

    def tick(self):
        self.executor.spin_once(timeout_sec=0.05)

    def close(self):
        self.executor.shutdown(timeout_sec=2)
        self.node.destroy_node()
        self.context.shutdown()


def wait_until(label, predicate, observer, timeout, runtime=None):
    """Poll with a deadline, keep receiving ROS messages, and emit useful failure logs."""
    deadline = time.monotonic() + timeout
    next_progress = time.monotonic() + 5
    while time.monotonic() < deadline:
        observer.tick()
        if predicate():
            return
        if runtime is not None and runtime.status()["state"] == "error":
            raise AssertionError(f"{label}: {json.dumps(runtime.status(), ensure_ascii=False)}")
        if time.monotonic() >= next_progress:
            print(f"Waiting: {label}", flush=True)
            next_progress = time.monotonic() + 5
    details = json.dumps(runtime.status(), ensure_ascii=False) if runtime else ""
    raise AssertionError(f"Timed out after {timeout}s: {label}. {details}")


def process_group_gone(pid):
    """Check the complete ros2 CLI process group, including the native player child."""
    try:
        os.killpg(pid, 0)
    except ProcessLookupError:
        return True
    return False


def assert_preview(runtime, target):
    import cv2
    import numpy as np

    jpeg = runtime.preview(target)
    assert jpeg and jpeg.startswith(b"\xff\xd8"), f"Missing JPEG preview for {target}"
    decoded = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    assert decoded is not None and decoded.size > 0, f"Invalid JPEG for {target}"


def check_finished(runtime, observer, bag, mappings, timeout):
    state = runtime.start(bag, bag.name, mappings, rate=1.0, publish_clock=False)
    pid = state["pid"]
    assert pid, "Player did not expose its process ID"
    wait_until("natural bag completion", lambda: runtime.status()["state"] == "finished",
               observer, timeout, runtime)
    state = runtime.status()
    assert state["pid"] is None
    for stream in state["streams"]:
        assert stream["received_frames"] > 0, f"No DDS image received: {stream}"
        assert_preview(runtime, stream["target"])
    wait_until("native player process group exit", lambda: process_group_gone(pid), observer, 5)
    print("PASS: natural completion, DDS image reception, decoded JPEG, process exit", flush=True)


def check_synthetic(runtime, observer, bag, timeout):
    mappings = [{"source": SOURCE, "target": TARGET, "type": IMAGE_TYPE}]
    check_finished(runtime, observer, bag, mappings, timeout)
    assert observer.messages, "Independent subscriber did not receive the remapped image"
    for message in observer.messages:
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        index, remainder = divmod(stamp - FIRST_STAMP_NS, FRAME_INTERVAL_NS)
        assert remainder == 0 and 0 <= index < FRAME_COUNT, "Recorded header stamp changed"
        assert message.header.frame_id == "smoke_camera"
        assert (message.width, message.height, message.step, message.encoding) == (32, 24, 32, "mono8")
        assert bytes(message.data) == bytes([index]) * (32 * 24), "Published pixels changed"
    print("PASS: independent subscriber confirms remapping and unchanged headers/pixels", flush=True)

    # Slow this short fixture so stop is exercised while playback is still active.
    state = runtime.start(bag, bag.name, mappings, rate=0.1, publish_clock=False)
    pid = state["pid"]
    wait_until("slow playback receives frames",
               lambda: runtime.status()["streams"][0]["received_frames"] >= 2,
               observer, timeout, runtime)
    assert runtime.status()["state"] == "playing", "Playback ended before stop was tested"
    assert not observer.node.get_publishers_info_by_topic(SOURCE), "Original source topic still publishes"
    stopped = runtime.stop()
    assert stopped["state"] == "stopped" and stopped["pid"] is None, stopped
    assert json.loads(Path(stopped["result_file"]).read_text())["run"]["state"] == "stopped"
    wait_until("stopped player process group exit", lambda: process_group_gone(pid), observer, 5)
    wait_until("stopped output publisher disappears",
               lambda: not observer.node.get_publishers_info_by_topic(TARGET), observer, 5)
    print("PASS: stop interrupts playback, removes publishers, and reaps the process group", flush=True)


def main():
    from benchmark.ros_runtime import RosRuntime

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, help="Also replay this existing .db3 or bag directory")
    parser.add_argument("--timeout", type=float, default=30, help="Seconds allowed per playback")
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error("--timeout must be positive")
    with tempfile.TemporaryDirectory(prefix="ros-benchmark-smoke-") as temporary:
        runtime = RosRuntime(results_dir=Path(temporary) / "runs")
        run_checks(runtime, args, Path(temporary))


def run_checks(runtime, args, root):
    from benchmark.catalog import BagCatalog

    available, error = runtime.availability()
    if not available:
        raise SystemExit(error)
    print(f"ROS integration smoke: ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}", flush=True)
    observer = Observer()
    try:
        synthetic = create_bag(root / "synthetic")
        bag, = BagCatalog(root).list_bags()
        topic, = bag["topics"]
        assert (topic["width"], topic["height"], topic["encoding"]) == (32, 24, "mono8"), bag
        print("PASS: catalog reads image metadata before playback", flush=True)
        check_synthetic(runtime, observer, synthetic, args.timeout)
        if args.bag:
            path = args.bag.resolve(strict=True)
            catalog = BagCatalog(path.parent)
            bag_path, bag = catalog.resolve(path.name)
            mappings = [{"source": topic["name"], "target": f"/benchmark_smoke/actual/image_{index}",
                         "type": topic["type"]} for index, topic in enumerate(bag["topics"])]
            assert mappings, "The selected bag has no image topics"
            print(f"Checking existing bag read-only: {path.name}", flush=True)
            check_finished(runtime, observer, bag_path, mappings, args.timeout)
        print("ROS integration smoke passed.", flush=True)
    finally:
        try:
            runtime.close()
        finally:
            observer.close()


if __name__ == "__main__":
    main()
