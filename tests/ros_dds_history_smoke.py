"""Run in the Jazzy image, in an isolated DDS domain. No external camera or SLAM needed."""
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Image

from benchmark.dds_history import DdsHistory


TOPIC = "/bench_dds_test/image"


def receiver():
    rclpy.init()
    node = rclpy.create_node("test_localizer")
    node.create_subscription(Image, TOPIC, lambda _: None, 100)
    print("ready", flush=True)
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)


def run(folder):
    slam = subprocess.Popen([sys.executable, __file__, "--receiver"], stdout=subprocess.PIPE, text=True,
                            env=dict(os.environ, FASTDDS_STATISTICS="HISTORY_LATENCY_TOPIC",
                                     FASTRTPS_DEFAULT_PROFILES_FILE="/app/web-ui/dds-history.xml"))
    monitor = DdsHistory([dict(source=TOPIC, target=TOPIC)], folder, print)
    try:
        assert slam.stdout.readline().strip() == "ready"
        rclpy.init()
        node = rclpy.create_node("test_benchmark")
        pub = node.create_publisher(Image, TOPIC, 20)
        node.create_subscription(Image, TOPIC, lambda _: None, 20)  # Like a local preview
        deadline = time.monotonic() + 5
        while pub.get_subscription_count() != 2 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert pub.get_subscription_count() == 2
        # Start the observer after a previous run. Its old history must not be replayed.
        pub.publish(Image())
        time.sleep(0.2)
        monitor.start()
        monitor.exclude_local(node)
        time.sleep(1.0)
        for phase, count in [("preparation_streams", 3), ("streams", 8)]:
            if phase == "streams":
                monitor.start_main()
            for _ in range(count):
                pub.publish(Image())
                time.sleep(0.03)
            deadline = time.monotonic() + 3
            while monitor.snapshot()[phase][0]["received_frames"] != count and time.monotonic() < deadline:
                time.sleep(0.02)
            result = monitor.snapshot()
            assert result[phase][0]["received_frames"] == count, result
        monitor.close()
        result = monitor.snapshot()
        assert result["state"] == "closed", result
        assert result["streams"][0]["received_frames"] == 8, result
        assert result["preparation_streams"][0]["received_frames"] == 3, result
        print("DDS history OK", result)
    finally:
        monitor.close()
        slam.terminate()
        slam.wait(timeout=5)
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    if "--receiver" in sys.argv:
        try:
            receiver()
        except ExternalShutdownException:
            pass
    else:
        with tempfile.TemporaryDirectory() as folder:
            run(Path(folder))
