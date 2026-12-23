"""Run in an isolated Jazzy container with --shm-size=256m and ROS_LOCALHOST_ONLY=1."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from fastapi.testclient import TestClient
from benchmark.app import create_app
import ros_smoke as bag


def receive():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node("slam_for_dds_settings_smoke")
    poses = node.create_publisher(PoseStamped, "/dds_test_pose", 50)

    def callback(image):
        pose = PoseStamped()
        pose.header = image.header
        pose.pose.orientation.w = 1.
        poses.publish(pose)

    node.create_subscription(Image, bag.TARGET, callback, 20)
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass


def trial(api, mode, wait, capacity, statistics, remote=True):
    config = dict(
        bag_id=api.get("/api/bags").json()["bags"][0]["id"],
        mode=mode, mappings=[dict(source=bag.SOURCE, target=bag.TARGET)],
        dds=dict(player_shm_kib=capacity, output_shm_kib=16384 if mode != "raw" else None,
                 statistics=statistics),
        delay=dict(delay_ms=0),
        timing=dict(enabled=True, topic="/dds_test_pose", message_type="pose", tail_ms=300),
        initial_pose=dict(mode="once" if wait else "off", timeout_sec=5),
    )
    response = api.post("/api/play", json=config)
    assert response.status_code == 200, response.text
    deadline = time.monotonic() + 30
    mapped = set()
    while time.monotonic() < deadline:
        for path in Path("/dev/shm").glob("fastrtps_*"):
            try:
                mapped.add(path.stat().st_size)
            except FileNotFoundError:
                pass
        status = api.get("/api/status").json()
        if status["state"] in ("finished", "stopped", "error"):
            break
        time.sleep(.08)
    run = api.get("/api/run-export").json()["run"]
    assert status["state"] == "finished", (status["error"], status["logs"])
    assert run["dds"] == config["dds"]
    assert run["dds_history"] == status["dds_history"]
    expected = bag.FRAME_COUNT - int(wait)
    print(mode, wait, capacity, statistics, sorted(mapped), run["dds_history"], flush=True)
    # Actual mapped files include transport metadata. Use a range rather than
    # an exact platform-specific header size.
    for kib in (capacity, config["dds"]["output_shm_kib"]):
        if kib:
            assert any(kib*1024 <= n < kib*1200 for n in mapped), (kib, mapped)
    if remote:
        assert run["timing_metrics"]["matched_poses"] == expected
    if not statistics:
        assert run["dds_history"] is None
        return
    history = run["dds_history"]
    assert history["state"] == "closed", history
    assert history["total"] == dict(expected_frames=expected, received_frames=expected if remote else None,
                                    reception_pct=100 if remote else None)
    if wait:
        assert history["preparation_total"] == dict(received_frames=1, expected_frames=1, reception_pct=100)


def main():
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        bag.create_bag(root / "sample")
        with TestClient(create_app(root, result_dir=root)) as api:
            node = subprocess.Popen([sys.executable, __file__, "receive"],
                                    env={**os.environ, "FASTDDS_STATISTICS": "HISTORY_LATENCY_TOPIC",
                                         "FASTRTPS_DEFAULT_PROFILES_FILE": "/app/web-ui/dds-history.xml"})
            try:
                time.sleep(1)
                trial(api, "raw", False, 16384, True)
                trial(api, "delay", True, 4096, True)
                trial(api, "raw", True, 8192, True)
                trial(api, "h264", False, None, True)
                trial(api, "raw", False, None, False)
            finally:
                node.terminate()
                node.wait(timeout=5)
            trial(api, "raw", False, 512, True, remote=False)


if __name__ == "__main__":
    if sys.argv[1:] == ["receive"]:
        receive()
    else:
        main()
