"""End-to-end Jazzy / HTTP checks for gated playback, stamp restoration and pose capture.

Run in an isolated ROS domain. A synthetic estimator echoes the camera header,
so a missing, repeated or incorrectly shifted observation is easy to identify.
"""
import csv
import json
from pathlib import Path
import tempfile
import threading
import time

from fastapi.testclient import TestClient
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image

from benchmark.app import create_app
from benchmark.ros_runtime import RosRuntime
import ros_smoke as bag


def trial(client, mode, wait, cls, *, timing=True, save=True, outcome="finished"):
    target = f"/initial_smoke/{mode}_{wait}_{outcome}"
    node = rclpy.create_node("initial_smoke")
    pub = node.create_publisher(cls, target + "/pose", 50)
    images = []
    groups = 2 if wait in ("repeat", "advance") else int(wait != "off")

    def estimate(image):
        stamp = image.header.stamp
        images.append(stamp.sec * 10**9 + stamp.nanosec)
        msg = cls()
        msg.header = image.header
        if len(images) < groups or outcome != "finished":
            msg.header.stamp.nanosec += 1  # Valid pose for the wrong image.
        pub.publish(msg)

    node.create_subscription(Image, target, estimate, 20)
    stop = threading.Event()

    def spin():
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=.05)

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    try:
        candidates = client.get("/api/pose-topics").json()
        assert any(row["name"] == pub.topic_name for row in candidates["topics"]), candidates
        config = {
            "bag_id": client.get("/api/bags").json()["bags"][0]["id"],
            "mode": mode, "mappings": [{"source": bag.SOURCE, "target": target}],
            "publish_clock": True, "rate": 2,
            "initial_pose": {"mode": wait, "timeout_sec": .35 if outcome == "error" else 6},
            "timing": {"enabled": timing, "save_poses": save, "topic": pub.topic_name,
                       "message_type": "auto", "tail_ms": 300},
        }
        response = client.post("/api/play", json=config)
        assert response.status_code == 200, response.text
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            status = client.get("/api/status").json()
            if status["state"] in ("error", "finished", "stopped"):
                break
            if outcome == "stopped" and images:
                client.post("/api/stop")
            time.sleep(.05)
        run = client.get("/api/run-export").json()["run"]
        init = run["initial_pose_metrics"]
        print(mode, wait, run["state"], init, run["pose_log"], flush=True)
        assert run["state"] == outcome, run
        if outcome != "finished":
            assert init["state"] == ("timeout" if outcome == "error" else "stopped")
            assert run["pose_log"]["saved"] == 0 and not run["timing_metrics"]["source_frames"]
            assert len(images) == 1
            return
        start = {"off": 0, "once": 1, "repeat": 1, "advance": 11}[wait]
        original = [bag.FIRST_STAMP_NS + i * bag.FRAME_INTERVAL_NS for i in range(bag.FRAME_COUNT)]
        prepared = [original[0]] * groups
        shift = 10**9 if wait == "repeat" else 0
        if wait == "advance":
            prepared[1] = original[10]
        if wait == "repeat":
            prepared[1] += shift
        expected = original[start:]
        assert images == prepared + [stamp + shift for stamp in expected], images
        if init:
            assert init["state"] == "ready" and init["sent_groups"] == groups
            assert init["skipped_frames"] == (9 if wait == "advance" else 0)
        assert run["streams"][0]["expected_frames"] == len(expected)
        if timing:
            assert run["timing_metrics"]["matched_poses"] == len(expected), run["timing_metrics"]
            assert [int(p["stamp_ns"]) for p in run["timing_trace"]["poses"]] == expected
        else:
            assert run["timing_metrics"] is None
        if save:
            path = Path(run["pose_log"]["trajectory_file"])
            samples = path.read_text().splitlines()
            assert [int(line.split()[0].replace(".", "")) for line in samples] == expected
            with (path.parent / "observations.csv").open() as source:
                assert len(list(csv.DictReader(source))) == len(images)
            name = f"runs/{run['run_id']}/trajectory.txt"
            content = client.get("/api/evaluation-files/estimate/content", params={"name": name})
            assert content.text == path.read_text()
            assert json.loads((path.parent / "metadata.json").read_text())["saved"] == len(expected)
            if shift:
                assert (path.parent / "image_stamps.csv").is_file()
        if mode != "raw":
            assert run["preparation_transport"]["streams"][0]["sender"]["published_frames"] == groups
            assert [int(row["stamp_ns"]) for row in run["frame_records"]] == expected
            if mode == "h264":
                assert run["frame_records"][0]["keyframe"]
    finally:
        stop.set()
        thread.join(timeout=2)
        node.destroy_node()


if __name__ == "__main__":
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as root:
            folder = Path(root)
            bag.FRAME_INTERVAL_NS = 200_000_000
            bag.create_bag(folder / "images")
            runtime = RosRuntime(results_dir=folder / "runs")
            with TestClient(create_app(folder, runtime, result_dir=folder)) as api:
                trial(api, "h264", "repeat", PoseStamped)
                trial(api, "raw", "off", TransformStamped, timing=False)
                trial(api, "raw", "advance", PoseWithCovarianceStamped)
                trial(api, "delay", "once", Odometry)
                trial(api, "raw", "once", PoseStamped, timing=False, save=False)
                trial(api, "raw", "once", TransformStamped, outcome="error")
                trial(api, "raw", "repeat", PoseStamped, outcome="stopped")
    finally:
        rclpy.shutdown()
