"""ROS + HTTP regression for input clock, returned poses and per-run isolation.

Run inside the benchmark image on an isolated ROS domain. No external SLAM needed.
"""
import json
from pathlib import Path
import tempfile
import threading
import time

from fastapi.testclient import TestClient
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image

from benchmark.app import create_app
from benchmark.ros_runtime import RosRuntime
from ros_smoke import create_bag, SOURCE, FIRST_STAMP_NS, FRAME_INTERVAL_NS, FRAME_COUNT


def run(client, mode, kind):
    target = "/timing_smoke/" + mode
    pose_topic = target + "/pose"
    node = rclpy.create_node("timing_smoke_" + mode)
    cls = PoseStamped if kind == "pose" else Odometry
    pub = node.create_publisher(cls, pose_topic, 30)

    observed = []

    def estimate(image):
        stamp = image.header.stamp
        index = (stamp.sec * 10**9 + stamp.nanosec - FIRST_STAMP_NS) // FRAME_INTERVAL_NS
        observed.append((index, pub.get_subscription_count()))
        if 5 <= index < 11:
            return  # Simulate 300 ms during which the consumer gets no fixes.
        msg = cls()
        msg.header = image.header
        pub.publish(msg)

    node.create_subscription(Image, target, estimate, 20)
    stop = threading.Event()

    def spin():
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=.05)
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    try:
        bag = client.get("/api/bags").json()["bags"][0]
        config = {
            "bag_id": bag["id"], "mode": mode, "mappings": [{"source": SOURCE, "target": target}],
            "timing": {"enabled": True, "topic": pose_topic, "message_type": kind,
                       "period_ms": 10, "threshold_ms": 200, "tail_ms": 250},
            "delay": {"delay_ms": 100, "jitter_mode": "common"},
            "h264": {"bandwidth_kbps": 64},
        }
        response = client.post("/api/play", json=config)
        assert response.status_code == 200, response.text
        run_id = response.json()["run_id"]
        deadline = time.monotonic() + 22
        while time.monotonic() < deadline:
            status = client.get("/api/status").json()
            if status["state"] in ("error", "finished"):
                break
            time.sleep(.08)
        assert status["state"] == "finished", status
        report = Path(status["result_file"])
        assert json.loads(report.read_text())["run"]["slam_counts"] is None
        assert [frame for frame, _ in observed] == list(range(FRAME_COUNT)), observed
        assert all(connected for _, connected in observed), observed
        counts = dict(received_images=len(observed), synced_bundles=len(observed),
                      processed_bundles=len(observed), successful_poses=len(observed) - 6)
        result = client.post("/api/run-counters", json={"run_id": run_id, "counters": counts})
        assert result.status_code == 200, result.text
        run = client.get("/api/run-export").json()["run"]
        assert json.loads(report.read_text())["run"] == run
        metrics = run["timing_metrics"]
        assert run["run_id"] == run_id and run["slam_counts"]["processed_bundles"] == FRAME_COUNT
        assert metrics.pop("series")
        assert metrics["error"] is None, metrics
        assert metrics["source_frames"] == FRAME_COUNT, metrics
        assert metrics["matched_poses"] == FRAME_COUNT - 6 and not metrics["unmatched_poses"], metrics
        assert metrics["e2e_ms"]["count"] == FRAME_COUNT - 6 and metrics["aoi_ms"]["max"] >= 280, metrics
        assert metrics["over_threshold_pct"] > 0 and metrics["without_pose_frames"] == 6, metrics
        assert len(run["timing_trace"]["poses"]) == 14 and len(run["timing_trace"]["images"]) == 20
        assert len(run["timing_trace"]["aoi_ms"]) == metrics["sample_count"]
        if mode == "delay":
            assert metrics["e2e_ms"]["p50"] >= 99, metrics
        if mode != "raw":
            assert len(run["frame_records"]) == FRAME_COUNT
            assert run["frame_records"][0]["stamp_ns"] == str(FIRST_STAMP_NS)
        if mode == "h264":
            assert run["transport"]["bandwidth"]["published_frames"] == FRAME_COUNT
        print("PASS", mode, kind, metrics, flush=True)
    finally:
        stop.set()
        thread.join(timeout=2)
        node.destroy_node()


if __name__ == "__main__":
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as root:
            create_bag(Path(root) / "images")
            runtime = RosRuntime(results_dir=Path(root) / "runs")
            with TestClient(create_app(Path(root), runtime)) as client:
                for mode, kind in [("delay", "pose"), ("raw", "odometry"), ("h264", "pose")]:
                    run(client, mode, kind)
    finally:
        rclpy.shutdown()
