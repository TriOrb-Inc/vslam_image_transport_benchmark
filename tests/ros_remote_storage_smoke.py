"""External H.264 decoder, custom Odometry return path and per-run evaluation.

Run on the Docker host: python3 tests/ros_remote_storage_smoke.py
Uses two temporary containers on an internal bridge, without host ROS, IPC,
network ports, or production bags/results. This is not a two-machine test.
"""
import csv
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import uuid

DATA = Path("/experiment")
TARGET = "/lab/decoder/image"
POSE = "/lab/localizer/odom"
SHM_KIB = 16384


def receiver():
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image
    import ros_smoke as bag

    rclpy.init()
    node = rclpy.create_node("synthetic_localizer")
    pub = node.create_publisher(Odometry, POSE, 10)
    stamps = []

    def localize(image):
        assert image.width == 32 and image.height == 24 and image.header.frame_id == "smoke_camera"
        stamp = image.header.stamp.sec * 10**9 + image.header.stamp.nanosec
        stamps.append(stamp)
        pose = Odometry()
        pose.header.stamp = image.header.stamp
        pose.header.frame_id, pose.child_frame_id = "map", "base_link"
        # Twice the ground-truth speed to exercise nonzero ATE and RPE.
        pose.pose.pose.position.x = 2.0 * (stamp - bag.FIRST_STAMP_NS) / 1e9
        pose.pose.pose.orientation.w = 1.0
        pub.publish(pose)

    node.create_subscription(Image, TARGET, localize, 20)
    decoder = subprocess.Popen([sys.executable, "-m", "benchmark.receiver",
                                "--input", TARGET + "/ffmpeg", "--output", TARGET,
                                "--shm-kib", str(SHM_KIB), "--stats-output", str(DATA / "decoder.json")])
    try:
        deadline = time.monotonic() + 85
        while len(stamps) < bag.FRAME_COUNT and time.monotonic() < deadline:
            assert decoder.poll() is None, "Decoder stopped"
            rclpy.spin_once(node, timeout_sec=.1)
        assert len(stamps) == bag.FRAME_COUNT, stamps
        time.sleep(.7)
    finally:
        (DATA / "images.json").write_text(json.dumps(stamps))
        node.destroy_node()
        rclpy.shutdown()
        decoder.terminate()
        decoder.wait(timeout=5)


def sender():
    from fastapi.testclient import TestClient
    from benchmark.app import create_app
    import ros_smoke as bag

    assets, result = DATA / "assets", DATA / "result"
    assets.mkdir()
    bag.create_bag(assets / "images")
    with TestClient(create_app(assets, result_dir=result)) as api:
        config = {
            "bag_id": api.get("/api/bags").json()["bags"][0]["id"], "rate": .5,
            "mappings": [{"source": bag.SOURCE, "target": TARGET}],
            "mode": "h264", "h264": {"decoder": "external"},
            "dds": {"output_shm_kib": SHM_KIB},
            "initial_pose": {"mode": "once", "timeout_sec": 8},
            "timing": {"topic": POSE, "message_type": "auto", "enabled": True, "save_poses": True},
        }
        response = api.post("/api/play", json=config)
        assert response.status_code == 200, response.text
        deadline = time.monotonic() + 50
        while api.get("/api/status").json()["state"] not in ("finished", "error", "stopped"):
            assert time.monotonic() < deadline, "Playback timeout"
            time.sleep(.1)
        run = api.get("/api/run-export").json()["run"]
        assert run["state"] == "finished", (run["error"], run["logs"])
        rid = run["run_id"]
        directory = result / "runs" / rid
        assert Path(run["result_file"]).parent == directory
        assert Path(run["pose_log"]["trajectory_file"]) == directory / "trajectory.txt"
        assert run["initial_pose_metrics"]["state"] == "ready"
        assert run["timing"]["message_type"] == "odometry"
        assert run["timing"]["topic"] == POSE
        assert run["streams"][0]["received_frames"] is None  # no local preview
        assert run["frame_counts"][0]["stages"][-1]["received"] is None  # external counters not imported
        count = bag.FRAME_COUNT - 1
        meta = json.loads((directory / "metadata.json").read_text())
        assert (meta["frame_id"], meta["child_frame_id"]) == ("map", "base_link")
        assert (meta["received"], meta["saved"]) == (count + 1, count)
        with (directory / "observations.csv").open() as source:
            rows = list(csv.DictReader(source))
        assert rows[0]["reason"] == "preparation" and len(rows) == count + 1
        timing = run["timing_metrics"]
        assert timing["matched_poses"] == timing["e2e_ms"]["count"] == count
        assert timing["e2e_ms"]["mean"] > 0 and timing["aoi_ms"]["count"] > 0
        assert all(float(row["e2e_ms"]) >= 0 for row in run["timing_trace"]["poses"])
        candidate, = api.get("/api/evaluation-files/estimate").json()["files"]
        assert candidate["run_id"] == rid
        trajectory = api.get("/api/evaluation-files/estimate/content", params={"name": candidate["name"]})
        assert trajectory.status_code == 200
        dt = bag.FRAME_INTERVAL_NS / 1e9
        truth = []
        for i in range(bag.FRAME_COUNT):
            s, ns = divmod(bag.FIRST_STAMP_NS + i * bag.FRAME_INTERVAL_NS, 10**9)
            truth.append(f"{s}.{ns:09d} {i * dt} 0 0 0 0 0 1")
        assessment = api.post("/api/evaluate", json={
            "run_id": candidate["run_id"], "estimate": trajectory.text, "groundTruth": "\n".join(truth),
            "groundTruthName": "synthetic.tum", "settings": {"rpeMode": "frames", "rpeDelta": 1},
        })
        assert assessment.status_code == 200, assessment.text
        record = assessment.json().get("saved")
        assert record and record["run_id"] == rid, assessment.text
        stored, = json.loads(Path(run["result_file"]).read_text())["run"]["evaluations"]
        assert stored == record == json.loads((DATA / record["summary_file"]).read_text())
        assert api.get("/api/run-export").json()["run"]["evaluations"] == [record]
        with (DATA / record["points_file"]).open() as source:
            points = list(csv.DictReader(source))
        assert len(points) == count and {p["run_id"] for p in points} == {rid}
        summary = record["summary"]
        assert summary["matched"] == count and summary["rpe"]["count"] == count - 1
        assert math.isclose(summary["ate"]["rmse"], dt * math.sqrt((count + 1) * (2 * count + 1) / 6))
        assert math.isclose(summary["rpe"]["rmse"], dt)
        print("Remote simulation passed", rid, timing["e2e_ms"], summary, flush=True)


def launch():
    root = Path(__file__).resolve().parents[1]
    image = os.environ.get("BENCHMARK_IMAGE", "vslam_image_transport_benchmark-benchmark")
    group = "benchmark-test-" + uuid.uuid4().hex[:10]
    out = root / ".artifacts/run-storage/remote" / group
    print("Test files", out, flush=True)
    subprocess.run(["docker", "network", "create", "--internal", "--driver", "bridge", group], check=True)
    containers = {}
    try:
        for role in ("receiver", "sender"):
            folder = out / role
            folder.mkdir(parents=True)
            cmd = ["docker", "run", "-d", "--network", group, "--network-alias", role, "--ipc=private", "--init",
                   "--user", f"{os.getuid()}:{os.getgid()}", "-e", "HOME=/tmp",
                   "-e", "ROS_DOMAIN_ID=93", "-e", "ROS_LOCALHOST_ONLY=0",
                   "-e", "RMW_IMPLEMENTATION=rmw_fastrtps_cpp",
                   "-v", f"{root}/backend:/app/backend:ro", "-v", f"{root}/tests:/app/tests:ro",
                   "-v", f"{folder}:{DATA}", image, "python3", "/app/tests/" + Path(__file__).name, role]
            containers[role] = subprocess.check_output(cmd, text=True).strip()
        for role in ("sender", "receiver"):
            code = subprocess.check_output(["docker", "wait", containers[role]], text=True, timeout=90)
            assert code.strip() == "0", f"{role} exited {code.strip()}"
        contexts = [json.loads((out / role / "context.json").read_text()) for role in containers]
        for key in ("ip", "ipc", "net"):
            assert contexts[0][key] != contexts[1][key], contexts
        decoder = json.loads((out / "receiver/decoder.json").read_text())
        images = json.loads((out / "receiver/images.json").read_text())
        assert decoder["published_frames"] == decoder["received_frames"] == len(images)
        assert decoder["dropped_frames"] == 0
        print(contexts)
    finally:
        for role, container in containers.items():
            with (out / role / "container.log").open("w") as log:
                subprocess.run(["docker", "logs", container], stdout=log, stderr=subprocess.STDOUT)
            subprocess.run(["docker", "rm", "--force", container], check=False, stdout=subprocess.DEVNULL)
            print((out / role / "container.log").read_text()[-1000:])
        subprocess.run(["docker", "network", "rm", group], check=True)


if __name__ == "__main__":
    if len(sys.argv) == 1:
        launch()
    else:
        context = {kind: os.readlink(f"/proc/self/ns/{kind}") for kind in ("ipc", "net")}
        context.update(ip=socket.gethostbyname(socket.gethostname()), ros=os.environ["ROS_DISTRO"])
        # The internal Docker bridge has no gateway. Do not require routed multicast.
        peer = "receiver" if sys.argv[1] == "sender" else "sender"
        for _ in range(50):
            try:
                context["peer"] = socket.gethostbyname(peer)
                break
            except socket.gaierror:
                time.sleep(.1)
        os.environ["ROS_STATIC_PEERS"] = context["peer"]
        (DATA / "context.json").write_text(json.dumps(context))
        {"sender": sender, "receiver": receiver}[sys.argv[1]]()
