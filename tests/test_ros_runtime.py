"""Exercise process ownership without requiring a running ROS installation."""

import json
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from benchmark import ros_runtime
from benchmark.run_results import save_run


MAPPINGS = [
    {"source": "/camera1/image", "target": "/triorb/camera1/image", "type": ros_runtime.IMAGE_TYPE},
    {"source": "/camera2/image", "target": "/triorb/camera2/image", "type": ros_runtime.IMAGE_TYPE},
]


class FakeMonitor:
    instances = []

    def __init__(self, mappings, on_frame, on_error):
        self.on_frame = on_frame
        self.closed = False
        self.__class__.instances.append(self)

    def close(self):
        self.closed = True


@pytest.fixture
def runtime(monkeypatch, tmp_path):
    FakeMonitor.instances.clear()
    monkeypatch.setattr(ros_runtime, "_PreviewMonitor", FakeMonitor)
    instance = ros_runtime.RosRuntime(results_dir=tmp_path / "runs")
    monkeypatch.setattr(instance, "availability", lambda: (True, None))
    instance._STOP_TIMEOUT = 0.15
    yield instance
    instance.close()


def saved_run(tmp_path, status):
    path = tmp_path / "runs" / status["run_id"] / f"benchmark-{status['run_id']}.json"
    assert Path(__file__).resolve().parents[1] / status["result_file"] == path
    assert not status["result_save_error"]
    payload = json.loads(path.read_text(encoding="utf-8"))
    assert payload["schema_version"] == 1 and payload["exported_at"] and payload["measurement_notes"]
    run = payload["run"]
    assert run["run_id"] == status["run_id"]
    assert run["state"] == status["state"] and run["finished_at"] == status["finished_at"]
    return run


def api_client(tmp_path, runtime):
    from fastapi.testclient import TestClient
    from benchmark.app import create_app

    return TestClient(create_app(tmp_path, runtime))


def player_process(monkeypatch, code):
    """Run a real child in the same process/session setup as rosbag2."""
    popen = subprocess.Popen
    captured = {}

    def launch(command, **kwargs):
        captured["command"] = command
        captured["kwargs"] = kwargs
        qos_path = Path(command[command.index("--qos-profile-overrides-path") + 1])
        captured["qos_path"] = qos_path
        captured["qos"] = json.loads(qos_path.read_text())
        process = popen([sys.executable, "-u", "-c", code], **kwargs)
        captured["process"] = process
        return process

    monkeypatch.setattr(ros_runtime.subprocess, "Popen", launch)
    return captured


def wait_until(predicate, timeout=3):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(0.01)
    assert predicate(), "Timed out waiting for the player lifecycle"


def test_native_command_and_natural_completion_preserve_last_preview(runtime, monkeypatch):
    captured = player_process(monkeypatch, "import time; print('playback ready'); time.sleep(0.1)")
    runtime.start(Path("/assets/a bag.db3"), "a bag.db3", MAPPINGS, rate=0.5, publish_clock=True)
    monitor = FakeMonitor.instances[-1]
    monitor.on_frame(MAPPINGS[0]["target"], {"width": 1600, "height": 1300}, b"jpeg bytes")
    command = captured["command"]
    assert command[:6] == ["ros2", "bag", "play", "/assets/a bag.db3", "--storage", "sqlite3"]
    assert command[command.index("--topics") + 1:command.index("--remap")] == [item["source"] for item in MAPPINGS]
    assert command[command.index("--remap") + 1:] == [f"{item['source']}:={item['target']}" for item in MAPPINGS]
    assert "--loop" not in command
    assert command[command.index("--clock") + 1] == "40"
    assert command[command.index("--rate") + 1] == "0.5"
    assert command[command.index("--delay") + 1] == "2"
    assert "--disable-keyboard-controls" in command
    assert captured["kwargs"]["start_new_session"] is True
    assert "shell" not in captured["kwargs"]
    assert set(captured["qos"]) == {item["source"] for item in MAPPINGS}
    assert captured["qos"]["/camera1/image"]["reliability"] == "reliable"
    wait_until(lambda: runtime.status()["state"] == "finished")
    assert monitor.closed
    assert not captured["qos_path"].exists()
    status = runtime.status()
    assert status["streams"][0]["received_frames"] == 1
    assert status["streams"][0]["preview_available"] is True
    assert runtime.preview(MAPPINGS[0]["target"]) == b"jpeg bytes"
    assert status["pid"] is None
    assert "playback ready" in status["logs"]


def test_play_second_camera_preserves_catalog_number_in_status_and_json(runtime, monkeypatch, tmp_path, make_bag):
    make_bag(tmp_path / "test.db3")
    player_process(monkeypatch, "pass")
    with api_client(tmp_path, runtime) as client:
        response = client.post("/api/play", json={
            "bag_id": "test.db3",
            "mappings": [{"source": "/camera2/image", "target": "/triorb/camera2/image"}],
        })
        assert response.status_code == 200, response.text
        assert response.json()["camera_numbers"] == {"/camera2/image": 2}
        wait_until(lambda: runtime.status()["state"] == "finished")
        status = client.get("/api/status").json()
        assert status["camera_numbers"] == response.json()["camera_numbers"]
        assert saved_run(tmp_path, status)["camera_numbers"] == status["camera_numbers"]


def test_stop_kills_unresponsive_process_and_is_idempotent(runtime, monkeypatch):
    captured = player_process(
        monkeypatch,
        "import signal,time; signal.signal(signal.SIGINT, signal.SIG_IGN); print('ready'); time.sleep(60)",
    )
    runtime.start(Path("/assets/bag.db3"), "bag.db3", MAPPINGS)
    wait_until(lambda: "ready" in runtime.status()["logs"])
    assert "--clock" not in captured["command"]
    with pytest.raises(RuntimeError, match="すでに配信中"):
        runtime.start(Path("/assets/another.db3"), "another.db3", MAPPINGS)
    status = runtime.stop()
    assert status["state"] == "stopped"
    assert captured["process"].poll() == -signal.SIGKILL
    assert FakeMonitor.instances[-1].closed
    assert not captured["qos_path"].parent.exists()
    assert runtime.stop()["state"] == "stopped"
    runtime.close()
    with pytest.raises(RuntimeError, match="終了しています"):
        runtime.start(Path("/assets/bag.db3"), "bag.db3", MAPPINGS)


def test_player_failure_records_bounded_logs_and_releases_resources(runtime, monkeypatch, tmp_path):
    captured = player_process(
        monkeypatch,
        "import sys; [print('line '+str(i)) for i in range(110)]; sys.exit(7)",
    )
    runtime.start(Path("/assets/bag.db3"), "bag.db3", MAPPINGS)
    wait_until(lambda: runtime.status()["state"] == "error")
    status = runtime.status()
    assert "7" in status["error"]
    assert len(status["logs"]) == 80
    assert status["logs"][-1] == "line 109"
    saved = saved_run(tmp_path, status)
    assert saved["logs"] == status["logs"] and saved["error"] == status["error"]
    assert not captured["qos_path"].exists()
    assert FakeMonitor.instances[-1].closed


def test_save_failure_keeps_playback_result_and_allows_retry(runtime, monkeypatch, tmp_path):
    blocked = tmp_path / "runs"
    blocked.touch()
    player_process(monkeypatch, "pass")
    runtime.start(Path("/assets/bag.db3"), "bag.db3", MAPPINGS)
    wait_until(lambda: runtime.status()["state"] == "finished")
    status = runtime.status()
    assert status["error"] is None and status["result_save_error"]
    assert not status["result_file"]
    blocked.unlink()
    updated = runtime.attach_counters(status["run_id"], {"received_images": 5})
    assert saved_run(tmp_path, updated)["slam_counts"]["received_images"] == 5


def test_launch_failure_closes_preview_and_allows_retry(runtime, monkeypatch):
    def fail(*args, **kwargs):
        raise OSError("Cannot launch player")

    monkeypatch.setattr(ros_runtime.subprocess, "Popen", fail)
    with pytest.raises(RuntimeError, match="Cannot launch player"):
        runtime.start(Path("/assets/bag.db3"), "bag.db3", MAPPINGS)
    assert runtime.status()["state"] == "error"
    assert FakeMonitor.instances[-1].closed
    assert runtime._session.finished.is_set()
    assert not Path(runtime._session.temporary.name).exists()


def test_old_subscription_cannot_contaminate_new_playback(runtime, monkeypatch):
    player_process(monkeypatch, "import time; time.sleep(0.05)")
    runtime.start(Path("/assets/one.db3"), "one.db3", MAPPINGS)
    old_monitor = FakeMonitor.instances[-1]
    wait_until(lambda: runtime.status()["state"] == "finished")
    runtime.start(Path("/assets/two.db3"), "two.db3", MAPPINGS)
    old_monitor.on_frame(MAPPINGS[0]["target"], {"width": 10}, b"stale jpeg")
    assert runtime.status()["streams"][0]["received_frames"] == 0
    assert runtime.preview(MAPPINGS[0]["target"]) is None


def test_ros_availability_is_reported_without_importing_ros(monkeypatch):
    monkeypatch.setattr(ros_runtime.shutil, "which", lambda _: None)
    available, error = ros_runtime.RosRuntime.availability()
    assert available is False
    assert "ROS 2 Jazzy" in error


def test_mono8_preview_is_bounded_and_throttled(monkeypatch):
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    # Construct only the codec portion without importing rclpy.
    monitor = ros_runtime._PreviewMonitor.__new__(ros_runtime._PreviewMonitor)
    monitor._cv2 = cv2
    monitor._np = np
    pixels = np.full((1300, 1600), 128, dtype=np.uint8)
    monitor._bridge = SimpleNamespace(imgmsg_to_cv2=lambda *args, **kwargs: pixels)
    monitor._last_encoded = {}
    times = iter([1.0, 1.1])
    monkeypatch.setattr(ros_runtime.time, "monotonic", lambda: next(times))
    frames = []
    monitor._on_frame = lambda *args: frames.append(args)
    msg = SimpleNamespace(
        header=SimpleNamespace(frame_id="cam2", stamp=SimpleNamespace(sec=123, nanosec=50)),
        width=1600, height=1300, encoding="mono8",
    )
    monitor._receive("/camera", msg)
    monitor._receive("/camera", msg)
    assert len(frames) == 2
    assert frames[0][1]["width"] == 1600
    assert frames[0][1]["height"] == 1300
    decoded = cv2.imdecode(np.frombuffer(frames[0][2], dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    assert decoded.shape[1] <= 640
    assert decoded.shape[0] <= 480
    assert frames[1][2] is None


def test_preview_decode_failure_does_not_escape_callback():
    monitor = ros_runtime._PreviewMonitor.__new__(ros_runtime._PreviewMonitor)
    def fail(*args, **kwargs):
        raise ValueError("Unsupported image encoding")
    monitor._bridge = SimpleNamespace(imgmsg_to_cv2=fail)
    monitor._last_encoded = {}
    frames = []
    monitor._on_frame = lambda *args: frames.append(args)
    msg = SimpleNamespace(
        header=SimpleNamespace(frame_id="cam2", stamp=SimpleNamespace(sec=123, nanosec=0)),
        width=1, height=1, encoding="unknown",
    )
    monitor._receive("/camera", msg)
    assert frames[0][2] is None
    assert "Unsupported" in frames[0][1]["preview_error"]


class FakeTransport:
    """bag終了・停止・変換失敗の境界を、実プロセスと組み合わせて検証する。"""

    def __init__(self, mappings, on_error, wait_for_stop=False):
        self.player_mappings = [
            {**mapping, "target": f"/internal/camera_{index}"}
            for index, mapping in enumerate(mappings)
        ]
        self.on_error = on_error
        self.wait_for_stop = wait_for_stop
        self.draining = threading.Event()
        self.closed = False
        self.drained = False

    def start(self):
        pass

    def snapshot(self):
        return {"streams": [], "drained": self.drained, "closed": self.closed}

    def frame_records(self):
        return [{"stamp_ns": "123"}] if self.closed else []

    def drain(self, timeout, stop_event):
        self.draining.set()
        if self.wait_for_stop:
            assert stop_event.wait(timeout), "stop did not cancel drain"
        else:
            self.drained = True

    def close(self, abort=True):
        self.closed = True


def install_transport(runtime, monkeypatch, wait_for_stop=False):
    instances = []

    def make(run, mappings, mode, delay, h264):
        transport = FakeTransport(
            mappings, lambda message: runtime._transport_error(run, message), wait_for_stop,
        )
        instances.append(transport)
        return transport

    monkeypatch.setattr(runtime, "_make_transport", make)
    return instances


def test_transformed_playback_drains_before_finishing_and_preserves_metrics(runtime, monkeypatch):
    instances = install_transport(runtime, monkeypatch)
    captured = player_process(monkeypatch, "import time; time.sleep(0.05)")
    runtime.start(Path("/assets/bag.db3"), "bag.db3", MAPPINGS, experiment={"mode": "delay"})
    command = captured["command"]
    assert command[command.index("--remap") + 1:] == [
        "/camera1/image:=/internal/camera_0", "/camera2/image:=/internal/camera_1",
    ]
    wait_until(lambda: runtime.status()["state"] == "finished")
    status = runtime.status()
    assert status["transport"]["drained"] is True
    assert instances[0].closed
    assert status["mode"] == "delay"
    assert status["run_id"] and status["started_at"] and status["finished_at"]
    assert status["elapsed_sec"] > 0


@pytest.fixture
def timed_run(runtime, monkeypatch, tmp_path):
    def timing_monitor(reference, settings, trace):
        FakeMonitor.instances[-1].on_frame(MAPPINGS[0]["target"], {}, b"jpeg bytes")
        trace.image(123, 0)
        return SimpleNamespace(wait_for_publisher=lambda: True, close=lambda: trace.pose(123, 10_000_000))

    monkeypatch.setattr(ros_runtime, "TimingMonitor", timing_monitor)
    install_transport(runtime, monkeypatch)
    player_process(monkeypatch, "pass")
    runtime.start(Path("/assets/bag.db3"), "bag.db3", MAPPINGS,
                  experiment={"mode": "delay", "timing": {"enabled": True, "tail_ms": 0}})
    wait_until(lambda: runtime.status()["state"] == "finished")
    return saved_run(tmp_path, runtime.status())


def test_autosave_includes_final_traces_and_updates_same_file_on_import(runtime, timed_run, tmp_path):
    assert timed_run["transport"]["drained"] and timed_run["transport"]["closed"]
    assert timed_run["timing_trace"]["poses"][0]["e2e_ms"] == 10
    assert timed_run["frame_records"] == [{"stamp_ns": "123"}]
    assert timed_run["slam_counts"] is None
    updated = runtime.attach_counters(timed_run["run_id"], {"received_images": 1})
    assert saved_run(tmp_path, updated) == {**timed_run, "slam_counts": {"received_images": 1}}
    assert len(list((tmp_path / "runs").rglob("benchmark-*.json"))) == 1


def test_restart_restores_latest_result_without_previews_and_keeps_export_details(runtime, timed_run, tmp_path):
    assert runtime.status()["streams"][0]["preview_available"]
    runtime.close()
    restored = ros_runtime.RosRuntime(results_dir=tmp_path / "runs")
    with api_client(tmp_path, restored) as client:
        status = client.get("/api/status").json()
        assert status["run_id"] == timed_run["run_id"] and status["state"] == "finished"
        assert status["timing_metrics"] == timed_run["timing_metrics"]
        assert not status["streams"][0]["preview_available"]
        assert "timing_trace" not in status and "frame_records" not in status
        response = client.post("/api/run-counters", json={
            "run_id": status["run_id"], "counters": {"received_images": 1},
        })
        assert response.status_code == 200
        updated = saved_run(tmp_path, response.json())
        assert updated["slam_counts"]["received_images"] == 1
        details = restored.status(details=True)
        for key in ("timing_trace", "frame_records"):
            assert updated[key] == details[key] == timed_run[key]


def test_incomplete_report_cannot_replace_last_saved_result(timed_run, tmp_path):
    directory = tmp_path / "runs"
    path = directory / timed_run["run_id"] / f"benchmark-{timed_run['run_id']}.json"
    original = path.read_bytes()
    # A write failure while updating diagnostics must leave the old JSON intact.
    with pytest.raises(ValueError):
        save_run(path, {**timed_run, "elapsed_sec": float("nan")})
    assert path.read_bytes() == original and list(path.parent.iterdir()) == [path]
    (directory / "benchmark-invalid.json").write_text('{"run":')
    restored = ros_runtime.RosRuntime(results_dir=directory)
    assert restored.status()["run_id"] == timed_run["run_id"]


def test_stop_cancels_drain_and_allows_next_run(runtime, monkeypatch, tmp_path):
    instances = install_transport(runtime, monkeypatch, wait_for_stop=True)
    player_process(monkeypatch, "import time; time.sleep(0.05)")
    runtime.start(Path("/assets/bag.db3"), "bag.db3", MAPPINGS, experiment={"mode": "delay"})
    assert instances[0].draining.wait(2)
    assert runtime.status()["state"] == "draining"
    assert not list((tmp_path / "runs").rglob("benchmark-*.json"))
    stopped = runtime.stop()
    assert stopped["state"] == "stopped"
    assert instances[0].closed
    runtime.start(Path("/assets/next.db3"), "next.db3", MAPPINGS)
    wait_until(lambda: runtime.status()["state"] == "finished")
    assert saved_run(tmp_path, stopped)["bag_id"] == "bag.db3"
    assert saved_run(tmp_path, runtime.status())["bag_id"] == "next.db3"


def test_worker_failure_terminates_player_instead_of_reporting_success(runtime, monkeypatch):
    instances = install_transport(runtime, monkeypatch)
    player_process(monkeypatch, "import signal,time; signal.signal(signal.SIGINT,signal.SIG_IGN); print('ready'); time.sleep(60)")
    runtime.start(Path("/assets/bag.db3"), "bag.db3", MAPPINGS, experiment={"mode": "h264"})
    wait_until(lambda: "ready" in runtime.status()["logs"])
    instances[0].on_error("encoder failed")
    wait_until(lambda: runtime.status()["state"] == "error")
    assert "encoder failed" in runtime.status()["error"]
    assert instances[0].closed
    assert FakeMonitor.instances[-1].closed


def test_external_decoder_does_not_create_misleading_local_preview(runtime, monkeypatch):
    install_transport(runtime, monkeypatch)
    player_process(monkeypatch, "pass")
    runtime.start(
        Path("/assets/bag.db3"), "bag.db3", MAPPINGS,
        experiment={"mode": "h264", "h264": {"decoder": "external"}},
    )
    wait_until(lambda: runtime.status()["state"] == "finished")
    assert FakeMonitor.instances == []
    status = runtime.status()
    assert status["preview_enabled"] is False
    assert all(item["received_frames"] is None for item in status["streams"])


def test_transport_cleanup_failure_still_closes_preview_and_temp_directory(runtime, monkeypatch):
    instances = install_transport(runtime, monkeypatch)
    player_process(monkeypatch, "import time; time.sleep(0.1)")
    runtime.start(Path("/assets/bag.db3"), "bag.db3", MAPPINGS, experiment={"mode": "delay"})

    def fail(abort=True):
        raise RuntimeError("cleanup failed")

    instances[0].close = fail
    wait_until(lambda: runtime.status()["state"] == "error")
    assert FakeMonitor.instances[-1].closed
    assert not Path(runtime._session.temporary.name).exists()
