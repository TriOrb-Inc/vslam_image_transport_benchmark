"""実験条件のAPI境界を、ROSプロセスを起動せず検証する。"""

import json
import sqlite3

import pytest
from fastapi.testclient import TestClient

from benchmark.app import create_app


SOURCE = "/camera1/image"
TARGET = "/triorb/camera1/image"


class ExperimentRuntime:
    """実験条件を記録し、開始・停止のAPI応答だけを再現する。"""

    def __init__(self):
        self.calls = []
        self.current = {"state": "idle", "streams": [], "bag_id": None}

    def availability(self):
        return True, None

    def status(self):
        return self.current

    def start(self, *args):
        self.calls.append(args)
        path, bag_id, mappings, rate, clock, experiment = args
        self.current = {
            "state": "playing", "bag_id": bag_id, "rate": rate,
            "publish_clock": clock, "streams": mappings, "run_id": "api-validation", **experiment,
        }
        return self.status()

    def stop(self):
        self.current["state"] = "stopped"
        return self.status()

    def close(self):
        pass


@pytest.fixture
def experiment_service(tmp_path, make_bag):
    bag_path = make_bag(tmp_path / "experiment.db3")
    runtime = ExperimentRuntime()
    with TestClient(create_app(tmp_path, runtime)) as client:
        yield client, runtime, bag_path


def payload(**changes):
    """同じ記録・同じカメラを使い、検証対象の条件だけを変更する。"""
    return {
        "bag_id": "experiment.db3",
        "mappings": [{"source": SOURCE, "target": TARGET}],
        **changes,
    }


def test_legacy_request_defaults_to_raw(experiment_service):
    client, runtime, _ = experiment_service
    response = client.post("/api/play", json=payload())
    assert response.status_code == 200, response.text
    assert runtime.calls[-1][5]["mode"] == "raw"
    assert runtime.calls[-1][2] == [{
        "source": SOURCE, "target": TARGET, "type": "sensor_msgs/msg/Image",
    }]


@pytest.mark.parametrize("quality_mode,setting,value", [
    ("crf", "crf", 0), ("crf", "crf", 51),
    ("qp", "qp", 0), ("qp", "qp", 51),
    ("bitrate", "bitrate_kbps", 64),
    ("bitrate", "bitrate_kbps", 100000),
])
@pytest.mark.parametrize("gop", [1, 300])
def test_h264_quality_and_i_p_experiments_reach_runtime(
    experiment_service, quality_mode, setting, value, gop,
):
    client, runtime, _ = experiment_service
    response = client.post("/api/play", json=payload(
        mode="h264", h264={
            "quality_mode": quality_mode, setting: value,
            "gop_size": gop, "preset": "ultrafast", "decoder": "external",
        },
    ))
    assert response.status_code == 200, response.text
    config = runtime.calls[-1][5]
    assert config["mode"] == "h264"
    assert config["h264"]["quality_mode"] == quality_mode
    assert config["h264"][setting] == value
    assert config["h264"]["gop_size"] == gop
    assert config["h264"]["decoder"] == "external"
    assert config["h264"]["keyframe_mode"] == "aligned"


def test_keyframe_mode_and_immediate_relay(experiment_service):
    client, runtime, _ = experiment_service
    response = client.post("/api/play", json=payload(
        mode="h264", h264={"keyframe_mode": "staggered", "gop_size": 20},
    ))
    assert response.status_code == 200, response.text
    assert runtime.calls[-1][5]["h264"]["keyframe_mode"] == "staggered"
    response = client.post("/api/play", json=payload(
        mode="delay", delay={"delay_ms": 0, "dispatch_mode": "immediate"},
    ))
    assert response.status_code == 200, response.text
    assert runtime.calls[-1][5]["delay"]["dispatch_mode"] == "immediate"


def test_delay_zero_and_per_camera_jitter_limits(experiment_service):
    client, runtime, _ = experiment_service
    response = client.post("/api/play", json=payload(
        mode="delay", delay={
            "delay_ms": 0, "jitter_ms": 25,
            "per_topic_delay_ms": {SOURCE: 25}, "seed": 7,
            "queue_size": 1, "max_buffer_mb": 16,
        },
    ))
    assert response.status_code == 200, response.text
    config = runtime.calls[-1][5]["delay"]
    assert config["delay_ms"] == 0
    assert config["jitter_ms"] == 25
    assert config["per_topic_delay_ms"] == {SOURCE: 25}
    assert config["seed"] == 7
    assert config["dispatch_mode"] == "timer"


@pytest.mark.parametrize("overrides", [
    {"mode": "unknown"},
    {"mode": "h264", "h264": {"keyframe_mode": "random"}},
    {"mode": "delay", "delay": {"dispatch_mode": "unknown"}},
    {"mode": "delay", "delay": {"dispatch_mode": "immediate", "delay_ms": 1}},
    {"mode": "delay", "delay": {"dispatch_mode": "immediate", "delay_ms": 0, "jitter_ms": 1}},
    {"mode": "delay", "delay": {"dispatch_mode": "immediate", "delay_ms": 0,
                               "per_topic_delay_ms": {SOURCE: 5}}},
    {"mode": "h264", "h264": {"quality_mode": "automatic"}},
    {"mode": "h264", "h264": {"crf": -1}},
    {"mode": "h264", "h264": {"crf": 52}},
    {"mode": "h264", "h264": {"qp": 52}},
    {"mode": "h264", "h264": {"bitrate_kbps": 63}},
    {"mode": "h264", "h264": {"bitrate_kbps": 100001}},
    {"mode": "h264", "h264": {"gop_size": 0}},
    {"mode": "h264", "h264": {"gop_size": 301}},
    {"mode": "h264", "h264": {"gop_size": 1.5}},
    {"mode": "h264", "h264": {"gop_size": True}},
    {"mode": "h264", "h264": {"preset": "$(touch /tmp/not-executed)"}},
    {"mode": "h264", "h264": {"decoder": "unsupported"}},
    {"mode": "h264", "h264": {"b_frames": 3}},
    {"mode": "delay", "delay": {"delay_ms": -1}},
    {"mode": "delay", "delay": {"delay_ms": 5001}},
    {"mode": "delay", "delay": {"jitter_ms": -1}},
    {"mode": "delay", "delay": {"jitter_ms": 1001}},
    {"mode": "delay", "delay": {"seed": -1}},
    {"mode": "delay", "delay": {"seed": 2147483648}},
    {"mode": "delay", "delay": {"queue_size": 0}},
    {"mode": "delay", "delay": {"queue_size": 10001}},
    {"mode": "delay", "delay": {"max_buffer_mb": 15}},
    {"mode": "delay", "delay": {"max_buffer_mb": 4097}},
    {"mode": "delay", "delay": {"per_topic_delay_ms": {SOURCE: -1}}},
    {"mode": "delay", "delay": {"per_topic_delay_ms": {SOURCE: 5001}}},
    {"mode": "delay", "delay": {"per_topic_delay_ms": {SOURCE: True}}},
    {"mode": "delay", "delay": {"rewrite_stamp": True}},
    {"mode": "raw", "extra_option": True},
])
def test_invalid_experiment_cannot_start_player(experiment_service, overrides):
    client, runtime, _ = experiment_service
    response = client.post("/api/play", json=payload(**overrides))
    assert response.status_code in (400, 422), response.text
    assert runtime.calls == []


@pytest.mark.parametrize("delay", [
    {"delay_ms": 10, "jitter_ms": 11},
    {"per_topic_delay_ms": {"/camera2/image": 100}},
    {"per_topic_delay_ms": {"/camera/not_in_bag": 100}},
])
def test_delay_validates_selected_cameras(experiment_service, delay):
    client, runtime, _ = experiment_service
    response = client.post("/api/play", json=payload(mode="delay", delay=delay))
    assert response.status_code in (400, 422), response.text
    assert runtime.calls == []


@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
def test_nonfinite_delay_never_reaches_scheduler(experiment_service, value):
    client, runtime, _ = experiment_service
    # JSONライブラリが許す非標準値を直接送信し、サーバー境界で拒否させる。
    response = client.post("/api/play", content=json.dumps(payload(
        mode="delay", delay={"delay_ms": value},
    )), headers={"Content-Type": "application/json"})
    assert response.status_code in (400, 422), response.text
    assert runtime.calls == []


@pytest.mark.parametrize("mode,expected", [("raw", 200), ("delay", 400), ("h264", 400)])
def test_transformed_modes_require_raw_images(experiment_service, mode, expected):
    client, runtime, bag_path = experiment_service
    with sqlite3.connect(bag_path) as connection:
        connection.execute(
            "UPDATE topics SET type = ? WHERE name = ?",
            ("sensor_msgs/msg/CompressedImage", SOURCE),
        )
    response = client.post("/api/play", json=payload(mode=mode))
    assert response.status_code == expected, response.text
    assert bool(runtime.calls) == (expected == 200)


def test_h264_packet_topic_cannot_collide_with_another_raw_output(experiment_service):
    client, runtime, _ = experiment_service
    response = client.post("/api/play", json=payload(mode="h264", mappings=[
        {"source": SOURCE, "target": "/out"},
        {"source": "/camera2/image", "target": "/out/ffmpeg"},
    ]))
    assert response.status_code == 400, response.text
    assert runtime.calls == []


def test_run_export_is_unavailable_before_a_run(experiment_service):
    client, _, _ = experiment_service
    assert client.get("/api/run-export").status_code == 404


def test_run_export_keeps_effective_conditions_and_final_state(experiment_service):
    client, _, _ = experiment_service
    response = client.post("/api/play", json=payload(
        mode="h264", h264={"quality_mode": "qp", "qp": 18, "gop_size": 1},
    ))
    assert response.status_code == 200, response.text
    client.post("/api/stop")
    export = client.get("/api/run-export")
    assert export.status_code == 200
    assert export.headers["content-type"] == "application/json"
    assert "attachment" in export.headers["content-disposition"]
    assert "api-validation.json" in export.headers["content-disposition"]
    result = export.json()
    assert result["schema_version"] == 1
    assert result["run"]["mode"] == "h264"
    assert result["run"]["state"] == "stopped"
    assert result["run"]["h264"]["qp"] == 18
    assert result["run"]["h264"]["gop_size"] == 1
    assert result["run"]["h264"]["preset"] == "veryfast"
    assert result["measurement_notes"]


def test_dds_per_mode_receiver_and_export(experiment_service):
    client, runtime, _ = experiment_service
    dds = dict(player_shm_kib=2048, output_shm_kib=16384, statistics=True)
    request = payload(mode="h264", dds=dds, h264={"decoder": "external"})
    command = client.post("/api/receiver-config", json=request).json()["receiver_commands"][0]
    assert command.endswith("--shm-kib 16384")
    assert client.post("/api/play", json=request).status_code == 200
    assert runtime.calls[-1][5]["dds"] == dds
    assert client.get("/api/run-export").json()["run"]["dds"] == dds
    assert client.post("/api/play", json=payload(dds=dds)).status_code == 400


@pytest.mark.parametrize("bad", [
    {"output_shm_kib": -1}, {"player_shm_kib": 131073}, {"player_shm_kib": True},
    {"output_shm_kib": 512.2}, {"statistics": "false"}, {"profile": "/foo.xml"},
])
def test_invalid_dds_settings_rejected(experiment_service, bad):
    client, runtime, _ = experiment_service
    res = client.post("/api/play", json=payload(mode="delay", dds=bad))
    assert res.status_code == 422 and not runtime.calls


@pytest.mark.parametrize("policy", ["fifo", "deadline", "latest"])
def test_h264_queue_policy(experiment_service, policy):
    client, runtime, _ = experiment_service
    settings = dict(bandwidth_kbps=1000, queue_policy=policy, max_wait_ms=250,
                    keyframe_mode="staggered", sync_cameras=False)
    response = client.post("/api/play", json=payload(mode="h264", h264=settings))
    assert response.status_code == 200, response.text
    actual = runtime.calls[-1][-1]["h264"]
    assert all(actual[k] == v for k, v in settings.items())


@pytest.mark.parametrize("override", [
    {"queue_policy": "discard"}, {"bandwidth_kbps": 0, "queue_policy": "latest"},
    {"max_wait_ms": 0}, {"max_wait_ms": 30001}, {"max_wait_ms": True},
    {"max_wait_ms": 125.5}, {"sync_cameras": "false"}, {"sync_cameras": 1},
])
def test_h264_invalid_queue_settings(experiment_service, override):
    client, runtime, _ = experiment_service
    settings = {"bandwidth_kbps": 1000, "queue_policy": "deadline", **override}
    response = client.post("/api/play", json=payload(mode="h264", h264=settings))
    assert response.status_code == 422
    assert not runtime.calls
