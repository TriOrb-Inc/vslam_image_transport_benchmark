"""Regression tests for the ROS-independent clock model, counters and API."""
from types import SimpleNamespace

from fastapi.testclient import TestClient
import pytest

from benchmark.app import create_app
from benchmark.counts import frame_counts
from benchmark.ros_runtime import RosRuntime
from benchmark.settings import TimingSettings
from benchmark.timing import MS, TimingMonitor, TimingTrace
from test_experiment_api import experiment_service, payload, SOURCE, TARGET


def test_aoi_keeps_rising_between_updates_and_excludes_tail():
    trace = TimingTrace(TimingSettings(period_ms=50, threshold_ms=100).dict())
    # Recorded stamps and replay times have unrelated epochs.
    stamps = [1_730_000_000_000_000_123 + i * 50 * MS for i in range(8)]
    for i, stamp in enumerate(stamps):
        trace.image(stamp, (i * 50 + 10) * MS)
    trace.pose(stamps[0], 60 * MS)
    trace.pose(stamps[3], 230 * MS)
    trace.pose(stamps[2], 240 * MS)  # late, must not rewind the latest observation
    trace.pose(stamps[3], 245 * MS)  # duplicate
    trace.pose(stamps[7], 1100 * MS)  # after the last scheduled sample
    trace.pose(42, 1200 * MS)
    metrics, details = trace.snapshot(details=True)
    assert details["aoi_ms"] == [None, 50, 100, 150, 200, 100, 150, 200]
    assert metrics["over_threshold_pct"] == pytest.approx(400 / 7)
    assert metrics["first_pose_ms"] == 50
    assert metrics["matched_poses"] == 4 and metrics["unmatched_poses"] == 1
    assert metrics["duplicate_poses"] == metrics["out_of_order_poses"] == 1
    assert metrics["without_pose_frames"] == 4
    assert metrics["e2e_ms"]["max"] == 740
    assert metrics["aoi_ms"]["max"] == 200
    assert metrics["e2e_ms"]["count"] == 4 and metrics["aoi_ms"]["count"] == 7
    assert metrics["update_interval_ms"]["count"] == 2
    assert metrics["series"][-1]["e2e_ms"] == 740
    assert details["images"][0]["stamp_ns"] == str(stamps[0])
    assert trace.snapshot() == metrics


def test_duplicate_image_and_invalid_order_are_not_matched():
    trace = TimingTrace(TimingSettings().dict())
    trace.pose(20, 2)
    trace.image(20, 3)
    trace.image(30, 4)
    trace.image(30, 5)
    trace.pose(30, 6)
    metrics = trace.snapshot()
    assert metrics["unmatched_poses"] == 2
    assert metrics["ambiguous_source_frames"] == 2
    assert metrics["before_source_poses"] == 1
    assert metrics["e2e_ms"] is metrics["aoi_ms"] is metrics["over_threshold_pct"] is None


def test_chart_bounds_and_no_response():
    trace = TimingTrace(TimingSettings(period_ms=1).dict())
    assert trace.snapshot()["series"] == []
    trace.image(0, 0)
    trace.image(5, 1200 * MS)
    m, details = trace.snapshot(True)
    assert m["no_pose_samples"] == 1201 and m["first_pose_ms"] is None
    assert all(v is None for v in details["aoi_ms"])
    assert len(m["series"]) <= 400
    trace.pose(0, MS)
    assert max(s["aoi_ms"] or 0 for s in trace.snapshot()["series"]) == 1200


def test_dds_write_clock_conversion_and_fallback(monkeypatch):
    monitor = TimingMonitor.__new__(TimingMonitor)
    monitor.trace = TimingTrace(TimingSettings().dict())
    image = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=3, nanosec=1)))
    monkeypatch.setattr("benchmark.timing.time.time_ns", lambda: 9000 * MS)
    monkeypatch.setattr("benchmark.timing.time.monotonic_ns", lambda: 300 * MS)
    monitor._image(image, {"source_timestamp": 8980 * MS})
    image.header.stamp.nanosec += 1
    monitor._image(image, {})
    metrics, details = monitor.trace.snapshot(True)
    assert metrics["fallback_frames"] == 1
    assert [int(s["sent_monotonic_ns"]) for s in details["images"]] == [280 * MS, 300 * MS]


@pytest.mark.parametrize("changes", [
    {"timing": {"enabled": True, "topic": TARGET}},
    {"mode": "h264", "timing": {"enabled": True, "topic": TARGET + "/ffmpeg"}},
    {"timing": {"enabled": True, "topic": "/bad topic"}},
    {"timing": {"enabled": True, "reference_source": "/other"}},
    {"timing": {"period_ms": 0}}, {"timing": {"threshold_ms": 0}}, {"timing": {"tail_ms": 30001}},
    {"timing": {"message_type": "string"}},
    {"delay": {"jitter_mode": "unknown"}},
    {"h264": {"bandwidth_kbps": 0.5}}, {"h264": {"bandwidth_kbps": -1}},
    {"h264": {"max_buffer_mb": 15}},
])
def test_invalid_settings(experiment_service, changes):
    client, runtime, _ = experiment_service
    assert client.post("/api/play", json=payload(**changes)).status_code in (400, 422)
    assert not runtime.calls


def test_effective_options(experiment_service):
    client, runtime, _ = experiment_service
    response = client.post("/api/play", json=payload(
        mode="h264", h264={"bandwidth_kbps": 1000}, delay={"jitter_mode": "common"},
        timing={"enabled": True, "message_type": "odometry"}))
    assert response.status_code == 200
    cfg = runtime.calls[-1][-1]
    assert cfg["timing"]["reference_source"] == SOURCE
    assert cfg["h264"]["bandwidth_kbps"] == 1000
    assert cfg["delay"]["jitter_mode"] == "common"


def test_counter_import_is_run_scoped_and_keeps_only_known_fields(tmp_path):
    player = RosRuntime(results_dir=tmp_path / "runs")
    player._status.update(run_id="a" * 32, state="playing")
    with TestClient(create_app(tmp_path, player)) as client:
        def send(data, run="a" * 32):
            return client.post("/api/run-counters", json={"run_id": run, "counters": data})

        assert send({"synced_bundles": 1}).status_code == 400
        player._status.update(state="finished")
        assert send({"synced_bundles": 1}, "b").status_code == 400
        for data in [{"synced_bundles": -1}, {"synced_bundles": True}, {"diagnostics": {}},
                     {"synced_bundles": 2, "dropped_stale": 2, "dispatched_bundles": 1},
                     {"received_images": 4, "run_id": "b"}]:
            assert send(data).status_code == 400
        assert send({"diagnostics": {"realtime_replay_sync_bundle_formed_count": 3,
                                    "realtime_replay_received_image_count": 12, "private": 5}}).status_code == 200
        stats = client.get("/api/run-export").json()["run"]["slam_counts"]
        assert stats["synced_bundles"] == 3 and stats["received_images"] == 12
        assert stats["processed_bundles"] is None and "private" not in stats
        external = {"external_receivers": {TARGET: {"received_frames": 9, "published_frames": 7,
                                                   "dropped_frames": 2, "other": "x"}}}
        assert send(external).status_code == 400
        player._status.update(mode="h264", streams=[dict(source=SOURCE, target=TARGET)])
        player._status["h264"]["decoder"] = "external"
        imported = send(external).json()
        assert imported["frame_counts"][0]["stages"][-1]["published"] == 7
        assert "other" not in imported["slam_counts"]["external_receivers"][TARGET]


def test_stage_differences_are_not_inferred_drops():
    def counts(n, m, d):
        return dict(received_frames=n, published_frames=m, dropped_frames=d)

    run = dict(state="finished", mode="h264", h264=dict(decoder="local", bandwidth_kbps=500),
               streams=[dict(source=SOURCE, target=TARGET, expected_frames=100, received_frames=40)],
               transport=dict(streams=[dict(source=SOURCE, sender=counts(96, 96, 0),
                                            bandwidth=counts(96, 75, 21), receiver=counts(74, 71, 3))]))
    stages = frame_counts(run)[0]["stages"]
    assert [s["missing"] for s in stages] == [4, 0, 1, 31]
    assert [s["dropped"] for s in stages] == [0, 21, 3, None]
    run["state"] = "stopped"
    assert frame_counts(run)[0]["stages"][0]["missing"] is None


def test_pose_discovery_timeout_and_connection():
    monitor = TimingMonitor.__new__(TimingMonitor)
    monitor._pose_subscription = SimpleNamespace(get_publisher_count=lambda: 0)
    assert not monitor.wait_for_publisher(timeout=0)
    monitor._pose_subscription.get_publisher_count = lambda: 1
    assert monitor.wait_for_publisher(timeout=0)


@pytest.mark.parametrize("bandwidth,sent", [(0, 10), (5000, 8)])
@pytest.mark.parametrize("extra,missing", [(-1, 1), (0, 0), (1, None)])
def test_external_decoder_counts_use_main_interval(bandwidth, sent, extra, missing):
    run = dict(
        state="finished", mode="h264", h264=dict(decoder="external", bandwidth_kbps=bandwidth),
        streams=[dict(source=SOURCE, target=TARGET, expected_frames=10, received_frames=None)],
        transport=dict(streams=[dict(source=SOURCE, sender=dict(published_frames=10),
                                     bandwidth=dict(published_frames=8))]),
        slam_counts=dict(external_receivers={TARGET: dict(received_frames=sent + extra)}),
    )
    stages = frame_counts(run)[0]["stages"]
    assert stages[-1]["key"] == "receiver"
    assert stages[-1]["received"] == sent + extra
    assert stages[-1]["missing"] == missing
