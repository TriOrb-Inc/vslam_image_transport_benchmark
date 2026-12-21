"""Transport wiring and export behavior without a ROS installation."""
import json
from pathlib import Path

from benchmark.transport import TransportSession


def make_session(tmp_path, mode="h264", count=4, **options):
    mappings = [{"source": f"/source/cam{i}", "target": f"/output/cam{i}"} for i in range(count)]
    delay = dict(delay_ms=50, jitter_ms=10, seed=7, queue_size=100, max_buffer_mb=64)
    return TransportSession(tmp_path, mappings, mode, {**delay, **options}, options,
                            lambda _: None, lambda _: None)


def test_unlimited_keeps_direct_route(tmp_path):
    session = make_session(tmp_path, bandwidth_kbps=0, decoder="external")
    assert "bandwidth" not in session.snapshot()
    assert len(session._workers) == 4
    for worker in session._workers:
        assert worker.role == "sender"
        assert worker.config["output_topic"] == f"/output/cam{worker.index}/ffmpeg"
        assert "expected_receiver" not in worker.config


def test_single_limiter_connects_all_cameras_and_reports_counts(tmp_path):
    session = make_session(tmp_path, bandwidth_kbps=2000, max_buffer_mb=32)
    limiter, = [w.config for w in session._workers if w.role == "bandwidth"]
    assert limiter["max_buffer_bytes"] == 32 * 1024 * 1024
    assert limiter["bandwidth_kbps"] == 2000
    for worker in session._workers:
        if worker.role == "bandwidth":
            continue
        link = limiter["streams"][worker.index]
        if worker.role == "sender":
            assert worker.config["expected_receiver"] == limiter["node_name"]
            assert worker.config["output_topic"] == link["input_topic"]
        else:
            assert worker.config["input_topic"] == link["output_topic"]
    Path(limiter["stats_path"]).write_text(json.dumps({
        "output_bytes": 10, "streams": [{"output_bytes": n} for n in [1, 2, 3, 4]]
    }))
    status = session.snapshot()
    assert status["bandwidth"] == {"output_bytes": 10}
    assert [s["bandwidth"]["output_bytes"] for s in status["streams"]] == [1, 2, 3, 4]


def test_jitter_seed_and_frame_limits(tmp_path):
    session = make_session(tmp_path, mode="delay")
    assert [w.config["seed"] for w in session._workers] == [7, 8, 9, 10]
    assert [w.config["max_frame_records"] for w in session._workers] == [50_000] * 4
    session = make_session(tmp_path, mode="delay", count=2, jitter_mode="common")
    assert [w.config["seed"] for w in session._workers] == [7, 7]
    assert session.frame_records() == []
    row = dict(stamp_ns="1700000000000000001", output_bytes=1024, requested_ms=42.0,
               duration_ms=42.5, keyframe=None)
    Path(session._workers[1].config["records_path"]).write_text(json.dumps(row) + '\n{"partial":')
    assert session.frame_records() == [{"source": "/source/cam1", **row}]


def test_link_records_are_joined_by_camera_and_pts_instead_of_arrival_order(tmp_path):
    session = make_session(tmp_path, count=2, bandwidth_kbps=1000)
    for worker in session._workers:
        if worker.role == "sender":
            rows = [dict(pts=i, stamp_ns="142") for i in range(2)]
        elif worker.role == "bandwidth":
            rows = [dict(camera=1, pts=0, bandwidth_ms=54.0, bandwidth_drop=None),
                    dict(camera=0, pts=1, bandwidth_ms=None, bandwidth_drop="buffer_limit_drops"),
                    dict(camera=0, pts=0, bandwidth_ms=109.0, bandwidth_drop=None)]
        else:
            continue
        Path(worker.config["records_path"]).write_text("".join(json.dumps(r) + "\n" for r in rows))
    records = session.frame_records()
    assert [r.get("bandwidth_ms") for r in records] == [109.0, None, 54.0, None]
    assert records[1]["bandwidth_drop"] == "buffer_limit_drops"
    assert "bandwidth_drop" not in records[3]  # No observation yet.
