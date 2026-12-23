"""Transport wiring and export behavior without a ROS installation."""
import json
from pathlib import Path

import pytest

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
        assert worker.config["h264"]["keyframe_offset"] == 0


def test_staggered_gop_offsets_use_request_order(tmp_path):
    for gop, expected in [(20, [0, 5, 10, 15]), (20, [0, 6, 13]), (2, [0, 0, 1, 1]),
                          (1, [0, 0]), (20, [0])]:
        for limit, decoder in [(1000, "local"), (0, "external")]:
            session = make_session(tmp_path, count=len(expected), gop_size=gop,
                                   keyframe_mode="staggered", decoder=decoder, bandwidth_kbps=limit)
            configs = [w.config["h264"] for w in session._workers if w.role == "sender"]
            assert [c["keyframe_offset"] for c in configs] == expected
            assert [s["keyframe_offset"] for s in session.snapshot()["streams"]] == expected
            assert all(c["gop_size"] == gop for c in configs)


def test_immediate_relay_keeps_the_delay_path(tmp_path):
    session = make_session(tmp_path, mode="delay", dispatch_mode="immediate", delay_ms=0, jitter_ms=0)
    assert len(session._workers) == 4
    for worker in session._workers:
        assert worker.config["dispatch_mode"] == "immediate"
        assert worker.config["input_topic"] == session.player_mappings[worker.index]["target"]
        assert worker.config["output_topic"] == session.mappings[worker.index]["target"]


@pytest.mark.parametrize("options, key", [
    (dict(keyframe_mode="staggered", gop_size=20), "keyframe_offset"),
    (dict(mode="delay", dispatch_mode="immediate", delay_ms=0, jitter_ms=0), "dispatch_mode"),
])
def test_sender_must_confirm_nondefault_configuration(tmp_path, options, key):
    session = make_session(tmp_path, **options)
    with pytest.raises(RuntimeError, match=key):
        session._check_sender_settings()
    senders = [w for w in session._workers if w.role == "sender"]
    for worker in senders:
        worker.cached[key] = worker.config.get("h264", worker.config)[key]
    session._check_sender_settings()
    senders[-1].cached[key] = 0
    with pytest.raises(RuntimeError, match=key):
        session._check_sender_settings()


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


@pytest.mark.parametrize("policy", ["deadline", "latest"])
def test_raw_selection_preserves_reference_and_encoded_routes(tmp_path, policy):
    from benchmark.counts import frame_counts
    session = make_session(tmp_path, count=2, bandwidth_kbps=1000, gop_size=20,
                           queue_policy=policy, keyframe_mode="staggered", max_wait_ms=125)
    selector, = [w for w in session._workers if w.role == "selection"]
    link, = [w for w in session._workers if w.role == "bandwidth"]
    encoders = [w for w in session._workers if w.role == "sender"]
    assert selector.config["feedback_topic"] == link.config["feedback_topic"]
    assert selector.config["sync_cameras"] is True
    assert selector.config["max_wait_ms"] == 125
    assert link.config["max_backlog_ms"] == 30000
    for i, encoder in enumerate(encoders):
        route = selector.config["streams"][i]
        assert route["input_topic"] == session.player_mappings[i]["target"]
        assert route["output_topic"] == encoder.config["input_topic"]
        assert encoder.config["output_topic"] == link.config["streams"][i]["input_topic"]
        assert encoder.config["h264"]["keyframe_offset"] == 10 * i
        encoder.cached = dict(received_frames=4, published_frames=4, dropped_frames=0)
    counts = dict(received_frames=5, published_frames=4, dropped_frames=1)
    selector.cached = dict(streams=[counts, counts], dropped_groups=1)
    snap = session.snapshot()
    assert snap["selection"]["dropped_groups"] == 1
    streams = [dict(m, expected_frames=5, received_frames=4) for m in session.mappings]
    stages = frame_counts(dict(mode="h264", state="finished", streams=streams, transport=snap,
                               h264=dict(bandwidth_kbps=1000, decoder="local")))[0]["stages"]
    assert [s["key"] for s in stages][:3] == ["selection", "sender", "bandwidth"]
    assert stages[0]["dropped"] == 1
    assert stages[1]["missing"] == 0  # Intentional selection is not input loss.


def test_fifo_keeps_original_path_and_has_no_feedback(tmp_path):
    session = make_session(tmp_path, bandwidth_kbps=1000, queue_policy="fifo")
    assert not any(w.role == "selection" or "feedback_topic" in w.config for w in session._workers)
    for sender in (w for w in session._workers if w.role == "sender"):
        assert sender.config["input_topic"] == session.player_mappings[sender.index]["target"]


def test_rates_include_intentionally_skipped_time():
    from benchmark.counts import encoding_rates
    run = dict(mode="h264", state="finished", streams=[dict(source=s, expected_frames=200) for s in "ab"],
               source_frame_rates={"a": 20, "b": 20}, transport=dict(bandwidth={"payload_kbps": 400},
               streams=[dict(sender=dict(published_frames=120, output_bytes=200000)) for _ in "ab"]))
    encoding_rates(run)
    assert run["transport"]["bandwidth"] == dict(payload_kbps=400, generated_kbps=320,
                                                 encoded_fps_per_camera=12, source_duration_s=10)
