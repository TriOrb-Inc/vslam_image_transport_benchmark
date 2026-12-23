"""ROS 不要の姿勢正規化・時刻照合・軌跡出力テスト。"""
import csv
import json
from types import SimpleNamespace as Obj

import pytest

from benchmark.evaluation import _read_tum
from benchmark.pose_log import NS, POSE_TYPES, PoseLog, valid_pose


RUN = "0123456789abcdef" * 2
REF = "/left"
STAMP = 1_730_000_000_000_000_123


def logger(root, kind="pose", mode="off", save=True):
    settings = {"initial_pose": {"mode": mode, "timeout_sec": 90},
                "timing": {"topic": "/estimate", "save_poses": save, "enabled": False},
                "pose_qos": {"depth": 100, "reliability": "best_effort", "durability": "volatile"}}
    return PoseLog(root / RUN, RUN, settings, save, REF, kind)


def message(stamp=STAMP, kind="pose", frame="map", child="body", x=1., w=1.):
    sec, nsec = divmod(stamp, NS)
    header = Obj(stamp=Obj(sec=sec, nanosec=nsec), frame_id=frame)
    p, q = Obj(x=x, y=-2., z=3.), Obj(x=0., y=0., z=0., w=w)
    pose = Obj(position=p, orientation=q)
    if kind == "pose":
        return Obj(header=header, pose=pose)
    if kind == "pose_covariance":
        return Obj(header=header, pose=Obj(pose=pose))
    if kind == "odometry":
        return Obj(header=header, child_frame_id=child, pose=Obj(pose=pose))
    return Obj(header=header, child_frame_id=child, transform=Obj(translation=p, rotation=q))


def read_rows(root, name="observations.csv"):
    with (root / RUN / name).open(encoding="utf-8", newline="") as source:
        return list(csv.DictReader(source))


def metadata(root):
    return json.loads((root / RUN / "metadata.json").read_text())


@pytest.mark.parametrize("kind", POSE_TYPES)
def test_common_pose_format_preserves_nanoseconds_and_frames(tmp_path, kind):
    log = logger(tmp_path, kind)
    initial = metadata(tmp_path)
    assert initial["state"] == "recording" and initial["received"] == 0
    assert initial["settings"]["pose_qos"]["depth"] == 100
    assert initial["settings"]["timing"]["topic"] == "/estimate"
    assert initial["ros_type"] == POSE_TYPES[kind] and initial["reference_topic"] == REF
    msg = message(kind=kind)
    assert valid_pose(msg, kind)
    log.image(REF, STAMP, STAMP, "main")
    assert log.pose(msg, 80) == ("main", STAMP)
    assert log.snapshot()["saved"] == 1
    log.close("finished", {})
    info = metadata(tmp_path)
    assert info["run_id"] == RUN and info["frame_id"] == "map"
    assert info["child_frame_id"] == ("body" if kind in ("odometry", "transform") else "")
    assert info["received"] == info["saved"] == 1 and info["state"] == "finished"
    assert info["error"] is None and not info["excluded"]
    tum = (tmp_path / RUN / "trajectory.txt").read_text()
    assert tum == "1730000000.000000123 1 -2 3 0 0 0 1\n"
    assert _read_tum(tum, "推定軌跡", [])[0].t == STAMP
    row, = read_rows(tmp_path)
    assert row["received_monotonic_ns"] == "80"
    assert row["header_stamp_ns"] == row["source_stamp_ns"] == str(STAMP)
    assert row["match"] == "matched" and row["valid"] == "1" and not row["reason"]
    assert {p.name for p in (tmp_path / RUN).iterdir()} == {
        "observations.csv", "trajectory.txt", "metadata.json"}


def test_repeat_excludes_late_preparation_and_restores_tum(tmp_path):
    log = logger(tmp_path, mode="repeat")
    for offset in (0, NS):
        log.image(REF, STAMP + offset, STAMP, "preparation", sent_monotonic_ns=100 + offset)
        log.image("/right", STAMP + offset + 1, STAMP + 1, "preparation")
    assert log.pose(message(STAMP + NS + 1), NS + 200) is None  # other camera
    assert log.pose(message(STAMP + NS), NS + 210) == ("preparation", STAMP)
    log.image(REF, STAMP + NS + 10, STAMP + 10, "main")
    assert log.pose(message(), NS + 240) == ("preparation", STAMP)
    assert log.pose(message(STAMP + NS + 10), NS + 300) == ("main", STAMP + 10)
    metrics = {"state": "ready", "sent_groups": 2, "stamp_offset_ns": str(NS)}
    log.close("finished", metrics)
    assert metadata(tmp_path)["initial_pose_metrics"] == metrics
    assert metadata(tmp_path)["reference_images"]["preparation"]["count"] == 2
    assert metadata(tmp_path)["reference_images"]["main"]["first_source_stamp_ns"] == str(STAMP + 10)
    assert log.snapshot()["excluded"] == {"preparation": 2, "unmatched": 1}
    assert (tmp_path / RUN / "trajectory.txt").read_text().split()[0] == "1730000000.000000133"
    rows = read_rows(tmp_path)
    assert rows[2]["phase"] == "preparation" and rows[2]["reason"] == "preparation"
    assert rows[3]["header_stamp_ns"] == str(STAMP + NS + 10)
    assert rows[3]["source_stamp_ns"] == str(STAMP + 10)
    mapping = read_rows(tmp_path, "image_stamps.csv")
    assert len(mapping) == 5 and mapping[3]["topic"] == "/right"
    assert mapping[3]["source_stamp_ns"] == str(STAMP + 1)
    assert mapping[3]["header_stamp_ns"] == str(STAMP + NS + 1)


def test_invalid_or_mismatched_pose_never_releases_wait_and_stays_in_csv(tmp_path):
    log = logger(tmp_path, mode="once")
    log.image(REF, STAMP, STAMP, "preparation", sent_monotonic_ns=70)
    assert log.pose(message(), 63) is None
    assert log.pose(message(STAMP + 1), 81) is None
    bad_stamp = message()
    bad_stamp.header.stamp.nanosec = NS
    for msg in (message(x=float("nan")), message(w=float("inf")), message(w=0.), bad_stamp):
        assert not valid_pose(msg, "pose")
        assert log.pose(msg, 87) is None
    log.close("error", {"state": "timeout"})
    assert [r["reason"] for r in read_rows(tmp_path)] == [
        "before_source", "unmatched", "non_finite", "non_finite", "invalid_quaternion", "invalid_stamp"]
    assert [r["valid"] for r in read_rows(tmp_path)] == ["1", "1", "0", "0", "0", "0"]
    assert log.snapshot()["received"] == 6 and log.snapshot()["saved"] == 0
    assert log.snapshot()["trajectory_file"] is None and not (tmp_path / RUN / "trajectory.txt").exists()
    assert metadata(tmp_path)["initial_pose_metrics"]["state"] == "timeout"


def test_live_timing_can_count_late_arrivals_but_tum_is_strictly_monotonic(tmp_path):
    log = logger(tmp_path, "odometry")
    for i in range(5):
        log.image(REF, i, i, "main")
    for i in (0, 2, 0, 1):
        assert log.pose(message(i, "odometry"), 100 + i) == ("main", i)
    assert log.pose(message(3, "odometry", child="other"), 105) is None
    assert log.pose(message(4, "odometry", frame="other"), 107) is None
    log.close("stopped", {})
    assert [r["reason"] for r in read_rows(tmp_path)] == [
        "", "", "duplicate", "out_of_order", "frame_changed", "frame_changed"]
    assert metadata(tmp_path)["excluded"] == {"duplicate": 1, "out_of_order": 1, "frame_changed": 2}
    assert metadata(tmp_path)["state"] == "stopped"
    assert [p.t for p in _read_tum((tmp_path / RUN / "trajectory.txt").read_text(), "推定", [])] == [0, 2]


def test_resolve_callback_races_and_ambiguous_stamps_on_close(tmp_path):
    log = logger(tmp_path)
    log.pose(message(100), 52)
    log.image(REF, 100, 100, "main", 50)  # callback arrived after pose
    log.pose(message(101), 53)
    log.image(REF, 101, 101, "main", 60)  # actual stale pose
    log.image(REF, 102, 102, "main", 70)
    log.pose(message(102), 80)
    log.image(REF, 102, 102, "main", 90)  # repeated stamp
    log.close("finished", {})
    assert [r["reason"] for r in read_rows(tmp_path)] == ["", "before_source", "ambiguous_source"]
    assert (tmp_path / RUN / "trajectory.txt").read_text().split()[0] == "0.000000100"
    assert log.snapshot()["saved"] == 1


@pytest.mark.parametrize("mode", ["off", "once", "advance", "repeat"])
def test_waiting_without_pose_storage(tmp_path, mode):
    log = logger(tmp_path, mode=mode, save=False)
    log.image(REF, STAMP, STAMP, "preparation")
    assert log.pose(message(), 123) == (None if mode == "off" else ("preparation", STAMP))
    log.image(REF, STAMP + 1, STAMP + 1, "main")
    assert log.pose(message(STAMP + 1), 124) is None
    log.close("stopped", {})
    if mode == "repeat":
        assert [p.name for p in (tmp_path / RUN).iterdir()] == ["image_stamps.csv"]
        assert len(read_rows(tmp_path, "image_stamps.csv")) == 2
    else:
        assert not (tmp_path / RUN).exists()
    assert log.snapshot()["saved"] == 0 and not log.snapshot()["trajectory_file"]


def test_no_overwrites_and_no_events_after_close(tmp_path):
    log = logger(tmp_path)
    log.image(REF, STAMP, STAMP, "main")
    log.pose(message(), 101)
    with pytest.raises(FileExistsError):
        logger(tmp_path)
    path = tmp_path / RUN / "trajectory.txt"
    path.write_text("existing file")
    log.close("finished", {})
    log.close("stopped", {})
    assert path.read_text() == "existing file" and log.snapshot()["error"]
    assert metadata(tmp_path)["state"] == "error" and log.snapshot()["saved"] == 0
    assert log.pose(message(), 102) is None and log.snapshot()["received"] == 1


def test_bounded_reference_memory_reports_error_but_keeps_observations(tmp_path, monkeypatch):
    monkeypatch.setattr("benchmark.pose_log.MAX_REFERENCE_STAMPS", 1)
    log = logger(tmp_path)
    for i in (0, 1):
        log.image(REF, i, i, "main")
        log.pose(message(i), i + 10)
    log.close("finished", {})
    assert log.snapshot()["error"] and metadata(tmp_path)["state"] == "error"
    assert [r["reason"] for r in read_rows(tmp_path)] == ["", "unmatched"]
