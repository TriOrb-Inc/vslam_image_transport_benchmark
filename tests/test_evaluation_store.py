"""Per-run storage, versioned planar evaluations and legacy interoperability."""
import csv
import json
import os
from concurrent.futures import ThreadPoolExecutor

import pytest
from fastapi.testclient import TestClient

from benchmark.app import create_app
from benchmark.run_results import load_latest, save_run


RID = "c" * 32
OTHER = "e" * 32
TUM = "1.000000001 0 0 0 0 0 0 1\n1.100000001 2 0 0 0 0 0 1\n"
GT = TUM.replace(" 2 ", " 1 ")


def trial(root, rid=RID, legacy=False):
    base = root / "result/runs"
    folder = root / "result/poses" / rid if legacy else base / rid
    folder.mkdir(parents=True)
    trajectory = folder / "trajectory.txt"
    trajectory.write_text(TUM)
    report = (base if legacy else folder) / f"benchmark-{rid}.json"
    save_run(report, dict(run_id=rid, mode="raw", bag_id="bag", rate=1, state="finished", streams=[],
                          logs=["log"], pose_log={"saved": 2, "trajectory_file": str(trajectory)},
                          timing_trace={"images": [{"stamp_ns": "1000000001"}]}))
    return report, trajectory


def post(client, rid=RID, gt=GT, estimate=TUM, **settings):
    request = {"groundTruth": gt, "estimate": estimate, "settings": {"rpeDeltaMs": 100, **settings}}
    if rid is not None:
        request.update(run_id=rid, groundTruthName="基準.tum")
    return client.post("/api/evaluate", json=request)


@pytest.mark.parametrize("legacy", [False, True])
def test_select_save_export_reopen_and_import(tmp_path, legacy):
    report, trajectory = trial(tmp_path, legacy=legacy)
    runs = tmp_path / "result/runs"
    time = report.stat().st_mtime_ns
    with TestClient(create_app(tmp_path / "assets", result_dir=runs.parent)) as client:
        for kind, path, base in [("run", report, runs), ("estimate", trajectory, runs.parent)]:
            url = f"/api/evaluation-files/{kind}"
            entry, = client.get(url).json()["files"]
            assert entry["name"] == path.relative_to(base).as_posix()
            if kind == "estimate":
                assert entry["run_id"] == RID
            assert client.get(url + "/content", params={"name": entry["name"]}).content == path.read_bytes()
        data = post(client).json()
        saved = data["saved"]
        assert saved["plane"] == "xy_yaw" and saved["run_id"] == RID
        assert saved["groundTruthName"] == "基準.tum" and saved["settings"]["rpeDeltaMs"] == 100
        assert saved["summary"] == data["summary"]
        assert saved["summary"]["rpe"]["rmse"] == pytest.approx(1.)
        assert json.loads((tmp_path / saved["summary_file"]).read_text()) == saved
        with (tmp_path / saved["points_file"]).open(newline="") as f:
            first, second = csv.DictReader(f)
        assert first["timestamp_s"] == "1.000000001" and first["rpe_m"] == ""
        assert second["run_id"] == RID and float(second["rpe_m"]) == 1.
        assert report.stat().st_mtime_ns == time
        assert post(client).json()["saved"] == saved
        assert client.get("/api/status").json()["evaluations"] == [saved]
        assert client.get("/api/run-export").json()["run"]["evaluations"] == [saved]
        new = post(client, rpeDeltaMs=500).json()["saved"]
        assert new["summary"]["rpe"] is None
        changed = post(client, gt=TUM).json()["saved"]
        assert changed["ground_truth_sha256"] != saved["ground_truth_sha256"]
        assert len(list((runs / RID / "evaluations").iterdir())) == 3
        assert client.post("/api/run-counters", json={"run_id": RID, "counters": {"received_images": 2}}).is_success
        run = json.loads(report.read_text())["run"]
        assert run["evaluations"] == [saved, new, changed]
        assert run["slam_counts"]["received_images"] == 2
        assert run["timing_trace"]["images"][0]["stamp_ns"] == "1000000001"
        assert load_latest(runs)["evaluations"] == [saved, new, changed]
        assert list(runs.rglob("benchmark-*.json")) == [report]


def test_multiple_runs_match_only_verified_host_body(tmp_path):
    report, _ = trial(tmp_path)
    other, _ = trial(tmp_path, OTHER)
    os.utime(report, (100, 100))
    with TestClient(create_app(tmp_path / "assets", result_dir=tmp_path / "result")) as client:
        assert post(client, "../bad").status_code == 422
        assert "saved" not in post(client, None).json()
        assert "save_error" in post(client, "a"*32).json()
        mismatch = post(client, estimate=GT).json()
        assert mismatch.get("save_error") and mismatch["summary"]["ate"]["rmse"] == 0
        assert not (report.parent / "evaluations").exists()
        assert post(client).json()["saved"]["run_id"] == RID
        assert "evaluations" not in json.loads(other.read_text())["run"]
        assert client.get("/api/status").json()["run_id"] == OTHER
        assert load_latest(other.parent.parent)["run_id"] == OTHER


@pytest.mark.parametrize("fault", ["wrong_id", "wrong_log", "symlink", "broken_report"])
def test_invalid_association_never_modifies_report(tmp_path, fault):
    report, _ = trial(tmp_path)
    data = json.loads(report.read_text())
    if fault == "wrong_id":
        data["run"]["run_id"] = OTHER
    if fault == "wrong_log":
        data["run"]["pose_log"]["trajectory_file"] = f"result/runs/{OTHER}/trajectory.txt"
    if fault == "symlink":
        (report.parent / "evaluations").symlink_to(tmp_path)
    report.write_text(json.dumps(data))
    with TestClient(create_app(tmp_path / "assets", result_dir=tmp_path / "result")) as client:
        if fault == "broken_report":
            report.write_text("not json")
        before = report.read_bytes()
        response = post(client).json()
        assert "save_error" in response and "saved" not in response
        assert report.read_bytes() == before and not list(tmp_path.rglob("trajectory-points.csv"))


def test_concurrent_comparisons_preserve_both_settings(tmp_path):
    report, _ = trial(tmp_path)
    with TestClient(create_app(tmp_path / "assets", result_dir=tmp_path / "result")) as client:
        with ThreadPoolExecutor(max_workers=3) as pool:
            results = list(pool.map(lambda ms: post(client, rpeDeltaMs=ms).json()["saved"], [100, 200, 100]))
        assert results[0] == results[2]
        entries = json.loads(report.read_text())["run"]["evaluations"]
        assert len(entries) == 2 and all(v in entries for v in results)


def test_only_allowlisted_inputs_and_run_paths(tmp_path):
    report, trajectory = trial(tmp_path)
    for sub in ("estimates", "keyframes"):
        folder = tmp_path / "assets" / sub
        folder.mkdir(parents=True)
        (folder / "map.txt").write_text(TUM)
        (folder / "hidden.txt").symlink_to(trajectory)
    (report.parent / "metadata.json").write_text("{}")
    with TestClient(create_app(tmp_path / "assets", result_dir=tmp_path / "result")) as client:
        for kind, sub in [("estimate", "estimates"), ("keyframe", "keyframes")]:
            url = f"/api/evaluation-files/{kind}"
            files = client.get(url).json()["files"]
            entry, = [f for f in files if f["name"].startswith(sub)]
            assert "run_id" not in entry
            assert client.get(url + "/content", params={"name": entry["name"]}).text == TUM
            for name in (f"{sub}/../map.txt", f"{sub}/hidden.txt", f"runs/{RID}/observations.csv"):
                assert client.get(url + "/content", params={"name": name}).status_code == 404
        for name in (f"{RID}/metadata.json", f"{OTHER}/{report.name}", f"{RID}/../{report.name}"):
            assert client.get("/api/evaluation-files/run/content", params={"name": name}).status_code == 404
        original = report.parent
        original.rename(tmp_path / "moved")
        original.symlink_to(tmp_path / "moved")
        assert client.get("/api/evaluation-files/run").json()["files"] == []
        assert load_latest(tmp_path / "result/runs") is None
        assert "save_error" in post(client).json()
