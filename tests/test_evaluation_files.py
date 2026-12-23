"""Host-side file selection is limited to direct children of the evaluation folders."""

import os
from datetime import datetime, timezone

import pytest
from fastapi.testclient import TestClient

from benchmark.app import create_app
from benchmark.ros_runtime import RosRuntime


@pytest.fixture
def client(tmp_path):
    result = tmp_path / "result"
    runtime = RosRuntime(results_dir=result / "runs")
    with TestClient(create_app(tmp_path / "assets", runtime, result_dir=result)) as service:
        yield service


@pytest.mark.parametrize("kind,directory,name", [
    ("gt", "assets/trajectory", "正解 #1.TXT"),
    ("estimate", "result/triorb_adapter/captures", "estimate.tum"),
    ("keyframe", "result/triorb_adapter/keyframes", "map.traj"),
    ("run", "result/runs", "benchmark-a.json"),
])
def test_list_and_read_evaluation_file(client, tmp_path, kind, directory, name):
    endpoint = f"/api/evaluation-files/{kind}"
    locations = {"estimate": "result/runs、assets/estimates", "keyframe": "assets/keyframes"}
    initial = locations.get(kind, directory)
    assert client.get(endpoint).json() == {"directory": initial, "files": []}
    folder = tmp_path / directory
    folder.mkdir(parents=True, exist_ok=True)
    payload = b'{"run":{"mode":"raw"}}\n' if kind == "run" else b"1 0 0 0 0 0 0 1\r\n"
    path = folder / name
    path.write_bytes(payload)
    os.utime(path, (1700000000, 1700000000))
    (folder / ("wrong.txt" if kind == "run" else "wrong.json")).write_text("other")
    listing = client.get(endpoint)
    assert listing.headers["cache-control"] == "no-store"
    assert listing.json() == {"directory": initial + "、" + directory if kind in locations else directory, "files": [{
        "name": name,
        "size_bytes": len(payload),
        "modified_at": datetime.fromtimestamp(1700000000, timezone.utc).isoformat(),
    }]}
    response = client.get(endpoint + "/content", params={"name": name})
    assert response.status_code == 200 and response.content == payload
    assert response.headers["content-type"].split(";")[0] == ("application/json" if kind == "run" else "text/plain")
    assert response.headers["cache-control"] == "no-store"
    path.unlink()
    assert client.get(endpoint + "/content", params={"name": name}).status_code == 404
    assert client.get(endpoint).json()["files"] == []


def test_list_newest_first_and_limit_readable_files(client, tmp_path):
    folder = tmp_path / "assets" / "trajectory"
    folder.mkdir(parents=True)
    endpoint = "/api/evaluation-files/gt"
    for name, stamp in [("a.dat", 100), ("b.csv", 300), ("c.txt", 200)]:
        file = folder / name
        file.write_text("1 0 0 0 0 0 0 1")
        os.utime(file, (stamp, stamp))
    outside = folder.parent / "private.txt"
    outside.write_text("outside")
    (folder / "linked.txt").symlink_to(outside)
    (folder / "linked-again.txt").hardlink_to(outside)
    (folder / "empty.txt").touch()
    (folder / ".hidden.txt").write_text("hidden")
    (folder / "other.json").write_text("{}")
    (folder / "nested.txt").mkdir()
    (folder / "nested.txt" / "child.txt").write_text("nested")
    assert [file["name"] for file in client.get(endpoint).json()["files"]] == ["b.csv", "c.txt", "a.dat"]
    for name in ("", ".hidden.txt", "../private.txt", str(outside), "linked.txt", "linked-again.txt",
                 "nested.txt", "nested.txt/child.txt", "a.dat\0.txt", "other.json", "empty.txt", "..\\private.txt"):
        response = client.get(endpoint + "/content", params={"name": name})
        assert response.status_code == 404, name
    assert client.get("/api/evaluation-files/unknown").status_code == 404
    assert client.get("/api/evaluation-files/unknown/content", params={"name": "a.dat"}).status_code == 404


def test_folder_symlinks_are_rejected_even_after_listing(client, tmp_path):
    base = tmp_path / "result" / "triorb_adapter"
    folder = base / "captures"
    folder.mkdir(parents=True)
    (folder / "estimate.txt").write_text("1 0 0 0 0 0 0 1")
    endpoint = "/api/evaluation-files/estimate"
    assert len(client.get(endpoint).json()["files"]) == 1
    base.rename(tmp_path / "elsewhere")
    base.symlink_to(tmp_path / "elsewhere", target_is_directory=True)
    assert client.get(endpoint).json()["files"] == []
    assert client.get(endpoint + "/content", params={"name": "estimate.txt"}).status_code == 404


def test_only_exact_run_trajectory_is_selectable_alongside_adapter(client, tmp_path):
    result = tmp_path / "result"
    endpoint = "/api/evaluation-files/estimate"
    folder = result / "poses" / ("a" * 32)
    folder.mkdir(parents=True)
    (folder / "trajectory.txt").write_text("1 0 0 0 0 0 0 1")
    (folder / "observations.csv").write_text("private")
    name = f"poses/{folder.name}/trajectory.txt"
    assert [f["name"] for f in client.get(endpoint).json()["files"]] == [name]
    assert client.get(endpoint + "/content", params={"name": name}).text == "1 0 0 0 0 0 0 1"
    legacy = result / "triorb_adapter" / "captures"
    legacy.mkdir(parents=True)
    (legacy / "older.tum").write_text("legacy")
    assert {f["name"] for f in client.get(endpoint).json()["files"]} == {name, "older.tum"}
    for filename in ("observations.csv", "metadata.json", "../trajectory.txt", "other.txt"):
        assert client.get(endpoint + "/content", params={
            "name": f"poses/{folder.name}/{filename}"}).status_code == 404
    assert client.get("/api/evaluation-files/gt/content", params={"name": name}).status_code == 404
    folder.rename(tmp_path / "other")
    folder.symlink_to(tmp_path / "other", target_is_directory=True)
    assert client.get(endpoint + "/content", params={"name": name}).status_code == 404
    assert [f["name"] for f in client.get(endpoint).json()["files"]] == ["older.tum"]
