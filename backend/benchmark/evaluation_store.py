"""Attach a planar trajectory evaluation to its verified, completed benchmark run."""
from __future__ import annotations

from contextlib import contextmanager
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
import os
import uuid

from .evaluation import EvaluationRequest
from .evaluation_files import EvaluationFiles
from .run_results import RUN_ID


@contextmanager
def _replace(fd, name, *, timestamp=None):
    """Publish a complete file, relative to the pinned directory only."""
    temp = f".{uuid.uuid4().hex}.tmp"
    handle = os.open(temp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644, dir_fd=fd)
    try:
        with os.fdopen(handle, "w", encoding="utf-8", newline="") as out:
            yield out
        if timestamp is not None:
            # Re-evaluating an old trajectory must not make it the latest playback.
            os.utime(temp, ns=(timestamp, timestamp), dir_fd=fd, follow_symlinks=False)
        os.replace(temp, name, src_dir_fd=fd, dst_dir_fd=fd)
    finally:
        try:
            os.unlink(temp, dir_fd=fd)
        except FileNotFoundError:
            pass


def _points(out, run_id, points):
    rows = csv.writer(out)
    rows.writerow(("run_id", "timestamp_s", "gt_x_m", "gt_y_m", "gt_yaw_deg", "aligned_x_m",
                   "aligned_y_m", "aligned_yaw_deg", "error_m", "yaw_error_deg", "rpe_m", "rpe_yaw_deg"))
    for p in points:
        sec, ns = divmod(int(p["t"]), 10**9)
        rows.writerow((run_id, f"{sec}.{ns:09d}", p["gtX"], p["gtY"], math.degrees(p["gtYaw"]),
                       p["x"], p["y"], math.degrees(p["yaw"]), p["error"], math.degrees(p["yawError"]),
                       p["rpe"], math.degrees(p["rpeYaw"]) if p["rpeYaw"] is not None else None))


def _verified_report(files, request):
    rid = request.run_id
    if not rid or not RUN_ID.fullmatch(rid):
        raise ValueError("実験IDが不正です。")
    name = f"benchmark-{rid}.json"
    try:
        report = files.open_file("run", f"{rid}/{name}")
        base = "runs"
    except FileNotFoundError:
        report = files.open_file("run", name)
        base = "poses"
    with report:
        original = os.fstat(report.fileno())
        data = json.load(report)
    run = data.get("run") if isinstance(data, dict) else None
    if (not isinstance(run, dict) or data.get("schema_version") != 1 or run.get("run_id") != rid
            or run.get("state") not in ("finished", "stopped", "error")):
        raise ValueError("保存済みの実験ID・終了状態を確認してください。")
    trajectory = f"{base}/{rid}/trajectory.txt"
    log = run.get("pose_log")
    recorded = log.get("trajectory_file") if isinstance(log, dict) else None
    if not isinstance(recorded, str) or not (recorded == trajectory or recorded.endswith("/" + trajectory)):
        raise ValueError("この実験の姿勢ログに対応する軌跡を確認できません。")
    with files.open_file("estimate", trajectory) as source:
        if source.read().decode("utf-8-sig") != request.estimate.removeprefix("\ufeff"):
            raise ValueError("保存済みの軌跡と一致しません。ホストから選び直してください。")
    directory = "result/runs" + (f"/{rid}" if base == "runs" else "")
    return data, directory, name, original


def save_evaluation(files: EvaluationFiles, request: EvaluationRequest, result: dict):
    data, directory, name, original = _verified_report(files, request)
    rid = request.run_id
    settings = request.settings.dict(by_alias=True)
    if settings["rpeMode"] == "time":
        settings.pop("rpeDelta")
        settings["rpeToleranceMs"] = 50
    else:
        settings.pop("rpeDeltaMs")
    record = {
        "schema_version": 1, "run_id": rid, "plane": "xy_yaw", "engine": result["engine"],
        "groundTruthName": request.ground_truth_name, "settings": settings,
        "ground_truth_sha256": hashlib.sha256(request.ground_truth.encode()).hexdigest(),
        "estimate_sha256": hashlib.sha256(request.estimate.encode()).hexdigest(),
        "units": {"ate": "m", "yaw": "deg", "rpe": "m", "rpeYaw": "deg"},
    }
    # One entry per distinct input and effective settings. Reopening the same plot is idempotent.
    key = hashlib.sha256(json.dumps(record, sort_keys=True).encode()).hexdigest()[:24]
    dest = f"result/runs/{rid}/evaluations/{key}"
    history = data["run"].setdefault("evaluations", [])
    if not isinstance(history, list) or not all(isinstance(item, dict) for item in history):
        raise ValueError("保存済みの評価一覧を読み取れません。")
    previous = next((item for item in history if item.get("evaluation_id") == key), {})
    record.update(evaluation_id=key, report_file=f"{directory}/{name}",
                  evaluated_at=previous.get("evaluated_at") or datetime.now(timezone.utc).isoformat(),
                  summary=result["summary"], summary_file=f"{dest}/trajectory-summary.json",
                  points_file=f"{dest}/trajectory-points.csv")
    with files.directory(dest, create=True) as fd:
        with _replace(fd, "trajectory-points.csv") as out:
            _points(out, rid, result["points"])
        with _replace(fd, "trajectory-summary.json") as out:
            json.dump(record, out, ensure_ascii=False, indent=2, allow_nan=False)
    if previous != record:
        if previous:
            history.remove(previous)
        history.append(record)
        with files.directory(directory) as fd:
            if not os.path.samestat(os.stat(name, dir_fd=fd, follow_symlinks=False), original):
                raise ValueError("評価中に実験ファイルが変更されました。再読み込みしてください。")
            with _replace(fd, name, timestamp=original.st_mtime_ns) as out:
                json.dump(data, out, ensure_ascii=False, indent=2, allow_nan=False)
    return record, history
