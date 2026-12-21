"""TUM入力から評価結果まで、既存の時間基準とevo標準のRPEを検証する。"""

import math

import pytest
from evo.core import metrics
from evo.core.trajectory import PosePath3D
from evo.core.units import Unit
from fastapi.testclient import TestClient

from benchmark.app import create_app


@pytest.fixture
def client(tmp_path):
    with TestClient(create_app(tmp_path)) as service:
        yield service


def row(t, x=0, y=0, yaw=0):
    half = math.radians(yaw) / 2
    return f"{t} {x} {y} 0 0 0 {math.sin(half)} {math.cos(half)}"


def tum(*poses):
    return "\n".join(row(*pose) for pose in poses)


def evaluate(client, gt, estimate, **settings):
    body = {"groundTruth": gt, "estimate": estimate}
    if settings:
        body["settings"] = settings
    response = client.post("/api/evaluate", json=body)
    assert response.status_code == 200, response.text
    return response.json()


def test_exact_nanoseconds_interpolation_and_xy_projection(client):
    gt = "\ufeff# test\r\n1700000000.000000001 1e-3 -2 3 0 0 2 2 # a\n" + row("1700000000.000000003", 2)
    result = evaluate(client, gt, row("1700000000.000000002"), alignment="none")
    assert result["engine"]["name"] == "evo"
    assert result["engine"]["version"]
    (point,) = result["points"]
    assert point["t"] == "1700000000000000002"
    assert point["gtX"] == pytest.approx(1.0005)
    assert point["gtY"] == -1
    assert point["gtYaw"] == pytest.approx(math.pi / 4)
    assert point["error"] == pytest.approx(math.hypot(1.0005, -1))
    assert any("1点" in w.replace(" ", "") for w in result["summary"]["warnings"])


@pytest.mark.parametrize("bad", [
    "1 2 3", row("1.0000000001"), row(-1), row(0.5), row(2, "NaN"),
    row(2, "0x4"), row(2, "Infinity"), "2 0 0 0 0 0 0 0",
])
def test_invalid_tum_reports_line_number(client, bad):
    response = client.post("/api/evaluate", json={"groundTruth": row(1), "estimate": "#\n" + row(1) + "\n" + bad})
    assert response.status_code == 400
    assert "3行目" in response.json()["detail"].replace(" ", "")


@pytest.mark.parametrize("settings", [
    {"alignment": "sim3"}, {"maxGapMs": 0}, {"rpeDeltaMs": 50},
    {"rpeMode": "unknown"}, {"rpeMode": "frames", "rpeDelta": 1.5},
    {"rpeMode": "meters", "rpeDelta": 0}, {"rpeMode": "degrees", "rpeDelta": 181},
])
def test_invalid_settings(client, settings):
    body = {"groundTruth": row(1), "estimate": row(1), "settings": settings}
    assert client.post("/api/evaluate", json=body).status_code == 422


def test_last_duplicate_wins_without_extrapolation(client):
    gt = tum((1, 10), (1, 11), (1.1, 12))
    estimate = tum((0,), (1, 11), (1.01, 11.1), (1.1, 12), (2,))
    summary = evaluate(client, gt, estimate, alignment="none")["summary"]
    assert any("GT" in w and "重複" in w for w in summary["warnings"])
    assert (summary["matched"], summary["total"]) == (3, 5)
    assert (summary["gtCovered"], summary["gtTotal"]) == (2, 2)
    assert summary["ate"]["max"] == pytest.approx(0)
    for invalid in (row(2), "# comment only"):
        response = client.post("/api/evaluate", json={"groundTruth": gt, "estimate": invalid})
        assert response.status_code == 400


def test_interpolate_heading_across_180_degrees_and_keep_error_sign(client):
    gt = tum((0, 0, 0, 179), (0.1, 0, 0, -179))
    estimate = tum((0, 0, 0, -179), (0.05, 0, 0, 180), (0.1, 0, 0, 179))
    result = evaluate(client, gt, estimate, alignment="none")
    assert [p["yawError"] for p in result["points"]] == pytest.approx([math.pi / 90, 0, -math.pi / 90])
    assert result["summary"]["yaw"]["mean"] == pytest.approx(4 / 3)
    assert result["summary"]["yaw"]["rmse"] == pytest.approx(math.sqrt(8 / 3))


@pytest.mark.parametrize("settings", [{}, {"maxGapMs": 100}])
def test_default_alignment_keeps_position_and_heading_offsets(client, settings):
    gt = tum((0,), (0.1, 1))
    estimate = tum((0, 3, 4, 30), (0.1, 4, 4, 30))
    summary = evaluate(client, gt, estimate, **settings)["summary"]
    assert summary["ate"]["rmse"] == pytest.approx(5)
    assert summary["yaw"]["rmse"] == pytest.approx(30)


@pytest.mark.parametrize("alignment", ["se2", "first", "none"])
def test_rigid_alignment_preserves_relative_motion(client, alignment):
    gt = tum((0,), (0.1, 1, 0, 45), (0.2, 1, 1, 90))
    estimate = tum((0, 10, 20, 90), (0.1, 10, 21, 135), (0.2, 9, 21, 180))
    summary = evaluate(client, gt, estimate, alignment=alignment, rpeDeltaMs=100)["summary"]
    assert summary["rpe"]["count"] == 2
    assert summary["rpe"]["max"] == pytest.approx(0)
    assert summary["rpeYaw"]["max"] == pytest.approx(0)
    assert summary["ate"]["max"] == pytest.approx(math.hypot(9, 21) if alignment == "none" else 0)
    assert summary["yaw"]["max"] == pytest.approx(90 if alignment == "none" else 0)


def test_se2_fixed_scale_and_stationary_fallback(client):
    gt = tum((0,), (0.1, 1), (0.2, 2))
    estimate = tum((0,), (0.1, 2), (0.2, 4))
    summary = evaluate(client, gt, estimate, alignment="se2", rpeDeltaMs=100)["summary"]
    assert summary["ate"]["rmse"] == pytest.approx(math.sqrt(2 / 3))
    assert summary["rpe"]["rmse"] == pytest.approx(1)
    first = evaluate(client, gt, estimate, alignment="first")["summary"]["ate"]
    assert (first["max"], first["median"], first["p95"]) == pytest.approx((2, 1, 1.9))
    stationary = tum((0, 10), (0.1, 10), (0.2, 10))
    fixed = evaluate(client, gt, stationary, alignment="se2")["summary"]
    assert any("平行移動" in warning for warning in fixed["warnings"])


def test_se2_ambiguous_rotation_preserves_heading(client):
    # 左右反転した正方形はどの回転でも同じ二乗誤差になる。
    gt = tum((0,), (0.1, 1), (0.2, 1, 1), (0.3, 0, 1))
    estimate = tum((0,), (0.1, -1), (0.2, -1, 1), (0.3, 0, 1))
    summary = evaluate(client, gt, estimate, alignment="se2")["summary"]
    assert summary["yaw"]["max"] == pytest.approx(0)
    assert any("平行移動" in warning for warning in summary["warnings"])


def test_overflow_is_reported_as_invalid_data(client):
    body = {"groundTruth": row(1), "estimate": row(1, "1e200"), "settings": {"alignment": "none"}}
    response = client.post("/api/evaluate", json=body)
    assert response.status_code == 400
    assert "計算範囲" in response.json()["detail"]


def test_neither_rpe_nor_interpolation_crosses_a_gap(client):
    sparse = tum((0,), (0.05,), (0.5,), (0.55,))
    dense = "\n".join(row(i / 20) for i in range(12))
    for gt, estimate in ((sparse, dense), (dense, sparse)):
        result = evaluate(client, gt, estimate)
        assert [p["continuous"] for p in result["points"]] == [False, True, False, True]
        summary = result["summary"]
        assert summary["matched"] == 4
        assert summary["rpe"] is None and summary["rpeYaw"] is None
        assert any("RPE" in warning for warning in summary["warnings"])
        relaxed = evaluate(client, gt, estimate, maxGapMs=500)["summary"]
        assert relaxed["matched"] == len(estimate.splitlines())
        assert relaxed["rpe"]["count"] > 0


def test_time_rpe_nearest_start_tolerance_and_initial_heading(client):
    gt = tum((0,), (0.05,), (0.449,), (0.55, 1))
    estimate = tum((0, 12), (0.05, 0, 0, 90), (0.449,), (0.55, 0, 2, 60))
    result = evaluate(client, gt, estimate, maxGapMs=500)
    assert result["points"][2]["rpe"] is None
    assert result["summary"]["rpe"]["count"] == 1
    assert result["points"][3]["rpe"] == pytest.approx(1)
    assert result["points"][3]["rpeYaw"] == pytest.approx(-math.pi / 6)
    assert result["summary"]["rpeYaw"]["mean"] == pytest.approx(30)


@pytest.mark.parametrize("mode,delta,ends,step", [
    ("frames", 2, [2, 4, 7], 2),
    ("meters", 0.9, [1, 2, 3, 4, 6, 7, 8], 1),
    ("degrees", 75, [3, 8], 3),
])
def test_evo_consecutive_pairs_follow_estimate_and_restart_after_gaps(client, mode, delta, ends, step):
    times = [0, 0.05, 0.1, 0.15, 0.2, 0.5, 0.55, 0.6, 0.65]
    gt = "\n".join(row(t) for t in times)
    estimate = "\n".join(row(t, x=i, yaw=-30 * i) for i, t in enumerate(times))
    result = evaluate(client, gt, estimate, rpeMode=mode, rpeDelta=delta)
    assert [i for i, p in enumerate(result["points"]) if p["rpe"] is not None] == ends
    for i in ends:
        assert result["points"][i]["rpeYaw"] == pytest.approx(math.radians(-30 * step))
    assert result["summary"]["rpe"]["count"] == len(ends)
    assert result["summary"]["rpe"]["rmse"] == pytest.approx(step)
    assert result["summary"]["rpeYaw"]["rmse"] == pytest.approx(30 * step)


def test_time_rpe_matches_native_evo_on_uniform_trajectory(client):
    # 等間隔で欠測がない場合、200 ms の全終点は evo の 2 フレーム間隔と同じ。
    gt = [(i / 10, i, 0.1 * i, 20 * i) for i in range(7)]
    estimate = [(i / 10, i * 1.02, 0.2 * i, 23 * i - 4) for i in range(7)]
    result = evaluate(client, tum(*gt), tum(*estimate), alignment="none", rpeDeltaMs=200)

    def path(rows):
        angles = [math.radians(yaw) / 2 for _, _, _, yaw in rows]
        return PosePath3D(
            positions_xyz=[[x, y, 0] for _, x, y, _ in rows],
            orientations_quat_wxyz=[[math.cos(a), 0, 0, math.sin(a)] for a in angles],
        )

    paths = path(gt), path(estimate)
    for key, relation in (("rpe", metrics.PoseRelation.translation_part),
                          ("rpeYaw", metrics.PoseRelation.rotation_angle_deg)):
        native = metrics.RPE(relation, delta=2, delta_unit=Unit.frames, all_pairs=True)
        native.process_data(paths)
        assert [i for i, p in enumerate(result["points"]) if p[key] is not None] == native.delta_ids
        for stat in ("rmse", "mean", "median", "max"):
            assert result["summary"][key][stat] == pytest.approx(native.get_statistic(metrics.StatisticsType(stat)))
