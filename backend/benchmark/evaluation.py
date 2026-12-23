"""TUM の時刻と欠測を整数 ns で処理し、平面上の姿勢誤差を evo で評価する。"""

from __future__ import annotations

import math
import re
from typing import Literal, NamedTuple

import evo
import numpy as np
from evo.core import filters, geometry, lie_algebra, metrics
from evo.core.trajectory import PosePath3D
from pydantic import Field, StrictStr, conint, validator

from .settings import SettingsModel


class EvaluationSettings(SettingsModel):
    alignment: Literal["none", "first", "se2"] = "none"
    max_gap_ms: conint(strict=True, ge=1) = Field(100, alias="maxGapMs")
    rpe_mode: Literal["time", "frames", "meters", "degrees"] = Field("time", alias="rpeMode")
    rpe_delta_ms: conint(strict=True, ge=51) = Field(500, alias="rpeDeltaMs")
    rpe_delta: float = Field(1.0, gt=0, alias="rpeDelta")

    @validator("rpe_delta")
    def validate_interval(cls, value, values):
        mode = values.get("rpe_mode")
        if mode == "frames" and (not value.is_integer() or value > 2**53 - 1):
            raise ValueError("フレーム間隔は正の整数で指定してください。")
        if mode == "degrees" and value > 180:
            raise ValueError("回転角度は180度以内で指定してください。")
        return value


class EvaluationRequest(SettingsModel):
    ground_truth: StrictStr = Field(alias="groundTruth")
    estimate: StrictStr
    run_id: StrictStr | None = Field(None, regex=r"^[0-9a-f]{32}\Z")
    ground_truth_name: StrictStr | None = Field(None, alias="groundTruthName", max_length=512)
    settings: EvaluationSettings = Field(default_factory=EvaluationSettings)


class Pose(NamedTuple):
    t: int
    x: float
    y: float
    yaw: float

    def matrix(self) -> np.ndarray:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.array([[c, -s, 0, self.x], [s, c, 0, self.y], [0, 0, 1, 0], [0, 0, 0, 1]])


class Match(NamedTuple):
    gt: Pose
    estimate: Pose
    continuous: bool


_STAMP = re.compile(r"\+?(?=\d|\.\d)(\d*)(?:\.(\d{0,9})0*)?", re.ASCII)
_NUMBER = re.compile(r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?", re.ASCII)


def _read_tum(text: str, label: str, warnings: list[str]) -> list[Pose]:
    # evo の TUM リーダーは絶対時刻を float 秒に変換するため、ns での照合前には使わない。
    poses = []
    duplicates = 0
    for line_number, line in enumerate(text.lstrip("\ufeff").splitlines(), 1):
        fields = line.partition("#")[0].split()
        if not fields:
            continue
        prefix = f"{label} {line_number} 行目："
        if len(fields) != 8:
            raise ValueError(prefix + "TUM 形式の 8 列（秒 x y z qx qy qz qw）が必要です。")
        stamp = _STAMP.fullmatch(fields[0])
        if not stamp:
            raise ValueError(prefix + "時刻は 0 以上の秒数を小数点以下 9 桁以内で指定してください。")
        t = int(stamp[1] or "0") * 1_000_000_000 + int((stamp[2] or "").ljust(9, "0"))
        if poses and t < poses[-1].t:
            raise ValueError(prefix + "時刻が逆行しています。実験ごとにファイルを分けてください。")
        values = [float(v) if _NUMBER.fullmatch(v) else math.nan for v in fields[1:]]
        if not all(map(math.isfinite, values)):
            raise ValueError(prefix + "位置と姿勢には有限の数値が必要です。")
        x, y, _, *quat = values
        norm = math.hypot(*quat)
        if not norm or not math.isfinite(norm):
            raise ValueError(prefix + "クォータニオンを正規化できません。")
        a, b, c, d = (v / norm for v in quat)
        yaw = math.atan2(2 * (a * b + c * d), 1 - 2 * (b * b + c * c))
        if poses and t == poses[-1].t:
            poses.pop()
            duplicates += 1
        poses.append(Pose(t, x, y, yaw))
    if not poses:
        raise ValueError(f"{label} に TUM 形式の姿勢データがありません。")
    if duplicates:
        warnings.append(f"{label} の重複時刻 {duplicates} 件は最後の姿勢を採用しました。")
    return poses


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _associate(gt: list[Pose], estimate: list[Pose], max_gap: int) -> tuple[list[Match], int]:
    matches, covered = [], set()
    j = 0
    previous = None
    for pose in estimate:
        t = pose.t
        if not gt[0].t <= t <= gt[-1].t:
            continue
        while j + 1 < len(gt) and gt[j + 1].t <= t:
            if gt[j + 1].t - gt[j].t > max_gap:
                previous = None
            j += 1
        a = gt[j]
        if a.t == t:
            reference = a
            covered.add(j)
        else:
            b = gt[j + 1]
            if b.t - a.t > max_gap:
                continue
            f = (t - a.t) / (b.t - a.t)
            reference = Pose(t, a.x + f * (b.x - a.x), a.y + f * (b.y - a.y),
                             _wrap(a.yaw + f * _wrap(b.yaw - a.yaw)))
            covered.add(j if t - a.t <= b.t - t else j + 1)
        matches.append(Match(reference, pose, previous is not None and t - previous <= max_gap))
        previous = t
    if not matches:
        raise ValueError("対応する時刻がありません。両ファイルの時刻範囲、時刻の単位、補間の上限を確認してください。")
    return matches, len(covered)


def _align(ref: PosePath3D, est: PosePath3D, method: str, warnings: list[str]) -> None:
    if method == "first":
        est.align_origin(ref)
    elif method == "se2":
        # 2 次元の Umeyama 法なら、直線走行でも高さや縮尺を変えずに回転を推定できる。
        x, y = est.positions_xyz[:, :2].T, ref.positions_xyz[:, :2].T
        transform = np.eye(4)
        # 静止時や鏡像対称な点列では最適な回転が一意に決まらない。
        # 従来と同じ判定で重心だけを合わせる。共分散のランクだけでは鏡像を検出できない。
        x_mean, y_mean = x.mean(axis=1), y.mean(axis=1)
        covariance = (x - x_mean[:, None]) @ (y - y_mean[:, None]).T / est.num_poses
        if math.hypot(covariance.trace(), covariance[0, 1] - covariance[1, 0]) <= 1e-18:
            transform[:2, 3] = y_mean - x_mean
            warnings.append("軌跡から回転を特定できないため、重心の平行移動だけを適用しました。")
        else:
            # 小さな軌跡も同じ単位で正規化し、evo の絶対閾値によるランク落ちを防ぐ。
            factor = math.sqrt(max(1.0, 1.0 / float(np.max(np.abs(covariance)))))
            rotation, translation, _ = geometry.umeyama_alignment(x * factor, y * factor, with_scale=False)
            transform[:2, :2] = rotation
            transform[:2, 3] = translation / factor
        est.transform(transform)


def _time_pairs(matches: list[Match], delta: int):
    """各終点から指定時間だけ前の最近傍を探す。等距離なら早い方を採用する。"""
    start = 0
    for end, match in enumerate(matches):
        if not match.continuous:
            start = end
            continue
        target = match.gt.t - delta
        while start + 1 < end and 2 * target > matches[start].gt.t + matches[start + 1].gt.t:
            start += 1
        if abs(matches[start].gt.t - target) <= 50_000_000:
            yield start, end


def _pairs(matches: list[Match], est: PosePath3D, settings: EvaluationSettings):
    if settings.rpe_mode == "time":
        yield from _time_pairs(matches, settings.rpe_delta_ms * 1_000_000)
        return

    # evo の標準ペア選択を欠測で区切った推定軌跡ごとに適用する。
    boundaries = [i for i, m in enumerate(matches) if not m.continuous] + [len(matches)]
    delta = settings.rpe_delta
    for start, stop in zip(boundaries, boundaries[1:]):
        poses = est.poses_se3[start:stop]
        if settings.rpe_mode == "frames":
            pairs = filters.filter_pairs_by_index(poses, int(delta))
        elif settings.rpe_mode == "meters":
            pairs = filters.filter_pairs_by_path(poses, delta)
        else:
            pairs = filters.filter_pairs_by_angle(poses, delta, degrees=True)
        for i, j in pairs:
            yield start + i, start + j


def _stats(metric: metrics.PE) -> dict | None:
    if not metric.error.size:
        return None
    if not np.isfinite(metric.error).all():
        raise FloatingPointError
    stats = metric.get_all_statistics()
    return {
        "count": int(metric.error.size),
        **{key: float(stats[key]) for key in ("rmse", "mean", "median", "max")},
        "p95": float(np.percentile(metric.error, 95)),
    }


def _yaw(matrix: np.ndarray) -> float:
    return math.atan2(matrix[1, 0], matrix[0, 0])


def evaluate(request: EvaluationRequest) -> dict:
    try:
        with np.errstate(over="raise", invalid="raise"):
            return _evaluate(request)
    except (ArithmeticError, np.linalg.LinAlgError) as exc:
        raise ValueError("計算範囲を超えました。位置の値や単位を確認してください。") from exc
    except evo.EvoException as exc:
        raise ValueError(f"evo で軌跡を評価できませんでした。{exc}") from exc


def _evaluate(request: EvaluationRequest) -> dict:
    warnings = []
    settings = request.settings
    gt = _read_tum(request.ground_truth, "基準軌跡（GT）", warnings)
    estimate = _read_tum(request.estimate, "推定軌跡（SLAM）", warnings)
    matches, covered = _associate(gt, estimate, settings.max_gap_ms * 1_000_000)
    ref = PosePath3D(poses_se3=[m.gt.matrix() for m in matches])
    est = PosePath3D(poses_se3=[m.estimate.matrix() for m in matches])
    _align(ref, est, settings.alignment, warnings)

    ate = metrics.APE(metrics.PoseRelation.translation_part)
    yaw = metrics.APE(metrics.PoseRelation.rotation_angle_deg)
    ate.process_data((ref, est))
    yaw.process_data((ref, est))
    points = []
    for match, pose, error in zip(matches, est.poses_se3, ate.error):
        p = match.gt
        heading = _yaw(pose)
        points.append({
            "t": str(p.t), "continuous": match.continuous,
            "gtX": p.x, "gtY": p.y, "gtYaw": p.yaw,
            "x": float(pose[0, 3]), "y": float(pose[1, 3]), "yaw": heading,
            "error": float(error), "yawError": _wrap(heading - p.yaw),
            "rpe": None, "rpeYaw": None,
        })

    # RPE.process_data は時刻指定のペアを受け取らない。各ペアを同じ evo の
    # rpe_base で評価し、全連続区間の誤差をまとめて集計する。
    rpe = metrics.RPE(metrics.PoseRelation.translation_part)
    rotation = metrics.RPE(metrics.PoseRelation.rotation_angle_deg)
    distances, angles = [], []
    for i, j in _pairs(matches, est, settings):
        error = metrics.RPE.rpe_base(ref.poses_se3[i], ref.poses_se3[j], est.poses_se3[i], est.poses_se3[j])
        distance = float(np.linalg.norm(error[:3, 3]))
        distances.append(distance)
        angles.append(lie_algebra.so3_log_angle(error[:3, :3], degrees=True))
        points[j].update(rpe=distance, rpeYaw=_yaw(error))
    rpe.error, rotation.error = np.asarray(distances), np.asarray(angles)
    if not distances:
        tolerance = "（±50 ms）" if settings.rpe_mode == "time" else ""
        warnings.append(f"指定間隔{tolerance}に該当する連続区間がなく、RPE を算出できません。")
    if len(points) == 1:
        warnings.append("対応点が1点のみです。軌跡全体の精度は判断できません。")
    return {
        "engine": {"name": "evo", "version": evo.__version__.removeprefix("v")},
        "points": points,
        "summary": {
            "matched": len(matches), "total": len(estimate), "gtCovered": covered, "gtTotal": len(gt),
            "ate": _stats(ate), "yaw": _stats(yaw), "rpe": _stats(rpe), "rpeYaw": _stats(rotation),
            "warnings": warnings,
        },
    }
