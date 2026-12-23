"""JSON reports shared by the run lifecycle and the HTTP export endpoint."""
from __future__ import annotations

from datetime import datetime, timezone
import json
import logging
import os
from pathlib import Path
import re
import uuid

from .counts import frame_counts


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_RESULTS_DIR = ROOT / "result" / "runs"
RUN_ID = re.compile(r"[0-9a-f]{32}")


def export_payload(status: dict) -> dict:
    return {
        "schema_version": 1,
        "exported_at": datetime.now(timezone.utc).isoformat(),
        "run": status,
        "measurement_notes": [
            "遅延は単調時計で測定。bagのheader stampと現在の実時刻を直接比較しない。",
            "ATE・RPEの評価を保存した場合はevaluationsに実験ID・GT・評価条件・集計結果と時系列CSVの場所を収録。XY平面とヨー角を評価。",
            "プレビュー受信数・transport処理数はSLAMの処理数や精度ではない。",
            "DDS統計は画像Readerの履歴遅延通知を数える。受信率は完了区間の予定枚数を分母とし、通知なし・複数経路・未完了時はnull。初期定位と本計測は別集計。",
            "配信中のAPI出力は途中経過。自動保存には配信終了時の計測値を収録。",
            "E2Eは基準画像の配信から同じ撮影stampの姿勢の初回受信まで。DDS送信時刻が使えない画像は購読時刻を使用。",
            "AoIは最初から最後の基準画像の配信まで一定周期で評価。初回姿勢以前はnull。配信後の受信待ちはE2Eのみに反映。",
            "missingは上流との差。再生中の未到着や観測側の欠落も含む。SLAM内部は取り込んだ診断値のみ。",
            "frame_recordsは遅延後またはエンコーダー出力。帯域制限時は観測した送信時間または破棄理由も記録。各ノードのframe_records_truncatedは記録上限超過を示す。",
            "H.264の圧縮前の選別は本計測のみ。transport.selectionに組数・理由別の破棄枚数を記録。選別前にE2E計測を開始し、DDS受信率の分母には間引いた画像も含む。",
        ],
    }


def result_path(directory: Path, run_id: str) -> Path:
    if not RUN_ID.fullmatch(run_id):
        raise ValueError("実験IDが不正です。")
    return directory / run_id / f"benchmark-{run_id}.json"


def prepare_run_directory(directory: Path, run_id: str) -> Path:
    """Reserve a fresh folder before exposing the ID to other local recorders."""
    folder = result_path(directory, run_id).parent
    folder.mkdir(parents=True, exist_ok=False)
    # A root container writes into a bind mount owned by the host user. Only the
    # new folder inherits that owner. Never change permissions on an existing run.
    if os.geteuid() == 0:
        owner = directory.stat()
        if owner.st_uid:
            try:
                os.chown(folder, owner.st_uid, owner.st_gid, follow_symlinks=False)
            except PermissionError:
                logging.warning("実験フォルダの所有者を保存先に合わせられませんでした。")
    return folder


def display_path(path: Path) -> str:
    return str(path.relative_to(ROOT) if path.is_relative_to(ROOT) else path)


def save_run(path: Path, status: dict) -> None:
    """Replace the previous report only after the whole JSON has been written."""
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.parent.is_symlink():
        raise OSError("保存先がシンボリックリンクです。")
    temporary = path.with_suffix(f".{uuid.uuid4().hex}.tmp")
    try:
        with temporary.open("x", encoding="utf-8") as output:
            json.dump(export_payload(status), output, ensure_ascii=False, indent=2, allow_nan=False)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def load_latest(directory: Path) -> dict | None:
    """Recover the latest complete report, including exports from before autosave."""
    try:
        reports = list(directory.glob("benchmark-*.json"))
        for child in directory.iterdir() if directory.is_dir() else ():
            if RUN_ID.fullmatch(child.name) and not child.is_symlink():
                path = result_path(directory, child.name)
                if path.is_file():
                    reports.append(path)
        files = sorted((p for p in reports if not p.is_symlink()),
                       key=lambda p: p.stat().st_mtime_ns, reverse=True)
    except OSError:
        logging.exception("実験結果の保存先を確認できませんでした。")
        return None
    for path in files:
        try:
            if path.is_symlink() or not path.is_file():
                continue
            with path.open(encoding="utf-8") as source:
                data = json.load(source)
            run = data["run"]
            if (data["schema_version"] != 1 or run["state"] not in ("finished", "stopped", "error")
                    or run["mode"] not in ("raw", "delay", "h264")
                    or not isinstance(run["logs"], list) or not isinstance(run["streams"], list)
                    or not isinstance(run["run_id"], str) or uuid.UUID(run["run_id"]).hex != run["run_id"]
                    or path not in (result_path(directory, run["run_id"]),
                                    directory / f"benchmark-{run['run_id']}.json")):
                continue
            # Reject incomplete reports before they can break /api/status on startup.
            frame_counts(run)
            run.pop("frame_counts", None)
            external = run["mode"] == "h264" and run["h264"]["decoder"] == "external"
            run["preview_enabled"] = not external
            for stream in run["streams"]:
                stream["preview_available"] = False
                if external:
                    stream["received_frames"] = None
            run.update(result_file=display_path(path), result_save_error=None)
            return run
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            logging.exception("実験結果を読み込めませんでした。%s", path)
    return None
