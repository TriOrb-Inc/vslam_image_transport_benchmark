"""JSON reports shared by the run lifecycle and the HTTP export endpoint."""
from __future__ import annotations

from datetime import datetime, timezone
import json
import logging
from pathlib import Path
import uuid

from .counts import frame_counts


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_RESULTS_DIR = ROOT / "result" / "runs"


def export_payload(status: dict) -> dict:
    return {
        "schema_version": 1,
        "exported_at": datetime.now(timezone.utc).isoformat(),
        "run": status,
        "measurement_notes": [
            "遅延は単調時計で測定。bagのheader stampと現在の実時刻を直接比較しない。",
            "プレビュー受信数・transport処理数はSLAMの処理数や精度ではない。",
            "配信中のAPI出力は途中経過。自動保存には配信終了時の計測値を収録。",
            "E2Eは基準画像の配信から同じ撮影stampの姿勢の初回受信まで。DDS送信時刻が使えない画像は購読時刻を使用。",
            "AoIは最初から最後の基準画像の配信まで一定周期で評価。初回姿勢以前はnull。配信後の受信待ちはE2Eのみに反映。",
            "missingは上流との差。再生中の未到着や観測側の欠落も含む。SLAM内部は取り込んだ診断値のみ。",
            "frame_recordsは遅延後またはエンコーダー出力。帯域制限時は観測した送信時間または破棄理由も記録。各ノードのframe_records_truncatedは記録上限超過を示す。",
        ],
    }


def result_path(directory: Path, run_id: str) -> Path:
    return directory / f"benchmark-{run_id}.json"


def display_path(path: Path) -> str:
    return str(path.relative_to(ROOT) if path.is_relative_to(ROOT) else path)


def save_run(path: Path, status: dict) -> None:
    """Replace the previous report only after the whole JSON has been written."""
    path.parent.mkdir(parents=True, exist_ok=True)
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
        files = sorted(directory.glob("benchmark-*.json"), key=lambda p: p.stat().st_mtime_ns, reverse=True)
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
                    or path != result_path(directory, run["run_id"])):
                continue
            # Reject incomplete reports before they can break /api/status on startup.
            frame_counts(run)
            run.pop("frame_counts", None)
            for stream in run["streams"]:
                stream["preview_available"] = False
            run.update(result_file=display_path(path), result_save_error=None)
            return run
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            logging.exception("実験結果を読み込めませんでした。%s", path)
    return None
