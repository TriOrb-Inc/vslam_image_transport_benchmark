"""Read-only discovery of standalone SQLite bags and rosbag2 split directories."""

from __future__ import annotations

import sqlite3
import threading
from contextlib import closing
from io import BytesIO
from pathlib import Path

import yaml
from PIL import Image
from rosbags.serde import SerdeError
from rosbags.typesys import Stores, get_typestore


IMAGE_TYPES = {"sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"}
_TYPES = get_typestore(Stores.ROS2_JAZZY)
_UNKNOWN_IMAGE = {"width": None, "height": None, "encoding": None}


def _image_info(connection: sqlite3.Connection, topic_id: int, stamp: int, msg_type: str) -> dict:
    """Read one recorded image per topic without starting ROS or decoding its pixels."""
    row = connection.execute(
        "SELECT data FROM messages WHERE topic_id=? AND timestamp=? ORDER BY id LIMIT 1",
        (topic_id, stamp),
    ).fetchone()
    if not row or not isinstance(row[0], bytes):
        return _UNKNOWN_IMAGE
    try:
        message = _TYPES.deserialize_cdr(memoryview(row[0]), msg_type)
        if msg_type == "sensor_msgs/msg/Image":
            return {"width": message.width or None, "height": message.height or None,
                    "encoding": message.encoding.strip() or None}
        # CompressedImage carries dimensions in the image file and optionally
        # the original ROS encoding before the semicolon in its format field.
        original, separator, _ = message.format.partition(";")
        with Image.open(BytesIO(message.data), formats=("JPEG", "PNG", "WEBP")) as image:
            encoding = original.strip() if separator else ""
            return {"width": image.width, "height": image.height,
                    "encoding": encoding or f"{image.format} ({image.mode})"}
    except (SerdeError, OSError, ValueError, SyntaxError, Image.DecompressionBombError):
        # A missing or unreadable sample must not prevent listing or playing the bag.
        return _UNKNOWN_IMAGE


class CatalogError(ValueError):
    pass


class BagCatalog:
    def __init__(self, assets_dir: Path):
        self.root = assets_dir.resolve()
        self._cache: dict[str, tuple[tuple, dict]] = {}
        self._lock = threading.Lock()

    def _contained(self, path: Path) -> Path:
        try:
            resolved = path.resolve()
        except RuntimeError as exc:
            raise CatalogError("bagのパスに循環したシンボリックリンクがあります。") from exc
        if not resolved.is_relative_to(self.root):
            raise CatalogError("assets ディレクトリ外のファイルは選択できません。")
        return resolved

    def _files(self, path: Path) -> list[Path]:
        self._contained(path)
        if path.is_file() and path.suffix == ".db3":
            return [path]
        metadata_path = path / "metadata.yaml"
        if not path.is_dir() or not metadata_path.is_file():
            raise CatalogError("SQLite形式の .db3 または metadata.yaml を含むbagディレクトリを選んでください。")
        self._contained(metadata_path)
        metadata = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))
        if not isinstance(metadata, dict) or not isinstance(metadata.get("rosbag2_bagfile_information"), dict):
            raise CatalogError("metadata.yaml の形式が不正です。")
        info = metadata["rosbag2_bagfile_information"]
        if info.get("storage_identifier") != "sqlite3":
            raise CatalogError("初期版はSQLite形式のrosbag2 (.db3) に対応しています。")
        if info.get("compression_mode") not in (None, "", "none"):
            raise CatalogError("bag全体・メッセージの圧縮には未対応です。非圧縮のSQLite bagを使用してください。")
        names = info.get("relative_file_paths", [])
        if not isinstance(names, list) or not names or not all(isinstance(name, str) for name in names):
            raise CatalogError("metadata.yaml にbagファイルがありません。")
        files = []
        for name in names:
            candidate = self._contained(path / name)
            if not candidate.is_relative_to(path.resolve()) or candidate.suffix != ".db3" or not candidate.is_file():
                raise CatalogError("metadata.yaml のbagファイル指定が不正、またはファイルがありません。")
            files.append(candidate)
        if len(set(files)) != len(files):
            raise CatalogError("metadata.yaml のbagファイル指定が重複しています。")
        return files

    def _inspect(self, path: Path) -> dict:
        bag_id = path.relative_to(self.root).as_posix()
        files = self._files(path)
        signature_files = files + ([path / "metadata.yaml"] if path.is_dir() else [])
        signature = tuple((str(file), file.stat().st_size, file.stat().st_mtime_ns) for file in signature_files)
        cached = self._cache.get(bag_id)
        if cached and cached[0] == signature:
            return cached[1]
        topics: dict[str, dict] = {}
        first = last = None
        message_count = 0
        for file in files:
            with closing(sqlite3.connect(file.resolve().as_uri() + "?mode=ro", uri=True)) as connection:
                connection.execute("PRAGMA query_only = ON")
                counts = {
                    row[0]: row[1:]
                    for row in connection.execute(
                        "SELECT topic_id, COUNT(*), MIN(timestamp), MAX(timestamp) FROM messages GROUP BY topic_id"
                    )
                }
                for topic_id, name, msg_type, serialization in connection.execute(
                    "SELECT id, name, type, serialization_format FROM topics ORDER BY id"
                ):
                    count, start, end = counts.get(topic_id, (0, None, None))
                    message_count += count
                    if start is not None:
                        first = min(first, start) if first is not None else start
                        last = max(last, end) if last is not None else end
                    if msg_type not in IMAGE_TYPES:
                        continue
                    if serialization != "cdr":
                        raise CatalogError(f"未対応のシリアライズ形式です: {serialization}")
                    previous = topics.get(name)
                    if previous and previous["type"] != msg_type:
                        raise CatalogError(f"分割bag内でtopicの型が異なります: {name}")
                    if not previous:
                        topics[name] = {
                            "name": name,
                            "type": msg_type,
                            "message_count": 0,
                            "first_timestamp_ns": None,
                            "last_timestamp_ns": None,
                            **_UNKNOWN_IMAGE,
                            # Keep ROS names independent of the display number.
                            "suggested_target": name,
                        }
                    topic = topics[name]
                    topic["message_count"] += count
                    if start is not None and (topic["first_timestamp_ns"] is None or start < topic["first_timestamp_ns"]):
                        topic["first_timestamp_ns"] = start
                        topic.update(_image_info(connection, topic_id, start, msg_type))
                    if end is not None and (topic["last_timestamp_ns"] is None or end > topic["last_timestamp_ns"]):
                        topic["last_timestamp_ns"] = end
        # Number each image topic once, before selecting streams for a run.
        for number, topic in enumerate(topics.values(), start=1):
            topic["camera_number"] = number
            start = topic["first_timestamp_ns"]
            end = topic["last_timestamp_ns"]
            duration = (end - start) / 1e9 if start is not None and end is not None else 0
            topic["recorded_rate_hz"] = (topic["message_count"] - 1) / duration if duration > 0 and topic["message_count"] > 1 else None
        result = {
            "id": bag_id,
            "name": path.name,
            "size_bytes": sum(file.stat().st_size for file in files),
            "duration_sec": (last - first) / 1e9 if first is not None else 0,
            "message_count": message_count,
            "topics": list(topics.values()),
            "error": None,
        }
        self._cache[bag_id] = (signature, result)
        return result

    def list_bags(self) -> list[dict]:
        with self._lock:
            if not self.root.is_dir():
                return []
            directories = sorted(file.parent for file in self.root.rglob("metadata.yaml"))
            # Treat a split recording as one item; never offer its parts a second time.
            candidates = directories + [
                path for path in sorted(self.root.rglob("*.db3"))
                if not any(path.is_relative_to(directory) for directory in directories)
            ]
            result = []
            for path in sorted(candidates):
                try:
                    result.append(self._inspect(path))
                except (CatalogError, OSError, sqlite3.Error, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
                    result.append({
                        "id": path.relative_to(self.root).as_posix(), "name": path.name,
                        "size_bytes": 0, "duration_sec": 0, "message_count": 0,
                        "topics": [], "error": str(exc),
                    })
            return result

    def resolve(self, bag_id: str) -> tuple[Path, dict]:
        # Only exact catalog IDs are accepted, including after symlink resolution.
        if not bag_id or Path(bag_id).is_absolute() or ".." in Path(bag_id).parts:
            raise CatalogError("bagの指定が不正です。")
        for bag in self.list_bags():
            if bag["id"] == bag_id:
                if bag["error"]:
                    raise CatalogError(bag["error"])
                return self._contained(self.root / bag_id), bag
        raise CatalogError("指定したbagはassets内にありません。一覧を更新してください。")
