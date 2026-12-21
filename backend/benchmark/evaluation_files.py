"""Read-only access to the four directories used for SLAM evaluation."""
from __future__ import annotations

import os
import stat
from contextlib import ExitStack, contextmanager
from datetime import datetime, timezone
from pathlib import Path
from typing import BinaryIO


DIRECTORIES = {
    "gt": "assets/trajectory",
    "estimate": "result/triorb_adapter/captures",
    "keyframe": "result/triorb_adapter/keyframes",
    "run": "result/runs",
}
TRAJECTORY_SUFFIXES = {".txt", ".tum", ".traj", ".dat", ".csv"}


def _valid_name(kind: str, name: str) -> bool:
    if not name.isprintable() or name.startswith(".") or "/" in name or "\\" in name:
        return False
    suffix = Path(name).suffix.lower()
    return suffix == ".json" if kind == "run" else suffix in TRAJECTORY_SUFFIXES


def _usable(info: os.stat_result) -> bool:
    return stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and info.st_size > 0


class EvaluationFiles:
    def __init__(self, assets_dir: Path, result_dir: Path):
        self.roots = {"assets": assets_dir, "result": result_dir}

    @contextmanager
    def _directory(self, directory: str):
        # Pin each directory while it is in use. Never follow a symlink, even if
        # a path is replaced between browsing the list and opening the file.
        root, *parts = directory.split("/")
        with ExitStack() as stack:
            fd = None
            for part in (self.roots[root], *parts):
                fd = os.open(part, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=fd)
                stack.callback(os.close, fd)
            yield fd

    def list_files(self, kind: str) -> dict:
        directory = DIRECTORIES[kind]
        files = []
        try:
            with self._directory(directory) as fd, os.scandir(fd) as entries:
                for entry in entries:
                    if not _valid_name(kind, entry.name):
                        continue
                    try:
                        info = entry.stat(follow_symlinks=False)
                    except OSError:
                        continue  # The recorder may have renamed or removed an entry.
                    if _usable(info):
                        files.append((info.st_mtime_ns, entry.name, info.st_size))
        except (FileNotFoundError, NotADirectoryError):
            pass  # The output directory may not exist before the first recording.
        return {"directory": directory, "files": [
            {"name": name, "size_bytes": size,
             "modified_at": datetime.fromtimestamp(mtime / 1e9, timezone.utc).isoformat()}
            for mtime, name, size in sorted(files, reverse=True)
        ]}

    def open_file(self, kind: str, name: str) -> BinaryIO:
        if not _valid_name(kind, name):
            raise FileNotFoundError
        with self._directory(DIRECTORIES[kind]) as fd:
            def opener(path, flags):
                return os.open(path, flags | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=fd)

            source = open(name, "rb", opener=opener)
        if not _usable(os.fstat(source.fileno())):
            source.close()
            raise FileNotFoundError
        return source
