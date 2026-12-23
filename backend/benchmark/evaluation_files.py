"""Allow-listed SLAM inputs, including bundled and legacy benchmark runs."""
from __future__ import annotations

import os
import re
import stat
from contextlib import ExitStack, contextmanager
from datetime import datetime, timezone
from pathlib import Path
from typing import BinaryIO

from .run_results import RUN_ID


DIRECTORIES = {
    "gt": "assets/trajectory",
    "estimate": "result/triorb_adapter/captures",  # Old unqualified names remain valid.
    "keyframe": "result/triorb_adapter/keyframes",
    "run": "result/runs",
}
INPUTS = {"estimate": "estimates", "keyframe": "keyframes"}
TRAJECTORY_SUFFIXES = {".txt", ".tum", ".traj", ".dat", ".csv"}
POSE_PATH = re.compile(r"(runs|poses)/([0-9a-f]{32})/trajectory\.txt")
REPORT_PATH = re.compile(r"([0-9a-f]{32})/benchmark-\1\.json")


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
    def directory(self, directory: str, *, create=False):
        # Pin each directory while it is in use. Never follow a symlink, even if
        # a path is replaced between browsing the list and opening the file.
        root, *parts = directory.split("/")
        with ExitStack() as stack:
            fd = None
            for part in (self.roots[root], *parts):
                if create and fd is not None:
                    try:
                        os.mkdir(part, dir_fd=fd)
                    except FileExistsError:
                        pass
                fd = os.open(part, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=fd)
                stack.callback(os.close, fd)
            yield fd

    def _flat_files(self, kind, directory, prefix=""):
        try:
            with self.directory(directory) as fd, os.scandir(fd) as entries:
                for entry in entries:
                    if not _valid_name(kind, entry.name):
                        continue
                    try:
                        info = entry.stat(follow_symlinks=False)
                    except OSError:
                        continue
                    if _usable(info):
                        yield info.st_mtime_ns, prefix + entry.name, info.st_size, None
        except (FileNotFoundError, NotADirectoryError):
            pass

    def _run_files(self, kind, base):
        try:
            with self.directory(f"result/{base}") as root, os.scandir(root) as entries:
                for entry in entries:
                    rid = entry.name
                    if not RUN_ID.fullmatch(rid):
                        continue
                    filename = f"benchmark-{rid}.json" if kind == "run" else "trajectory.txt"
                    name = f"{rid}/{filename}" if kind == "run" else f"{base}/{rid}/{filename}"
                    try:
                        with self.directory(f"result/{base}/{rid}") as fd:
                            info = os.stat(filename, dir_fd=fd, follow_symlinks=False)
                        if not _usable(info):
                            continue
                        link = None
                        if kind == "estimate":
                            report = f"benchmark-{rid}.json"
                            if base == "runs":
                                report = f"{rid}/{report}"
                            try:
                                with self.open_file("run", report):
                                    link = rid
                            except OSError:
                                pass  # Standalone TUMs are still usable for manual evaluation.
                        yield info.st_mtime_ns, name, info.st_size, link
                    except OSError:
                        continue
        except (FileNotFoundError, NotADirectoryError):
            pass

    def list_files(self, kind: str) -> dict:
        directory = DIRECTORIES[kind]
        files = list(self._flat_files(kind, directory))
        if kind in INPUTS:
            folder = INPUTS[kind]
            additional = list(self._flat_files(kind, f"assets/{folder}", folder + "/"))
            locations = [f"assets/{folder}"]
            if kind == "estimate":
                locations.insert(0, "result/runs")
                additional.extend(self._run_files(kind, "runs"))
                legacy = list(self._run_files(kind, "poses"))
                if legacy:
                    locations.append("result/poses")
                    additional.extend(legacy)
            if files:
                locations.append(directory)
            directory = "、".join(locations)
            files.extend(additional)
        elif kind == "run":
            files.extend(self._run_files(kind, "runs"))
        return {"directory": directory, "files": [
            {"name": name, "size_bytes": size,
             "modified_at": datetime.fromtimestamp(mtime / 1e9, timezone.utc).isoformat(),
             **({"run_id": rid} if rid else {})}
            for mtime, name, size, rid in sorted(files, reverse=True)
        ]}

    def open_file(self, kind: str, name: str) -> BinaryIO:
        directory = DIRECTORIES[kind]
        pose = POSE_PATH.fullmatch(name) if kind == "estimate" else None
        report = REPORT_PATH.fullmatch(name) if kind == "run" else None
        if pose:
            directory, name = f"result/{pose[1]}/{pose[2]}", "trajectory.txt"
        elif report:
            directory, name = f"result/runs/{report[1]}", f"benchmark-{report[1]}.json"
        elif kind in INPUTS and name.startswith(INPUTS[kind] + "/"):
            directory, name = f"assets/{INPUTS[kind]}", name.split("/", 1)[1]
        if not _valid_name(kind, name):
            raise FileNotFoundError
        with self.directory(directory) as fd:
            def opener(path, flags):
                return os.open(path, flags | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=fd)

            source = open(name, "rb", opener=opener)
        if not _usable(os.fstat(source.fileno())):
            source.close()
            raise FileNotFoundError
        return source
