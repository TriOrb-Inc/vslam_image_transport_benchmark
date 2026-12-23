"""Per-reader Fast DDS image history observations, independent of ROS image subscriptions."""

from __future__ import annotations

from collections import Counter
import os
from pathlib import Path
import re
import subprocess
import threading
import time
from typing import Callable


_GID = re.compile("[0-9a-f]{32}")


def _executable(env: dict[str, str]) -> str:
    if env.get("BENCHMARK_DDS_HISTORY_EXECUTABLE"):
        return env["BENCHMARK_DDS_HISTORY_EXECUTABLE"]
    from ament_index_python.packages import get_package_prefix
    return str(Path(get_package_prefix("benchmark_transport")) / "lib/benchmark_transport/dds_history")


class DdsHistory:
    """Read statistics from cooperating receivers. A notification is not a SLAM callback."""

    def __init__(self, mappings: list[dict], work_dir: Path, on_log: Callable[[str], None],
                 *, env: dict[str, str] | None = None):
        self._topics = {item["target"]: item["source"] for item in mappings}
        self._work_dir = work_dir
        self._log = on_log
        self._env = dict(os.environ if env is None else env)
        self._reader_topics: dict[str, str] = {}
        self._excluded: set[str] = set()
        self._prep = Counter()
        self._main = Counter()
        self._ready = threading.Event()
        self._measuring = threading.Event()
        self._lock = threading.Lock()
        self._error: str | None = None
        self._process: subprocess.Popen | None = None
        self._thread: threading.Thread | None = None
        self._closing = False

    def _fail(self, reason: str) -> None:
        with self._lock:
            if self._error:
                return
            self._error = f"DDS統計を計測できません。{reason}"
        self._log(self._error)

    def start(self) -> None:
        try:
            domain = int(self._env.get("ROS_DOMAIN_ID") or 0)
            command = [_executable(self._env), str(domain), *self._topics]
            self._process = subprocess.Popen(
                command, env=self._env, cwd=self._work_dir, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, encoding="utf-8", errors="replace", start_new_session=True,
            )
            self._thread = threading.Thread(target=self._pump, name="dds-history", daemon=True)
            self._thread.start()
            if not self._ready.wait(5):
                self._fail("統計の購読開始がタイムアウトしました。")
                self.close()
        except Exception as exc:
            self._fail(str(exc))
            self.close()

    def exclude_local(self, node) -> None:
        """Ignore the benchmark's preview and timing readers even with XML-enabled statistics."""
        try:
            local = (node.get_name(), node.get_namespace())
            gids = {bytes(endpoint.endpoint_gid)[:16].hex()
                    for target in self._topics
                    for endpoint in node.get_subscriptions_info_by_topic(target)
                    if (endpoint.node_name, endpoint.node_namespace) == local}
            with self._lock:
                self._excluded.update(gids)
        except Exception as exc:
            self._fail(f"ベンチマークの購読を識別できません。{exc}")

    def _pump(self) -> None:
        process = self._process
        try:
            for line in process.stdout:
                fields = line.split()
                if fields == ["DDS", "waiting"]:
                    self._log("DDS統計の発行元を1秒以内に確認できませんでした。"
                              "探索を続けますが、接続前の画像は計測できません。")
                elif fields == ["DDS", "ready"]:
                    self._ready.set()
                elif fields == ["DDS", "measuring"]:
                    self._measuring.set()
                elif len(fields) == 4 and fields[0] == "DDS" and _GID.fullmatch(fields[2]):
                    _, kind, gid, detail = fields
                    with self._lock:
                        if kind == "reader" and detail in self._topics:
                            self._reader_topics[gid] = detail
                        elif kind == "notice" and _GID.fullmatch(detail):
                            # Discovery can race the first notification. Resolve the topic
                            # when taking a snapshot, even if the reader has since departed.
                            counts = self._main if self._measuring.is_set() else self._prep
                            counts[gid, detail] += 1
        finally:
            if not self._closing:
                self._fail("収集プログラムが停止しました。Fast DDSとDockerイメージを確認してください。")
            self._ready.set()
            self._measuring.set()

    def start_main(self) -> None:
        """Use an acknowledged boundary in the same stream as statistics events."""
        if self._error or self._closing or self._measuring.is_set():
            return
        try:
            self._process.stdin.write("M")
            self._process.stdin.flush()
            if not self._measuring.wait(2):
                self._fail("本計測の開始がタイムアウトしました。")
        except OSError as exc:
            self._fail(str(exc))

    def _streams(self, counts: Counter) -> list[dict]:
        grouped = {target: [] for target in self._topics}
        for (gid, writer), count in sorted(counts.items()):
            target = self._reader_topics.get(gid)
            if target is not None and gid not in self._excluded:
                grouped[target].append(dict(gid=gid, writer_gid=writer, received_frames=count))
        # Never assume that a missing notice is a lost frame, or add different
        # readers' observations of the same image together.
        return [dict(source=self._topics[target], target=target, readers=readers,
                     received_frames=readers[0]["received_frames"]
                     if len(readers) == 1 and not self._error else None)
                for target, readers in grouped.items()]

    def snapshot(self) -> dict:
        with self._lock:
            state = ("error" if self._error else "closed" if self._closing
                     else "measuring" if self._measuring.is_set() else "preparing")
            return dict(state=state, error=self._error, streams=self._streams(self._main),
                        preparation_streams=self._streams(self._prep))

    def close(self) -> None:
        if self._closing:
            return
        process = self._process
        if process and process.poll() is None and not self._error:
            # Allow asynchronous statistics writers to flush the last samples.
            time.sleep(0.2)
        self._closing = True
        if not process:
            return
        try:
            process.stdin.close()  # EOF requests a graceful shutdown.
        except OSError:
            pass
        try:
            if process.wait(timeout=3):
                self._fail("収集プログラムの終了に失敗しました。")
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            self._fail("収集プログラムの終了がタイムアウトしました。")
        if self._thread and self._thread.ident:
            self._thread.join(timeout=1)
        process.stdout.close()
        if not self._error:
            snapshot = self.snapshot()
            if not any(s["readers"] for phase in ("streams", "preparation_streams")
                       for s in snapshot[phase]):
                self._log("対象画像のDDS履歴通知を取得できませんでした。"
                          "受信側の統計設定とROSドメインを確認してください。")
