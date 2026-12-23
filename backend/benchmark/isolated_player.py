"""Run a controllable player with its own Fast DDS profile.

rclpy in the web process can already have initialized Fast DDS. A new process
loads the per-run XML before creating any participant. Only small commands and
frame metadata cross this private socket, never the pixel buffers.
"""
from __future__ import annotations

from contextlib import ExitStack
from multiprocessing.connection import Connection
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading

from .image_player import ImagePlayer


class IsolatedPlayer:
    def __init__(self, bag: Path, mappings, clock, cancelled, *, strict_stamps, environment):
        self._args = (bag, mappings, clock, strict_stamps)
        self._cancelled = cancelled
        self._environment = environment
        self._resources = ExitStack()

    def __enter__(self):
        try:
            parent, child = socket.socketpair()
            self._channel = self._resources.enter_context(Connection(parent.detach()))
            with child:
                self._process = subprocess.Popen(
                    [sys.executable, "-m", __name__, str(child.fileno())],
                    pass_fds=(child.fileno(),), start_new_session=True,
                    env={**os.environ, **self._environment},
                )
            self._resources.callback(self._shutdown)
            self._call("open", *self._args)
            return self
        except BaseException:
            self._resources.close()
            raise

    def _shutdown(self):
        self._channel.close()
        try:
            self._process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            self._process.terminate()
            try:
                self._process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self._process.kill()
                self._process.wait()

    def __exit__(self, *exc):
        self._resources.close()

    def _call(self, method, *args, on_image=None):
        try:
            self._channel.send((method, args))
            while True:
                if not self._channel.poll(.1):
                    if self._cancelled.is_set():
                        raise InterruptedError("画像配信を停止しました。")
                    continue
                kind, data = self._channel.recv()
                if kind == "result":
                    return data
                if kind == "error":
                    raise RuntimeError(data)
                # Register the stamp before publishing, even for a very fast SLAM response.
                on_image(*data)
                self._channel.send(not self._cancelled.is_set())
        except (EOFError, OSError) as exc:
            raise RuntimeError("画像再生プロセスとの通信が終了しました。") from exc

    def remaining_counts(self):
        return self._call("remaining_counts")

    def group(self, reference, advance=False):
        return self._call("group", reference, advance)

    def next_stamps(self):
        return self._call("next_stamps")

    def wait_acked(self):
        self._call("wait_acked")

    def publish_group(self, group, offset, on_image):
        self._call("publish_group", group, offset, on_image=on_image)

    def play_remaining(self, rate, offset, on_image):
        self._call("play_remaining", rate, offset, on_image=on_image)


def serve(channel):
    def register(frame, stamp):
        channel.send(("image", (frame, stamp)))
        if not channel.recv():
            raise InterruptedError

    with channel:
        try:
            method, (bag, mappings, clock, strict) = channel.recv()
            if method != "open":
                raise ValueError("再生プロセスの初期化に失敗しました。")
            with ImagePlayer(bag, mappings, clock, threading.Event(), strict_stamps=strict) as player:
                commands = {func.__name__: func for func in (
                    player.group, player.remaining_counts, player.next_stamps, player.wait_acked,
                    player.publish_group, player.play_remaining,
                )}
                channel.send(("result", None))
                while True:
                    method, args = channel.recv()
                    if method in ("publish_group", "play_remaining"):
                        args = (*args, register)
                    value = commands[method](*args)
                    channel.send(("result", value))
        except (EOFError, BrokenPipeError, ConnectionResetError, InterruptedError):
            return
        except Exception as exc:
            channel.send(("error", str(exc)))


if __name__ == "__main__":
    serve(Connection(int(sys.argv[1])))
