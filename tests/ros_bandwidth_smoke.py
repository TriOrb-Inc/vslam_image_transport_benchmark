#!/usr/bin/env python3
"""Real DDS checks for common jitter and the shared H.264 payload limit.

Run in the benchmark image on an isolated domain. Only synthetic cameras are
published, on the same per-run input topics used by the bag player.
"""
from __future__ import annotations

import random
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import rclpy
from ffmpeg_image_transport_msgs.msg import FFMPEGPacket
from sensor_msgs.msg import Image

from benchmark.transport import TransportSession


def wait_for(node, ready, timeout=5):
    deadline = time.monotonic() + timeout
    while not ready():
        if time.monotonic() > deadline:
            raise AssertionError("ROS test timed out")
        rclpy.spin_once(node, timeout_sec=0.02)


def run(root, name, mode, *, count=4, jitter_mode="common", kbps=256, external=False,
        cancel=False, max_buffer_bytes=None, max_records=None, gop=3, frames=4, stagger=False):
    node = rclpy.create_node("synthetic_" + name)
    cameras = [
        {"source": f"/camera_{i}", "target": f"/{name}/output_{i}"} for i in range(count)
    ]
    delay = {"delay_ms": 100, "jitter_ms": 90, "jitter_mode": jitter_mode, "seed": 10,
             "queue_size": 10, "max_buffer_mb": 16}
    h264 = {"gop_size": gop, "quality_mode": "crf", "crf": 23, "preset": "veryfast",
            "keyframe_mode": "staggered" if stagger else "aligned",
            "bandwidth_kbps": kbps, "max_buffer_mb": 16, "decoder": "external" if external else "local"}
    logs, errors = [], []
    session = TransportSession(root / name, cameras, mode, delay, h264, logs.append, errors.append)
    for worker in session._workers:
        if worker.role == "bandwidth" and max_buffer_bytes is not None:
            worker.config["max_buffer_bytes"] = max_buffer_bytes
        if worker.role == "sender" and max_records is not None:
            worker.config["max_frame_records"] = max_records
    pubs = [node.create_publisher(Image, entry["target"], 8) for entry in session.player_mappings]
    observations = []
    receivers = []
    try:
        if mode == "h264":
            for camera in cameras:
                topic = camera["target"] + "/ffmpeg"
                node.create_subscription(FFMPEGPacket, topic,
                    lambda packet: observations.append((time.monotonic(), len(packet.data))), 50)
                if external:
                    receivers.append(subprocess.Popen([sys.executable, "-m", "benchmark.receiver",
                        "--input", topic, "--output", camera["target"]], stdout=subprocess.DEVNULL))
        session.start()
        wait_for(node, lambda: all(pub.get_subscription_count() for pub in pubs))
        # Omit one frame on one camera. Common jitter must realign by timestamp.
        n = frames * count - int(mode == "delay" and count > 1)
        start = time.monotonic()
        for frame in range(frames):
            for i, pub in enumerate(pubs):
                if mode == "delay" and (i, frame) == (1, 1):
                    continue
                msg = Image()
                msg.header.stamp.sec = 1700000000 + frame // 20
                msg.header.stamp.nanosec = (frame % 20) * 50_000_000
                msg.header.frame_id = f"cam{i}"
                msg.encoding = "mono8"
                msg.width = msg.height = msg.step = 64
                msg.data = random.Random(frame).randbytes(64 * 64)
                pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.01)
            if stagger:
                # Keep image bursts from overrunning tiny synthetic publisher queues.
                while time.monotonic() < start + (frame + 1) * .05:
                    rclpy.spin_once(node, timeout_sec=0.005)
        if cancel:
            wait_for(node, lambda: session.snapshot()["bandwidth"].get("received_frames") == n)
            stop = threading.Event()
            stop.set()
            assert not session.drain(10, stop)
        else:
            if mode == "h264":
                wait_for(node, lambda: len(observations) == n)
            assert session.drain(10, threading.Event())
        assert not errors, errors
    except Exception:
        print("\n".join(logs[-20:]), session.snapshot(), flush=True)
        raise
    finally:
        session.close()
        for process in receivers:
            process.terminate()
            process.wait(timeout=5)
        node.destroy_node()
    status = session.snapshot()
    records = session.frame_records()
    if cancel:
        link = status["bandwidth"]
        assert sum(row["bandwidth_drop"] is not None for row in records) == link["dropped_frames"]
        assert link["cancelled_frames"] > 0 and link["queued_frames"] == link["buffer_bytes"] == 0, link
        assert link["dropped_frames"] + link["published_frames"] == n
        assert link["input_bytes"] == link["dropped_bytes"] + link["output_bytes"]
        assert link["buffer_limit_drops" if max_buffer_bytes else "backlog_limit_drops"] > 0, link
    elif mode == "delay":
        assert "bandwidth" not in status
        if max_records:
            assert all(s["sender"]["frame_records_truncated"] for s in status["streams"])
            assert len(records) == count * max_records
        else:
            assert len(records) == n
        reference = {row["stamp_ns"]: row["requested_ms"] for row in records if row["source"] == "/camera_0"}
        assert len(set(reference.values())) > 1
        for row in records:
            assert row["output_bytes"] == 4096 and row["keyframe"] is None
            assert 10 <= row["requested_ms"] <= 190
            assert row["duration_ms"] >= row["requested_ms"] - .001
            if row["source"] == "/camera_1":
                assert (row["requested_ms"] == reference[row["stamp_ns"]]) == (jitter_mode == "common")
    else:
        link = status["bandwidth"]
        assert link["state"] == "finished" and link["received_frames"] == link["published_frames"] == n
        assert link["keyframes"] + link["pframes"] == n
        assert link["dropped_frames"] == link["queued_frames"] == 0
        assert link["input_bytes"] == link["output_bytes"] == sum(row["output_bytes"] for row in records)
        assert all(isinstance(row["keyframe"], bool) and row["requested_ms"] is None for row in records)
        for i, stream in enumerate(status["streams"]):
            assert stream["bandwidth"]["published_frames"] == frames
            assert external or stream["receiver"]["published_frames"] == frames
            offset = i * gop // count if stagger else 0
            assert stream["keyframe_offset"] == offset
            rows = [r for r in records if r["source"] == stream["source"]]
            assert [x["pts"] for x in rows] == list(range(frames))
            assert [int(x["stamp_ns"]) for x in rows] == [
                1700000000000000000 + k * 50_000_000 for k in range(frames)]
            assert [x["pts"] for x in rows if x["keyframe"]] == [
                k for k in range(frames) if k == 0 or k % gop == offset]
        assert link["duration_max_ms"] > 0 and link["peak_buffer_bytes"] > 0
        assert 0 < link["payload_kbps"] <= kbps
        assert all(row["bandwidth_ms"] >= row["output_bytes"] * 8 / kbps - 1.1
                   and row["bandwidth_drop"] is None for row in records)
        assert max(row["bandwidth_ms"] for row in records) == link["duration_max_ms"]
        # No public packet may arrive sooner than its share of the aggregate
        # transmission time. One independent limit per camera would fail here.
        total = 0
        for received, size in observations:
            total += size
            assert received - start + .003 >= total * 8 / (kbps * 1000)
        assert total == link["output_bytes"]
    print("PASS", name, status.get("bandwidth", {}).get("output_bytes", ""), flush=True)


if __name__ == "__main__":
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            run(root, "common", "delay", count=2)
            run(root, "independent", "delay", count=2, jitter_mode="independent")
            run(root, "truncation", "delay", count=1, max_records=2)
            run(root, "shared", "h264")
            run(root, "staggered", "h264", gop=20, frames=42, kbps=6000, stagger=True)
            run(root, "external", "h264", count=1, external=True)
            run(root, "overload", "h264", count=2, kbps=3, cancel=True)
            run(root, "limited_memory", "h264", count=2, kbps=10, max_buffer_bytes=5500, cancel=True)
    finally:
        rclpy.shutdown()
