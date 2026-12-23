#!/usr/bin/env python3
"""Exercise pre-encode selection with real DDS, x264 and a shared bottleneck.

Run inside the benchmark image with an isolated ROS_DOMAIN_ID. No SLAM or
rosbag is needed. Only the first image is large, keeping the link occupied
while the following raw frames are offered to the selector.
"""
from __future__ import annotations

import random
import tempfile
import threading
from pathlib import Path

import rclpy
from rclpy.duration import Duration
from sensor_msgs.msg import Image

from benchmark.transport import TransportSession
from ros_bandwidth_smoke import wait_for


CAMERAS = 4
GOP = 4
BASE_NS = 1_700_000_000_000_000_000


def run(root, name, policy, *, sync=True, cancel=False):
    node = rclpy.create_node("synthetic_" + name)
    cameras = [{"source": f"/cam_{i}", "target": f"/{name}/out_{i}"} for i in range(CAMERAS)]
    options = dict(gop_size=GOP, keyframe_mode="staggered", quality_mode="crf", crf=23,
                   preset="veryfast", decoder="local", bandwidth_kbps=16 if cancel else 128,
                   max_buffer_mb=16, queue_policy=policy, max_wait_ms=100, sync_cameras=sync)
    logs, errors = [], []
    session = TransportSession(root / name, cameras, "h264", {}, options, logs.append, errors.append)
    pubs = [node.create_publisher(Image, mapping["target"], 16) for mapping in session.player_mappings]
    decoded = [[] for _ in cameras]
    sent = [0] * CAMERAS

    def observe(index):
        def on_image(image):
            stamp = image.header.stamp
            decoded[index].append(stamp.sec * 10**9 + stamp.nanosec)
        return on_image

    def stamp_ns(frame, index):
        # Independent mode must work even if no two cameras share a stamp.
        return BASE_NS + frame * 50_000_000 + (0 if sync else index)

    def publish(frame, count=CAMERAS):
        for i in range(count):
            msg = Image()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns(frame, i), 10**9)
            msg.header.frame_id = f"cam{i}"
            msg.encoding = "mono8"
            msg.width = msg.height = msg.step = 64
            msg.data = random.Random(i).randbytes(4096) if frame == 0 else bytes([frame]) * 4096
            pubs[i].publish(msg)
            sent[i] += 1

    def wait_decoded(frame):
        wait_for(node, lambda: all(stamp_ns(frame, i) in frames for i, frames in enumerate(decoded)))

    subs = [node.create_subscription(Image, cam["target"], observe(i), 16)
            for i, cam in enumerate(cameras)]
    try:
        session.start()
        wait_for(node, lambda: all(p.get_subscription_count() for p in pubs)
                 and all(s.get_publisher_count() for s in subs))
        publish(0)
        if sync:
            # Wait for the first group to enter the link before queuing a burst.
            wait_for(node, lambda: session.snapshot()["bandwidth"].get("received_frames") == CAMERAS)
            for frame in range(1, 5):
                publish(frame)
            if cancel:
                wait_for(node, lambda: session.snapshot()["selection"].get("received_frames") == sum(sent))
                stop = threading.Event()
                stop.set()
                assert not session.drain(10, stop)
            else:
                wait_decoded(4 if policy == "latest" else 0)
        elif not cancel:
            wait_decoded(0)
        if not cancel:
            # Pace subsequent groups by actual decoder output. Cross one GOP
            # boundary after the skips to check staggered IDR placement.
            for frame in range(5, 5 + GOP):
                publish(frame)
                wait_decoded(frame)
            if sync:
                publish(5 + GOP, CAMERAS - 1)  # Incomplete at end of stream.
            assert all(p.wait_for_all_acked(Duration(seconds=2)) for p in pubs)
            assert session.drain(10, threading.Event())
        assert not errors, errors
    except Exception:
        print("\n".join(logs[-25:]), session.snapshot(), flush=True)
        raise
    finally:
        session.close()
        node.destroy_node()

    status = session.snapshot()
    selection = status["selection"]
    assert selection["sync_cameras"] == sync
    assert selection["received_frames"] == sum(sent), selection
    assert selection["published_frames"] + selection["dropped_frames"] == sum(sent), selection
    assert selection["queued_frames"] == selection["buffer_bytes"] == 0, selection
    if cancel:
        assert selection["cancelled_frames"] > 0, selection
        print("PASS", name, flush=True)
        return
    expected = [0] + ([4] if sync and policy == "latest" else []) + list(range(5, 5 + GOP))
    if sync:
        assert selection["published_groups"] == len(expected), selection
        assert selection["dropped_groups"] == 5 + GOP - len(expected), selection
        assert selection["incomplete_frames"] == CAMERAS - 1, selection
        reason = "expired_frames" if policy == "deadline" else "replaced_frames"
        assert selection[reason] == CAMERAS * selection["dropped_groups"], selection
    else:
        assert selection["dropped_frames"] == 0, selection
    assert selection["published_frames"] == CAMERAS * len(expected), selection
    assert status["bandwidth"]["dropped_frames"] == 0
    records = session.frame_records()
    for i, stream in enumerate(status["streams"]):
        rows = [r for r in records if r["source"] == stream["source"]]
        assert decoded[i] == [stamp_ns(f, i) for f in expected], decoded
        assert [int(r["stamp_ns"]) for r in rows] == decoded[i]
        assert [r["pts"] for r in rows] == list(range(len(expected)))
        assert [r["pts"] for r in rows if r["keyframe"]] == [
            pts for pts in range(len(expected)) if pts == 0 or pts % GOP == i * GOP // CAMERAS]
        assert stream["selection"]["received_frames"] == sent[i]
        assert stream["selection"]["published_frames"] == len(expected)
        for stage in ("sender", "bandwidth", "receiver"):
            assert stream[stage]["received_frames"] == stream[stage]["published_frames"] == len(expected)
            assert stream[stage]["dropped_frames"] == 0
        assert stream["receiver"].get("decoder_resets", 0) == 0
    print("PASS", name, selection["dropped_frames"], "raw frames dropped", flush=True)


if __name__ == "__main__":
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            run(root, "deadline", "deadline")
            run(root, "latest", "latest")
            run(root, "independent", "latest", sync=False)
            run(root, "cancel", "latest", cancel=True)
    finally:
        rclpy.shutdown()
