#!/usr/bin/env python3
"""Real DDS checks for delay, H.264 frame structure and receiver replay reset.

Run in the benchmark image with an isolated ROS_DOMAIN_ID. Synthetic data is
played by the standard ros2 bag player, never injected into a SLAM internal API.
"""
from __future__ import annotations

import json
import copy
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "backend"))
from benchmark.transport import TransportSession
from ros_smoke import create_bag, SOURCE, IMAGE_TYPE, FRAME_COUNT, FIRST_STAMP_NS, FRAME_INTERVAL_NS

TARGET = "/benchmark_transport_smoke/output"
DELAY = {"delay_ms": 200, "jitter_ms": 0, "seed": 7, "per_topic_delay_ms": {}, "queue_size": 100, "max_buffer_mb": 16}
H264 = {"quality_mode": "crf", "crf": 23, "qp": 23, "bitrate_kbps": 500,
        "gop_size": 5, "preset": "veryfast", "decoder": "local", "frame_rates": {SOURCE: 20.0}}


class Observer:
    def __init__(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Image
        from ffmpeg_image_transport_msgs.msg import FFMPEGPacket
        self.context = Context()
        rclpy.init(context=self.context, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("transport_smoke_observer", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        self.images = []
        self.packets = []
        self.subs = [
            self.node.create_subscription(Image, TARGET, lambda msg: self.images.append((time.monotonic(), msg)), qos),
            self.node.create_subscription(FFMPEGPacket, TARGET + "/ffmpeg", self.packets.append, qos),
        ]
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def spin(self):
        while not self.stop.is_set():
            self.executor.spin_once(timeout_sec=0.02)

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2)
        self.executor.shutdown(timeout_sec=2)
        self.node.destroy_node()
        self.context.shutdown()


def check_headers(images, exact_pixels):
    stamps = []
    for _, image in images:
        stamp = image.header.stamp.sec * 10**9 + image.header.stamp.nanosec
        index, remainder = divmod(stamp - FIRST_STAMP_NS, FRAME_INTERVAL_NS)
        assert remainder == 0 and 0 <= index < FRAME_COUNT
        assert image.header.frame_id == "smoke_camera"
        assert (image.width, image.height, image.encoding, image.step) == (32, 24, "mono8", 32)
        if exact_pixels:
            assert bytes(image.data) == bytes([index]) * 32 * 24
        stamps.append(stamp)
    assert stamps == sorted(set(stamps)), "Output timestamps inverted or duplicated"
    assert len(stamps) == FRAME_COUNT, f"Expected {FRAME_COUNT} images, observed {len(stamps)}"


def run_case(root, bag, mode, delay, h264):
    observer = Observer()
    errors, logs = [], []
    session = TransportSession(root, [{"source": SOURCE, "target": TARGET, "type": IMAGE_TYPE}],
                               mode, delay, h264, logs.append, errors.append)
    try:
        session.start()
        command = ["ros2", "bag", "play", str(bag), "--storage", "sqlite3", "--rate", "1",
                   "--delay", "2", "--disable-keyboard-controls", "--topics", SOURCE,
                   "--remap", SOURCE + ":=" + session.player_mappings[0]["target"]]
        process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        output, _ = process.communicate(timeout=20)
        assert process.returncode == 0, output
        assert session.drain(15, threading.Event())
        time.sleep(.15)
        status = session.snapshot()
        assert not errors, errors
        check_headers(observer.images, mode == "delay")
        sender = status["streams"][0]["sender"]
        assert sender["received_frames"] == FRAME_COUNT and sender["published_frames"] == FRAME_COUNT, sender
        assert sender["dropped_frames"] == 0
        if mode == "delay":
            assert sender["duration_mean_ms"] >= delay["delay_ms"] - delay["jitter_ms"]
            assert sender["duration_max_ms"] < delay["delay_ms"] + delay["jitter_ms"] + 100
            assert sender["buffer_bytes"] == 0 and sender["queued_frames"] == 0
            frames = session.frame_records()
            assert len(frames) == FRAME_COUNT
            assert all(0 < int(f["publish_start_ns"]) <= int(f["publish_end_ns"]) for f in frames)
        else:
            assert len(observer.packets) == FRAME_COUNT
            expected = list(range(0, FRAME_COUNT, h264["gop_size"]))
            actual = [index for index, packet in enumerate(observer.packets) if packet.flags & 1]
            assert actual == expected, (actual, expected)
            assert sender["keyframes"] == len(expected)
            assert sender["pframes"] == FRAME_COUNT - len(expected)
            if h264["decoder"] == "local":
                assert status["streams"][0]["receiver"]["published_frames"] == FRAME_COUNT
        print(json.dumps({"PASS": mode, "quality_mode": h264["quality_mode"], "gop_size": h264["gop_size"],
                          "delay_ms": delay["delay_ms"], "sender": sender}, ensure_ascii=False), flush=True)
        return status, list(observer.packets)
    except Exception:
        print("\n".join(logs[-50:]), flush=True)
        print(json.dumps(session.snapshot(), ensure_ascii=False), flush=True)
        raise
    finally:
        session.close()
        observer.close()


def check_corrupt_replay(root, first_packet):
    """A damaged PTS must never lend its old ROS header to a later replay."""
    from ffmpeg_image_transport_msgs.msg import FFMPEGPacket
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    observer = Observer()
    source = TARGET + "/corruption/ffmpeg"
    stats_path = root / "corruption-stats.json"
    log_path = root / "corruption.log"
    with log_path.open("w") as log:
        receiver = subprocess.Popen([sys.executable, "-m", "benchmark.receiver", "--input", source,
                                     "--output", TARGET, "--stats-output", str(stats_path)], stdout=log, stderr=subprocess.STDOUT)
        publisher = observer.node.create_publisher(FFMPEGPacket, source,
                    QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        try:
            deadline = time.monotonic() + 5
            while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
                time.sleep(.05)
            assert publisher.get_subscription_count() > 0
            damaged = copy.deepcopy(first_packet)
            damaged.data = bytes([0, 0, 0, 1, 0x65, 0x80])
            damaged.header.stamp.sec += 100
            publisher.publish(damaged)
            time.sleep(.3)
            fresh = copy.deepcopy(first_packet)
            fresh.header.stamp.sec += 200
            publisher.publish(fresh)
            deadline = time.monotonic() + 3
            while not observer.images and time.monotonic() < deadline:
                time.sleep(.05)
            assert observer.images, "No decoded image after corrupt-IDR reset"
            assert observer.images[-1][1].header.stamp == fresh.header.stamp, "Old replay header leaked across decoder reset"
            time.sleep(.3)
            stats = json.loads(stats_path.read_text())
            assert stats.get("decode_errors", 0) >= 1, stats
            print("PASS: corrupt IDR / reused PTS does not leak an old frame stamp", flush=True)
        except Exception:
            log.flush()
            print(log_path.read_text(), flush=True)
            raise
        finally:
            receiver.terminate()
            receiver.wait(timeout=5)
            observer.close()


def main():
    print(f"Transport integration: ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID')}", flush=True)
    with tempfile.TemporaryDirectory(prefix="transport-smoke-") as temp:
        root = Path(temp)
        bag = create_bag(root / "bag")
        run_case(root / "immediate", bag, "delay", {**DELAY, "delay_ms": 0, "dispatch_mode": "immediate"}, H264)
        run_case(root / "delay", bag, "delay", DELAY, H264)
        run_case(root / "delay_tail", bag, "delay", {**DELAY, "delay_ms": 1000}, H264)
        run_case(root / "delay_jitter", bag, "delay", {**DELAY, "jitter_ms": 80}, H264)
        for quality_mode, gop in [("crf", 5), ("qp", 1), ("bitrate", 5)]:
            _, packets = run_case(root / f"h264_{quality_mode}", bag, "h264", DELAY,
                     {**H264, "quality_mode": quality_mode, "gop_size": gop, "crf": 23.5})
        stats_path = root / "external-stats.json"
        with (root / "external.log").open("w") as log:
            receiver = subprocess.Popen([sys.executable, "-m", "benchmark.receiver", "--input", TARGET + "/ffmpeg",
                                         "--output", TARGET, "--stats-output", str(stats_path)], stdout=log, stderr=subprocess.STDOUT)
            try:
                for index in range(2):
                    run_case(root / f"external_{index}", bag, "h264", DELAY, {**H264, "decoder": "external"})
                stats = json.loads(stats_path.read_text())
                assert stats["published_frames"] == 2 * FRAME_COUNT, stats
                assert stats["decoder_resets"] == 1, stats
                print("PASS: persistent external decoder recovers after replay PTS reset", flush=True)
            except Exception:
                log.flush()
                print((root / "external.log").read_text(), flush=True)
                if stats_path.exists(): print(stats_path.read_text(), flush=True)
                raise
            finally:
                receiver.terminate()
                receiver.wait(timeout=5)
        check_corrupt_replay(root, packets[0])
    print("ROS transport integration passed.", flush=True)


if __name__ == "__main__":
    main()
