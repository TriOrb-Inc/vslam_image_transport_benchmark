"""Preparation set selection and scheduled playback without a ROS installation."""

import sqlite3
import struct
import threading
from types import SimpleNamespace

import pytest
import yaml

from benchmark import image_player
from benchmark.image_player import ImagePlayer


NS = 1_000_000_000
LEFT, RIGHT = "/camera1/image", "/camera2/image"
MAPPINGS = [{"source": src, "target": "/out" + src, "type": "sensor_msgs/msg/Image"}
            for src in (LEFT, RIGHT)]


def payload(source, stamp):
    # Deliberately use both CDR byte orders and payload bytes outside Header.
    if source == 1:
        return b"\0\1\0\0" + struct.pack("<iI", *divmod(stamp, NS)) + b"left"
    return bytes(4) + struct.pack(">iI", *divmod(stamp, NS)) + b"right"


def recording(make_bag, path, rows):
    make_bag(path)
    with sqlite3.connect(path) as db:
        db.execute("DELETE FROM messages")
        db.executemany("INSERT INTO messages(topic_id,timestamp,data) VALUES (?,?,?)", [
            (source, recorded, payload(source, stamp)) for source, stamp, recorded in rows
        ])
    return path


class Timer(threading.Event):
    """Deterministic clock for both ROS discovery and playback sleeps."""
    now = 0

    def wait(self, timeout):
        self.now += round(timeout * NS)
        return self.is_set()


@pytest.fixture
def ros(monkeypatch):
    timer = Timer()
    images, clocks = [], []

    def connect(player):
        for source in player._frames:
            player._publishers[source] = SimpleNamespace(
                publish=lambda data, src=source: images.append((src, data)))
        if player._publish_clock:
            player._clock_message = SimpleNamespace(clock=SimpleNamespace())
            player._clock = SimpleNamespace(
                publish=lambda msg: clocks.append(msg.clock.sec * NS + msg.clock.nanosec))

    monkeypatch.setattr(ImagePlayer, "_open_ros", connect)
    monkeypatch.setattr(image_player, "time", SimpleNamespace(monotonic_ns=lambda: timer.now))
    return timer, images, clocks


def test_advance_uses_acquisition_time_across_split_files_and_keeps_remainder(tmp_path, make_bag, ros):
    timer, images, _ = ros
    recording(make_bag, tmp_path / "a.db3", [
        (1, NS, 11), (2, NS - 60, 12), (2, NS + 2, 13), (1, 2 * NS, 14),
    ])
    recording(make_bag, tmp_path / "b.db3", [
        (2, 3 * NS - 3, 18), (1, 3 * NS + 9, 17), (1, 4 * NS, 20), (2, 4 * NS - 3, 19),
    ])
    (tmp_path / "metadata.yaml").write_text(yaml.safe_dump({"rosbag2_bagfile_information": {
        "storage_identifier": "sqlite3", "relative_file_paths": ["a.db3", "b.db3"],
    }}))
    with ImagePlayer(tmp_path, MAPPINGS, False, timer) as player:
        assert player.remaining_counts() == {LEFT: 4, RIGHT: 4}
        assert [f.stamp_ns for f in player.group(LEFT)] == [NS, NS + 2]
        assert player.remaining_counts() == {LEFT: 3, RIGHT: 2}
        assert [f.stamp_ns for f in player.group(LEFT, advance=True)] == [3 * NS + 9, 3 * NS - 3]
        assert not player.group(LEFT, advance=True)
        assert player.next_stamps() == {LEFT: 4 * NS, RIGHT: 4 * NS - 3}
        player.play_remaining(1, 0, lambda *args: None)
        assert images == [(RIGHT, payload(2, 4 * NS - 3)), (LEFT, payload(1, 4 * NS))]


def test_repeat_offsets_headers_and_clock_and_preserves_bag_pacing(tmp_path, make_bag, ros):
    timer, images, clocks = ros
    bag = recording(make_bag, tmp_path / "example.db3", [
        (1, NS, 2 * NS), (2, NS + 3, 2 * NS), (1, NS + 17, 3 * NS), (2, NS + 20, 4 * NS),
    ])
    before = bag.read_bytes()
    sent = []

    def register(frame, stamp):
        assert len(sent) == len(images)
        sent.append((frame.stamp_ns, stamp))

    with ImagePlayer(bag, MAPPINGS, True, timer, strict_stamps=True) as player:
        first = player.group(LEFT)
        player.publish_group(first, 0, register)
        player.publish_group(first, NS, register)
        assert player.remaining_counts() == {LEFT: 1, RIGHT: 1}
        assert clocks == [2 * NS, 3 * NS]
        start = timer.now
        player.play_remaining(2.0, NS, register)
        assert timer.now - start == NS // 2
        assert player.remaining_counts() == {LEFT: 0, RIGHT: 0}
    assert bag.read_bytes() == before
    # At double speed, 25 ms of wall time advances /clock by 50 ms.
    assert clocks[2:] == list(range(4 * NS, 5 * NS + 1, NS // 20))
    assert sent == [(NS, NS), (NS + 3, NS + 3), (NS, 2 * NS), (NS + 3, 2 * NS + 3),
                    (NS + 17, 2 * NS + 17), (NS + 20, 2 * NS + 20)]
    assert images == [(src, payload(1 if src == LEFT else 2, stamp))
                      for src, (_, stamp) in zip([LEFT, RIGHT] * 3, sent)]


@pytest.mark.parametrize("stamp", [NS, NS + 1, NS - 1])
def test_repeat_rejects_ambiguous_or_backward_main_stamps(tmp_path, make_bag, ros, stamp):
    timer, images, _ = ros
    bag = recording(make_bag, tmp_path / "example.db3", [(1, NS, 11), (1, NS + 1, 12), (1, stamp, 13)])
    with ImagePlayer(bag, MAPPINGS[:1], False, timer, strict_stamps=True) as player:
        player.publish_group(player.group(LEFT), NS, lambda *args: None)
        with pytest.raises(ValueError, match="重複または逆行"):
            player.play_remaining(1, NS, lambda *args: None)
        assert len(images) == 1


def test_missing_camera_and_invalid_cdr_fail_before_any_publication(tmp_path, make_bag, ros):
    timer, images, _ = ros
    bag = recording(make_bag, tmp_path / "example.db3", [(1, 0, 11)])
    with pytest.raises(ValueError, match=RIGHT), ImagePlayer(bag, MAPPINGS, False, timer):
        pytest.fail("missing camera")
    with sqlite3.connect(bag) as db:
        db.execute("UPDATE messages SET data=?", (b"invalid",))
    with pytest.raises(ValueError, match="CDR"), ImagePlayer(bag, MAPPINGS, False, timer):
        pytest.fail("malformed header")
    assert not images


def test_cancel_prevents_any_further_publication(tmp_path, make_bag, ros):
    timer, images, _ = ros
    bag = recording(make_bag, tmp_path / "example.db3", [(1, i, i * NS) for i in range(4)])
    with ImagePlayer(bag, MAPPINGS[:1], False, timer) as player:
        player.play_remaining(1, 0, lambda *args: timer.set())
        assert images == [(LEFT, payload(1, 0))]
        assert player.remaining_counts() == {LEFT: 3}
