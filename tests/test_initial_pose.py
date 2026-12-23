"""Gate and API checks that require neither ROS nor a running SLAM."""
from contextlib import nullcontext
import threading
from types import SimpleNamespace

import pytest

from benchmark import initial_pose, pose_topics, ros_runtime
from benchmark.pose_log import POSE_TYPES
from benchmark.settings import TimingSettings
from benchmark.timing import TimingMonitor, TimingTrace
from test_experiment_api import SOURCE, TARGET, experiment_service, payload
from test_ros_runtime import MAPPINGS, runtime, saved_run, wait_until


@pytest.mark.parametrize("settings", [
    {"initial_pose": {"mode": "pause"}},
    {"initial_pose": {"mode": "once", "timeout_sec": False}},
    {"initial_pose": {"mode": "advance", "timeout_sec": 0}},
    {"initial_pose": {"mode": "repeat", "timeout_sec": "NaN"}},
    {"initial_pose": {"mode": "once"}, "timing": {"topic": TARGET}},
    {"timing": {"save_poses": True, "reference_source": "/absent"}},
    {"timing": {"save_poses": True, "topic": "/clock"}},
])
def test_reject_invalid_wait_or_save_settings(experiment_service, settings):
    client, runtime, _ = experiment_service
    assert client.post("/api/play", json=payload(**settings)).status_code in (400, 422)
    assert not runtime.calls


@pytest.mark.parametrize("mode,save", [("off", True), ("repeat", False), ("advance", True)])
def test_timing_is_independent_of_pose_input(experiment_service, mode, save):
    client, runtime, _ = experiment_service
    request = payload(initial_pose={"mode": mode}, timing={"message_type": "auto", "save_poses": save})
    assert client.post("/api/play", json=request).status_code == 200
    options = runtime.calls[0][-1]
    assert options["initial_pose"] == {"mode": mode, "timeout_sec": 90}
    assert options["timing"]["reference_source"] == SOURCE
    assert options["timing"]["enabled"] is False


def test_graph_requires_one_supported_published_type(monkeypatch):
    topics = {"/p": [POSE_TYPES["odometry"]], "/unused": [], "/tf": ["tf2_msgs/msg/TFMessage"]}
    node = SimpleNamespace(
        get_topic_names_and_types=lambda: [(name, types or [POSE_TYPES["pose"]]) for name, types in topics.items()],
        get_publishers_info_by_topic=lambda name: [SimpleNamespace(topic_type=t) for t in topics[name]])
    monkeypatch.setattr(pose_topics, "_graph", lambda: nullcontext(node))
    monkeypatch.setattr(pose_topics.time, "sleep", lambda _: None)
    assert pose_topics.pose_topics() == [{"name": "/p", "type": POSE_TYPES["odometry"], "message_type": "odometry"}]
    assert pose_topics.resolve_pose_type("/p") == "odometry"
    # Multiple publishers on the same type can mix poses despite a unique type.
    topics["/p"].append(POSE_TYPES["odometry"])
    assert pose_topics.pose_topics() == [{"name": "/p", "type": POSE_TYPES["odometry"],
                                        "message_type": "odometry", "publisher_count": 2}]
    assert pose_topics.resolve_pose_type("/p") == "odometry"
    topics["/p"].append(POSE_TYPES["pose"])
    assert "publisher_count" not in next(item for item in pose_topics.pose_topics() if item["message_type"] == "pose")
    for name in topics:
        with pytest.raises(ValueError, match="自動判別"):
            pose_topics.resolve_pose_type(name, timeout=0)


class Player:
    def __init__(self):
        self.cursor = 0
        self.sent = []
        self.main = False

    def remaining_counts(self):
        return {"cam": 43 - self.cursor}

    def next_stamps(self):
        return {"cam": self.cursor * 50_000_000}

    def group(self, reference, advance=False):
        if advance and self.cursor > 40:
            return []
        self.cursor = 41 if advance else 1
        return [SimpleNamespace(source=reference, stamp_ns=(self.cursor - 1) * 50_000_000)]

    def publish_group(self, group, offset_ns, register):
        for frame in group:
            stamp = frame.stamp_ns + offset_ns
            self.sent.append(stamp)
            register(frame, stamp)

    def wait_acked(self):
        pass

    def play_remaining(self, rate, offset_ns, register):
        self.main = True
        for i in range(self.cursor, 43):
            frame = SimpleNamespace(source="cam", stamp_ns=i * 50_000_000)
            register(frame, frame.stamp_ns + offset_ns)


@pytest.fixture
def clock(monkeypatch):
    now = [0]
    monkeypatch.setattr(initial_pose, "time", SimpleNamespace(monotonic_ns=lambda: now[0]))
    return now


def gate_with_clock(mode, clock):
    gate = initial_pose.InitialPose({"mode": mode, "timeout_sec": 5}, "cam", threading.Event())

    def tick(seconds):
        clock[0] += round(seconds * 1e9)
    gate._accepted.wait = tick
    return gate


@pytest.mark.parametrize("mode,times", [("once", [0]), ("repeat", [i * 10**9 for i in range(5)]),
                                         ("advance", [0, 2 * 10**9])])
def test_one_deadline_including_short_bag(mode, times, clock):
    player = Player()
    gate = gate_with_clock(mode, clock)
    log = SimpleNamespace(image=lambda *a, **k: gate.accept(99, 99, clock[0]))
    with pytest.raises(TimeoutError):
        gate.play(player, log, 1, pytest.fail)
    assert player.sent == times and not player.main
    assert gate.snapshot()["wait_ms"] == 5000 and gate.snapshot()["state"] == "timeout"


@pytest.mark.parametrize("mode,next_index", [("once", 1), ("repeat", 1), ("advance", 41)])
def test_only_unsent_main_frames_keep_original_stamps(mode, next_index, clock):
    player = Player()
    gate = gate_with_clock(mode, clock)
    seen = []

    def register(topic, stamp, source, phase, **kwargs):
        if phase == "preparation":
            if mode == "once" or len(player.sent) == 2:
                gate.accept(stamp, source, clock[0])
        else:
            assert gate.main_stamp(stamp) == source
            seen.append(source)

    counts = []
    gate.play(player, SimpleNamespace(image=register), 1, counts.append)
    assert counts == [{"cam": 43 - next_index}]
    assert seen == [i * 50_000_000 for i in range(next_index, 43)]
    assert all(gate.main_stamp(t) is None for t in player.sent)
    assert gate.snapshot()["skipped_frames"] == (39 if mode == "advance" else 0)


def test_timeout_and_manual_stop_save_distinct_reports(runtime, tmp_path, monkeypatch):
    from benchmark import image_player

    monkeypatch.setattr(image_player, "ImagePlayer", lambda *a, **kw: nullcontext(Player()))
    monkeypatch.setattr(ros_runtime, "TimingMonitor", lambda *a, **kw: SimpleNamespace(
        wait_for_publisher=lambda: True, close=lambda: None))
    monkeypatch.setattr(ros_runtime, "resolve_pose_type", lambda topic: "transform")
    for timeout, outcome in ((0.02, "error"), (10, "stopped")):
        runtime.start(tmp_path / "bag.db3", "bag.db3", MAPPINGS, experiment={
            "initial_pose": {"mode": "once", "timeout_sec": timeout},
            "timing": {"message_type": "auto", "save_poses": True},
        })
        if outcome == "stopped":
            wait_until(lambda: runtime.status()["initial_pose_metrics"]["state"] == "waiting")
            runtime.stop()
        wait_until(lambda: runtime.status()["state"] == outcome)
        run = saved_run(tmp_path, runtime.status())
        assert run["initial_pose_metrics"]["state"] == ("timeout" if outcome == "error" else "stopped")
        assert run["timing"]["message_type"] == "transform"
        assert run["timing_metrics"] is None
        assert run["pose_log"]["trajectory_file"] is None
        assert (tmp_path / "runs" / run["run_id"] / "metadata.json").is_file()


def test_stale_invalid_and_late_preparation_are_isolated(clock, tmp_path):
    from test_pose_log import message, logger, REF

    gate = gate_with_clock("repeat", clock)
    gate.reference = REF
    player = Player()
    monitor = TimingMonitor.__new__(TimingMonitor)
    monitor.initial = gate
    monitor._type = "pose"
    monitor.pose_log = logger(tmp_path, mode="repeat")
    monitor.trace = TimingTrace(TimingSettings().dict())
    monitor._pose(message(0))  # Already being published before this run's first image.

    def register(topic, stamp, source, phase, **kwargs):
        monitor.pose_log.image(REF, stamp, source, phase, **kwargs)
        if phase == "preparation":
            monitor._pose(message(stamp, w=0))
            monitor._pose(message(stamp))

    import benchmark.timing
    from unittest.mock import patch
    with patch.object(benchmark.timing, "time", SimpleNamespace(monotonic_ns=lambda: clock[0])):
        gate.play(player, SimpleNamespace(image=register), 1, lambda _: None)
        assert gate.snapshot()["sent_groups"] == 2
        monitor._pose(message(0))  # Late response to preparation.
        monitor.trace.image(50_000_000, clock[0])
        monitor._pose(message(1_050_000_000))
    metrics = monitor.trace.snapshot()
    assert metrics["received_poses"] == metrics["matched_poses"] == 1
    monitor.pose_log.close("finished", gate.snapshot())
    assert monitor.pose_log.snapshot()["saved"] == 1
