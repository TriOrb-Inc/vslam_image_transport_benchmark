"""Exercise the DDS statistics stream without DDS, ROS or camera data."""
from types import SimpleNamespace

from benchmark.dds_history import DdsHistory


TOPICS = [dict(source="/left", target="/test/left"), dict(source="/right", target="/test/right")]
READER = "1" * 32
OTHER = "2" * 32
LOCAL = "3" * 32
WRITER = "a" * 32
PREP = "b" * 32


def make_monitor(tmp_path, logs, prep=(), main=(), code=0):
    script = tmp_path / "mock"
    script.write_text(f"""#!/usr/bin/env python3
import sys
print('DDS ready', flush=True)
for line in {prep!r}:
    print(line, flush=True)
assert sys.stdin.read(1) == 'M'
print('DDS measuring', flush=True)
for line in {main!r}:
    print(line, flush=True)
sys.stdin.read(1)
sys.exit({code})
""")
    script.chmod(0o755)
    return DdsHistory(TOPICS, tmp_path, logs.append, env={"BENCHMARK_DDS_HISTORY_EXECUTABLE": str(script)})


def test_separate_phases_and_local_readers(tmp_path):
    logs = []
    monitor = make_monitor(tmp_path, logs, [
        f"DDS notice {READER} {PREP}",  # Notification before endpoint discovery.
        f"DDS reader {READER} /test/left",
        f"DDS reader {LOCAL} /test/left",
        f"DDS reader {OTHER} /unrelated",
    ], [
        f"DDS notice {READER} {WRITER}",
        f"DDS notice {LOCAL} {WRITER}",
        f"DDS notice {OTHER} {WRITER}",
        f"DDS notice {READER} {WRITER}",
    ])
    monitor.start()
    monitor.exclude_local(SimpleNamespace(
        get_name=lambda: "preview", get_namespace=lambda: "/",
        get_subscriptions_info_by_topic=lambda topic: [
            SimpleNamespace(node_name="preview", node_namespace="/", endpoint_gid=bytes.fromhex(LOCAL)),
            SimpleNamespace(node_name="slam", node_namespace="/", endpoint_gid=bytes.fromhex(READER)),
        ]))
    assert monitor.snapshot()["state"] == "preparing"
    monitor.start_main()
    assert monitor.snapshot()["state"] == "measuring"
    monitor.close()
    monitor.close()
    result = monitor.snapshot()
    assert not logs
    assert result["state"] == "closed"
    assert result["preparation_streams"][0]["received_frames"] == 1
    assert result["streams"][0]["received_frames"] == 2
    assert result["streams"][0]["readers"] == [
        dict(gid=READER, writer_gid=WRITER, received_frames=2)]
    assert result["streams"][1]["received_frames"] is None


def test_leave_multiple_readers_or_writers_unaggregated(tmp_path):
    monitor = make_monitor(tmp_path, [], main=[
        f"DDS reader {READER} /test/left",
        f"DDS reader {OTHER} /test/left",
        f"DDS reader {LOCAL} /test/right",
        f"DDS notice {READER} {WRITER}",
        f"DDS notice {OTHER} {WRITER}",
        f"DDS notice {LOCAL} {WRITER}",
        f"DDS notice {LOCAL} {PREP}",
    ])
    monitor.start()
    monitor.start_main()
    monitor.close()
    for item in monitor.snapshot()["streams"]:
        assert item["received_frames"] is None
        assert [r["received_frames"] for r in item["readers"]] == [1, 1]


def test_collector_error_does_not_report_partial_counts(tmp_path):
    logs = []
    monitor = make_monitor(tmp_path, logs, main=[
        f"DDS reader {READER} /test/left", f"DDS notice {READER} {WRITER}"], code=5)
    monitor.start()
    monitor.start_main()
    monitor.close()
    result = monitor.snapshot()
    assert result["state"] == "error"
    assert result["error"] in logs
    assert result["streams"][0]["received_frames"] is None


def test_unavailable_collector(tmp_path):
    logs = []
    monitor = DdsHistory(TOPICS, tmp_path, logs.append, env={
        "BENCHMARK_DDS_HISTORY_EXECUTABLE": str(tmp_path / "missing")})
    monitor.start()
    monitor.start_main()
    monitor.close()
    assert monitor.snapshot()["state"] == "error"
    assert len(logs) == 1


def test_absent_statistics_are_logged_and_unmeasured(tmp_path):
    logs = []
    monitor = make_monitor(tmp_path, logs, prep=["DDS waiting"])
    monitor.start()
    monitor.start_main()
    monitor.close()
    result = monitor.snapshot()
    assert result["state"] == "closed"
    assert all(s["received_frames"] is None for s in result["streams"])
    assert any("探索" in msg for msg in logs)
    assert any("対象画像" in msg for msg in logs)
