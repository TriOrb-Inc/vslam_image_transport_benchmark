"""Per-process Fast DDS profiles and the denominators in the exported report."""
import os
import xml.etree.ElementTree as ET

import pytest

from benchmark.dds import history_rates, shm_environment, validate_dds
from benchmark.settings import DdsSettings
from benchmark.transport import receiver_configuration


@pytest.fixture(autouse=True)
def clean_environment(monkeypatch):
    for key in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE",
                "FASTDDS_BUILTIN_TRANSPORTS", "FASTDDS_STATISTICS", "RMW_IMPLEMENTATION",
                "ROS_LOCALHOST_ONLY", "ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_STATIC_PEERS"):
        monkeypatch.delenv(key, raising=False)


@pytest.mark.parametrize("option", ["ROS_LOCALHOST_ONLY", "ROS_AUTOMATIC_DISCOVERY_RANGE", None])
def test_per_run_profile_preserves_discovery_scope(monkeypatch, tmp_path, option):
    if option:
        monkeypatch.setenv(option, "1" if option == "ROS_LOCALHOST_ONLY" else "LOCALHOST")
    before = os.environ.copy()
    assert shm_environment(tmp_path, None) == {}
    for size in (512, 16384, 2048):
        changes = shm_environment(tmp_path, size)
        root = ET.parse(changes["FASTRTPS_DEFAULT_PROFILES_FILE"])
        assert root.findtext(".//{*}segment_size") == str(size * 1024)
        assert root.findtext(".//{*}useBuiltinTransports") == "false"
        assert [v.text for v in root.findall(".//{*}type")] == ["SHM", "UDPv4"]
        if option:
            assert changes["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "SYSTEM_DEFAULT"
            assert root.findtext(".//{*}interfaceWhiteList/{*}address") == "127.0.0.1"
            assert root.findtext(".//{*}initialPeersList//{*}address") == "127.0.0.1"
        else:
            assert "ROS_AUTOMATIC_DISCOVERY_RANGE" not in changes
            assert root.find(".//{*}interfaceWhiteList") is None
    assert before == os.environ


def test_default_noop_and_incompatible_settings(monkeypatch, tmp_path):
    monkeypatch.setenv("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
    validate_dds(DdsSettings().dict())
    assert shm_environment(tmp_path, None) == {}
    with pytest.raises(ValueError, match="Fast DDS"):
        validate_dds(DdsSettings(statistics=True).dict())
    monkeypatch.setenv("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    monkeypatch.setenv("FASTDDS_STATISTICS", "HISTORY_LATENCY_TOPIC")
    with pytest.raises(ValueError, match="SLAM"):
        validate_dds(DdsSettings(statistics=True).dict())
    monkeypatch.setenv("FASTRTPS_DEFAULT_PROFILES_FILE", "mine.xml")
    with pytest.raises(ValueError, match="プロファイル"):
        shm_environment(tmp_path, 16384)
    assert not list(tmp_path.iterdir())


def test_external_command_does_not_modify_default():
    mappings = [{"source": "/input", "target": "/image"}]
    default = receiver_configuration(mappings)["receiver_commands"][0]
    assert "--shm-kib" not in default
    custom = receiver_configuration(mappings, output_shm_kib=16384)["receiver_commands"][0]
    assert custom == default + " --shm-kib 16384"


def test_main_and_initial_rates_do_not_mix_partial_unknown_or_excess_counts():
    def streams(counts):
        return [dict(source=topic, received_frames=n) for topic, n in zip(("a", "b"), counts)]

    history = dict(state="closed", preparation_streams=streams([3, 1]), streams=streams([6, 4]))
    run = dict(state="finished", dds_history=history,
               streams=[dict(source="a", expected_frames=15), dict(source="b", expected_frames=5)],
               initial_pose_metrics=dict(state="ready", sent_groups=4, main_first_stamps_ns={"a": "1"}))
    history_rates(run)
    assert history["preparation_total"]["reception_pct"] == 50
    assert history["total"] == dict(received_frames=10, expected_frames=20, reception_pct=50)
    assert [s["reception_pct"] for s in history["streams"]] == [40, 80]
    for state in ("playing", "draining", "stopped", "error"):
        run["state"] = state
        history_rates(run)
        assert history["total"]["reception_pct"] is None
        assert history["streams"][0]["reception_pct"] is None
    run["state"] = "finished"
    history["streams"] = streams([13, None])
    history_rates(run)
    assert history["total"]["received_frames"] is None
    assert history["total"]["reception_pct"] is None
    history["streams"] = streams([12, 6])
    history_rates(run)
    assert history["total"]["reception_pct"] is None
    assert history["streams"][1]["reception_pct"] is None
