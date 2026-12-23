"""Per-process Fast DDS configuration. Never change the API server's environment."""
from __future__ import annotations

import os
from pathlib import Path
from xml.etree import ElementTree as ET


def _fast_dds_only() -> None:
    if os.environ.get("RMW_IMPLEMENTATION") not in (
        None, "", "rmw_fastrtps_cpp", "rmw_fastrtps_dynamic_cpp"
    ):
        raise ValueError("SHM容量とDDS統計の指定にはFast DDSが必要です。RMW_IMPLEMENTATIONを確認してください。")


def validate_dds(settings: dict, external: bool = False) -> None:
    if settings["statistics"]:
        _fast_dds_only()
        if os.environ.get("FASTDDS_STATISTICS"):
            raise ValueError("統計の発行はSLAM側だけで有効にしてください。benchmark側のFASTDDS_STATISTICSを解除してください。")
    if settings["player_shm_kib"] or (settings["output_shm_kib"] and not external):
        _fast_dds_only()
        _check_profile()


def _check_profile():
    if any(os.environ.get(k) for k in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE",
                                       "FASTDDS_BUILTIN_TRANSPORTS")):
        raise ValueError("Fast DDSのプロファイルまたはトランスポートが指定済みです。SHM容量は「環境設定を使用」に戻すか、環境変数を解除してください。")


def shm_environment(folder: Path, capacity_kib: int | None) -> dict[str, str]:
    """Return only the environment overrides needed by one image publisher."""
    if capacity_kib is None:
        return {}
    _fast_dds_only()
    _check_profile()
    if type(capacity_kib) is not int or not 512 <= capacity_kib <= 131072:
        raise ValueError("SHM容量は512〜131072 KiBの整数で指定してください。")
    localhost = (os.environ.get("ROS_LOCALHOST_ONLY") == "1" or
                 os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE", "").upper() == "LOCALHOST")
    if localhost and os.environ.get("ROS_STATIC_PEERS", "").strip():
        raise ValueError("LOCALHOSTとROS_STATIC_PEERSを併用する場合はSHM容量を「環境設定を使用」にしてください。")

    def add(parent, name, value=None, **attrs):
        el = ET.SubElement(parent, name, **attrs)
        if value is not None:
            el.text = str(value)
        return el

    root = ET.Element("dds", xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles")
    profiles = add(root, "profiles")
    transports = add(profiles, "transport_descriptors")
    shm = add(transports, "transport_descriptor")
    add(shm, "transport_id", "image_shm")
    add(shm, "type", "SHM")
    add(shm, "segment_size", 1024 * capacity_kib)
    udp = add(transports, "transport_descriptor")
    add(udp, "transport_id", "image_udp")
    add(udp, "type", "UDPv4")
    participant = add(profiles, "participant", profile_name="image_publisher", is_default_profile="true")
    rtps = add(participant, "rtps")
    overrides = {}
    if localhost:
        # Jazzy rmw_fastrtps adds a second default SHM transport for LOCALHOST.
        # Replicate local-only discovery in XML, never exposing the node to the LAN.
        add(udp, "maxInitialPeersRange", 32)
        add(add(udp, "interfaceWhiteList"), "address", "127.0.0.1")
        builtin = add(rtps, "builtin")
        add(add(add(builtin, "metatrafficUnicastLocatorList"), "locator"), "udpv4")
        peer = add(add(add(builtin, "initialPeersList"), "locator"), "udpv4")
        add(peer, "address", "127.0.0.1")
        overrides.update(ROS_LOCALHOST_ONLY="0", ROS_AUTOMATIC_DISCOVERY_RANGE="SYSTEM_DEFAULT")
    user = add(rtps, "userTransports")
    for name in ("image_shm", "image_udp"):
        add(user, "transport_id", name)
    add(rtps, "useBuiltinTransports", "false")
    path = folder.resolve() / f"image-shm-{capacity_kib}.xml"
    if not path.exists():
        ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
    overrides["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(path)
    return overrides


def history_rates(run: dict) -> None:
    """A receipt in a remote Reader's history is not a SLAM callback or a pose."""
    history = run.get("dds_history")
    if not history:
        return
    main = {s["source"]: s.get("expected_frames") for s in run["streams"]}
    initial = run.get("initial_pose_metrics") or {}
    if initial and not initial.get("main_first_stamps_ns"):
        main = {}  # No measured playback followed the preparation.

    def summarize(items, expected, final):
        for item in items:
            n = item["expected_frames"] = expected.get(item["source"])
            count = item.get("received_frames")
            item["reception_pct"] = None
            if final and history["state"] != "error" and n and count is not None and count <= n:
                item["reception_pct"] = 100.0 * count / n

        def total(key):
            if items and all(s.get(key) is not None for s in items):
                return sum(s[key] for s in items)
            return None

        n, count = total("expected_frames"), total("received_frames")
        valid = n and count is not None and all(s["reception_pct"] is not None for s in items)
        return dict(expected_frames=n, received_frames=count,
                    reception_pct=100.0 * count / n if valid else None)

    history["total"] = summarize(history["streams"], main, run["state"] == "finished")
    history["preparation_total"] = summarize(
        history["preparation_streams"], {s["source"]: initial.get("sent_groups") for s in run["streams"]},
        initial.get("state") in ("timeout", "ready"),
    )
