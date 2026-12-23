"""Discover only published pose types. A topic name alone is not a type hint."""
from __future__ import annotations

from collections import Counter
from contextlib import contextmanager
import time

from .pose_log import POSE_TYPES

_TYPE_IDS = {name: key for key, name in POSE_TYPES.items()}


@contextmanager
def _graph():
    import rclpy
    from rclpy.context import Context
    from rclpy.signals import SignalHandlerOptions

    context = Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = rclpy.create_node("benchmark_pose_discovery", context=context,
                                 enable_rosout=False, start_parameter_services=False)
        yield node
    finally:
        if node is not None:
            node.destroy_node()
        context.shutdown()


def _published(node, topic):
    return Counter(info.topic_type for info in node.get_publishers_info_by_topic(topic))


def pose_topics():
    with _graph() as node:
        time.sleep(0.5)  # Give a new DDS participant time to discover its peers.
        topics = []
        for name, types in sorted(node.get_topic_names_and_types()):
            if not any(t in _TYPE_IDS for t in types):
                continue
            for cls, count in sorted(_published(node, name).items()):
                if cls not in _TYPE_IDS:
                    continue
                topic = {"name": name, "message_type": _TYPE_IDS[cls], "type": cls}
                if count > 1:
                    topic["publisher_count"] = count
                topics.append(topic)
        return topics


def resolve_pose_type(topic: str, timeout=5.0) -> str:
    """Allow slow discovery, and a short settling period for multiple publishers."""
    with _graph() as node:
        deadline = time.monotonic() + timeout
        while not _published(node, topic) and time.monotonic() < deadline:
            time.sleep(0.05)
        time.sleep(0.3)
        types = _published(node, topic)
    if len(types) == 1 and next(iter(types)) in _TYPE_IDS:
        return _TYPE_IDS[next(iter(types))]
    found = "、".join(sorted(types)) or "配信元なし"
    raise ValueError(f"{topic} の姿勢型を自動判別できません（{found}）。"
                     "配信元を起動するか、対応するメッセージ型を選択してください。")
