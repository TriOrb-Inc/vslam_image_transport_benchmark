"""Count observations at real boundaries. An observer is never a proxy for the SLAM subscriber."""
from __future__ import annotations

from pydantic import StrictStr

from .settings import SettingsModel


class CounterImport(SettingsModel):
    run_id: StrictStr
    counters: dict


# External diagnostics can have hundreds of fields. Only retain the counters below.
_ALIASES = {
    "received_images": "realtime_replay_received_image_count",
    "synced_bundles": "realtime_replay_sync_bundle_formed_count",
    "dispatched_bundles": "realtime_replay_sync_bundle_dispatched_count",
    "dropped_overflow": "realtime_replay_sync_bundle_dropped_dispatch_overflow_count",
    "dropped_stale": "realtime_replay_sync_bundle_dropped_stale_count",
    "processed_bundles": "realtime_replay_sync_window_processed_count",
    "successful_poses": "successful_poses",
}


def slam_counts(request: CounterImport) -> dict:
    raw = request.counters
    data = raw.get("diagnostics", raw)
    if not isinstance(data, dict):
        raise ValueError("diagnosticsには計測値のオブジェクトが必要です。")
    for record in (raw, data):
        if "run_id" in record and record["run_id"] != request.run_id:
            raise ValueError("診断JSONのrun_idが選択中の試行と異なります。")
    result = {}
    for key, alias in _ALIASES.items():
        value = data.get(key, data.get(alias))
        if value is not None and (type(value) is not int or not 0 <= value <= 2**53 - 1):
            raise ValueError(f"{key} は0以上の整数で指定してください。")
        result[key] = value
    external = raw.get("external_receivers", {})
    if not isinstance(external, dict):
        raise ValueError("external_receiversは配信先topicごとの計測値で指定してください。")
    if external:
        result["external_receivers"] = {}
        for topic, values in external.items():
            fields = ("received_frames", "published_frames", "dropped_frames")
            if not isinstance(values, dict) or any(
                type(values.get(k)) is not int or not 0 <= values[k] <= 2**53 - 1 for k in fields
            ):
                raise ValueError(f"{topic} の外部受信・送出・破棄数は0以上の整数で指定してください。")
            result["external_receivers"][topic] = {key: values[key] for key in fields}
    if all(v is None for v in result.values()):
        raise ValueError("SLAMの計測値が見つかりません。READMEの診断JSON形式を確認してください。")
    total = result["synced_bundles"]
    if total is not None and sum(result[k] or 0 for k in
                                 ("dropped_overflow", "dropped_stale", "dispatched_bundles")) > total:
        raise ValueError("破棄数と引き渡し数の合計が同期成立数を超えています。")
    return result


def encoding_rates(run: dict) -> None:
    """Normalize all encoders to the source timeline, including discarded images."""
    if run["mode"] != "h264" or run["state"] != "finished" or not run["streams"]:
        return
    link = run.get("transport", {}).get("bandwidth")
    if not link or run.get("frame_rate_fallback_sources"):
        return
    spans = []
    for item in run["streams"]:
        rate = run.get("source_frame_rates", {}).get(item["source"])
        if not rate or not item.get("expected_frames"):
            return
        spans.append(item["expected_frames"] / rate)
    encoders = [entry.get("sender", {}) for entry in run["transport"]["streams"]]
    if len(encoders) != len(spans) or any("output_bytes" not in e or "published_frames" not in e
                                          for e in encoders):
        return
    seconds = max(spans)
    link.update(source_duration_s=seconds,
                generated_kbps=sum(e["output_bytes"] for e in encoders) * 8 / 1000 / seconds,
                encoded_fps_per_camera=sum(e["published_frames"] for e in encoders) / len(encoders) / seconds)


def frame_counts(run: dict) -> list[dict]:
    transports = {r["source"]: r for r in run.get("transport", {}).get("streams", [])}
    result = []
    for stream in run["streams"]:
        source = stream["source"]
        link = transports.get(source, {})
        expected = stream.get("expected_frames")
        stages = []

        def add(key, label, received, published=None, dropped=None, upstream=None):
            missing = None if upstream is None or received is None else max(0, upstream - received)
            stages.append(dict(key=key, label=label, received=received, published=published, dropped=dropped,
                               missing=missing))

        # Bag counts are planned totals. Do not report future frames as drops during playback/abort.
        previous = expected if run["state"] == "finished" else None
        if run.get("timing_metrics") and source == run["timing"]["reference_source"]:
            add("reference", "基準画像の観測", run["timing_metrics"]["source_frames"], upstream=previous)
        if run["mode"] != "raw":
            chain = [("sender", "遅延" if run["mode"] == "delay" else "エンコード")]
            if run["mode"] == "h264":
                if "selection" in link:
                    chain.insert(0, ("selection", "圧縮前の画像選別"))
                if run["h264"]["bandwidth_kbps"]:
                    chain.append(("bandwidth", "帯域制限"))
                chain.append(("receiver", "デコード" if run["h264"]["decoder"] == "local" else "外部デコード"))
            for key, label in chain:
                counters = link.get(key, {})
                if key == "receiver" and run["h264"]["decoder"] == "external":
                    remote = (run.get("slam_counts") or {}).get("external_receivers", {})
                    counters = remote.get(stream["target"], {})
                    # A persistent decoder's cumulative count may include preparation
                    # or another trial. Excess input cannot demonstrate zero loss.
                    received = counters.get("received_frames")
                    if previous is not None and received is not None and received > previous:
                        previous = None
                sent = counters.get("published_frames")
                add(key, label, counters.get("received_frames"), sent, counters.get("dropped_frames"), previous)
                previous = sent
        if run["mode"] != "h264" or run["h264"]["decoder"] != "external":
            add("preview", "プレビュー観測", stream["received_frames"], upstream=previous)
        result.append(dict(source=source, target=stream["target"], expected_frames=expected, stages=stages))
    return result
