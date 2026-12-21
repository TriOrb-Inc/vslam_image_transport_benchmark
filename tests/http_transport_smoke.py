"""隔離したROS domainの実APIで、4眼bagの各モードと結果保存を確認する。

例: python3 tests/http_transport_smoke.py --url http://127.0.0.1:18002
稼働中の実験があるサーバーは変更しない。SLAMの精度評価は行わない。
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time
from urllib.request import Request, urlopen


def request(base, path, body=None):
    """ローカル検証サーバーへ期限付きのJSON要求を送る。"""
    data = None if body is None else json.dumps(body).encode()
    with urlopen(Request(base + path, data=data, headers={"Content-Type": "application/json"}), timeout=60) as response:
        return json.load(response)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True)
    parser.add_argument("--output", default=".artifacts/http-transport-smoke")
    args = parser.parse_args()
    base = args.url.rstrip("/")
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    current = request(base, "/api/status")
    if current["state"] in {"starting", "playing", "draining", "stopping"}:
        raise SystemExit("既存の実験が稼働中のため検証を開始しません。")
    catalog = request(base, "/api/bags")
    assert catalog["ros_available"], catalog
    bag = next(item for item in catalog["bags"] if not item["error"] and len(item["topics"]) >= 4)
    mappings = [
        {"source": topic["name"], "target": f"/benchmark_http_smoke/camera_{index}/image"}
        for index, topic in enumerate(bag["topics"])
    ]
    cases = [
        ("raw", {"mode": "raw"}),
        ("delay", {"mode": "delay", "delay": {"delay_ms": 200}}),
        ("h264_ip", {"mode": "h264", "h264": {"quality_mode": "crf", "crf": 23.5, "gop_size": 20}}),
        ("h264_i", {"mode": "h264", "h264": {"quality_mode": "qp", "qp": 23, "gop_size": 1}}),
    ]
    summary = []
    for name, options in cases:
        print(f"START {name}: {len(mappings)} cameras, rate=1", flush=True)
        request(base, "/api/play", {"bag_id": bag["id"], "mappings": mappings, "rate": 1, **options})
        deadline = time.monotonic() + max(30, bag["duration_sec"] + 30)
        next_update = time.monotonic() + 5
        while True:
            status = request(base, "/api/status")
            if status["state"] in {"error", "finished", "stopped"}:
                break
            if time.monotonic() > deadline:
                request(base, "/api/stop", {})
                raise AssertionError(f"{name} timed out")
            if time.monotonic() > next_update:
                print(f"WAIT {name}: {status['state']}", flush=True)
                next_update = time.monotonic() + 5
            time.sleep(.2)
        saved = request(base, "/api/run-export")
        (output / f"{name}.json").write_text(json.dumps(saved, ensure_ascii=False, indent=2))
        assert status["state"] == "finished", status
        assert all(stream["preview_available"] and stream["received_frames"] > 0 for stream in status["streams"]), status
        if name != "raw":
            for stream in status["transport"]["streams"]:
                sender = stream["sender"]
                assert sender["received_frames"] > 0 and sender["published_frames"] > 0, stream
                if name.startswith("h264"):
                    assert stream["receiver"]["published_frames"] > 0, stream
                    assert stream["receiver"]["output_encoding"] == "mono8", stream
                    assert sender["keyframes"] + sender["pframes"] == sender["published_frames"], stream
                if name == "h264_i":
                    assert sender["pframes"] == 0, stream
        result = {
            "case": name, "state": status["state"], "preview_frames": [s["received_frames"] for s in status["streams"]],
            "sender_frames": [s["sender"]["published_frames"] for s in status["transport"]["streams"]],
        }
        summary.append(result)
        print(json.dumps(result), flush=True)
    (output / "summary.json").write_text(json.dumps(summary, indent=2))
    print("HTTP / real ROS / four-camera integration passed.", flush=True)


if __name__ == "__main__":
    main()
