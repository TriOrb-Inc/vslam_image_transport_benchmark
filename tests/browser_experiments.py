"""実際のWeb UIで配信操作とevo評価を確認し、動画・画像を保存する。

実行例: .venv/bin/python tests/browser_experiments.py
配信操作にはスタブを使用し、ホストのファイル選択と軌跡評価には合成データと実際のFastAPIを使う。
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import socket
import subprocess
import sys
import threading
from urllib.parse import urlparse


ROOT = Path(__file__).resolve().parents[1]
HOST_IP = "192.0.2.14"
SOURCE = "/camera1/image"
SECOND_SOURCE = "/triorb/camera2/image"
CUSTOM_TARGET = "/custom/camera1/image"


class ApiFixture:
    """ROSを使わず、ブラウザから送られた実験条件を記録する。"""

    def __init__(self):
        self.requests = []
        self.current = {
            "state": "idle", "mode": "raw", "bag_id": None, "streams": [],
            "logs": [], "rate": 1, "publish_clock": False, "error": None,
        }
        raw_topics = [
            {"name": SOURCE, "camera_number": 1, "suggested_target": SOURCE,
             "width": 1280, "height": 720, "encoding": "rgb8",
             "type": "sensor_msgs/msg/Image", "message_count": 62},
            {"name": SECOND_SOURCE, "camera_number": 2, "suggested_target": SECOND_SOURCE,
             "width": 640, "height": 480, "encoding": "mono8",
             "type": "sensor_msgs/msg/Image", "message_count": 62},
        ]
        self.bags = [{
            "id": "experiment.db3", "name": "experiment.db3", "duration_sec": 3.05,
            "size_bytes": 100000000, "message_count": 124, "topics": raw_topics,
            "error": None,
        }, {
            "id": "demo/compressed.db3", "name": "compressed.db3", "duration_sec": 1,
            "size_bytes": 10000, "message_count": 10, "error": None,
            "topics": [{"name": "/camera/compressed", "type": "sensor_msgs/msg/CompressedImage",
                        "width": None, "height": None, "encoding": None,
                        "camera_number": 1, "suggested_target": "/camera/compressed", "message_count": 10}],
        }]

    def status(self):
        return self.current

    def close(self):
        pass

    def finish(self, state):
        self.current.update(state=state, result_file=f"result/runs/benchmark-{self.current['run_id']}.json")

    def handle(self, route):
        """使用するAPI応答を返し、未知のAPIは失敗させる。"""
        request = route.request
        path = urlparse(request.url).path
        body = json.loads(request.post_data) if request.post_data else None
        self.requests.append({"path": path, "body": body})
        headers = {"Content-Type": "application/json"}
        if path == "/api/bags":
            result = {"bags": self.bags, "ros_available": True, "ros_error": None}
        elif path == "/api/status":
            result = {**self.current, "host_ip": HOST_IP}
        elif path == "/api/play":
            preview = body["mode"] != "h264" or body["h264"]["decoder"] != "external"
            self.current = {
                **body, "state": "playing", "run_id": "browser-validation",
                "preview_enabled": preview,
                "streams": [{**item, "width": None, "height": None, "encoding": None,
                             "received_frames": 0 if preview else None,
                             "preview_available": False, "frame_id": "camera_frame"}
                            for item in body["mappings"]],
                "logs": ["Browser API fixture: no ROS process was started."],
                "transport": {"streams": []}, "error": None,
            }
            result = self.current
        elif path == "/api/stop":
            self.finish("stopped")
            result = self.current
        elif path == "/api/receiver-config":
            result = {"receiver_commands": [
                f"ros2 run benchmark_transport receiver --ros-args -p input:={item['target']}/ffmpeg"
                for item in body["mappings"]
            ]}
        elif path == "/api/evaluate" or path.startswith("/api/evaluation-files/"):
            route.continue_()
            return
        else:
            route.fulfill(status=404, content_type="application/json",
                          body=json.dumps({"detail": f"Unexpected fixture API: {path}"}))
            return
        route.fulfill(status=200, headers=headers, body=json.dumps(result))

    def play_requests(self):
        return [item["body"] for item in self.requests if item["path"] == "/api/play"]

    def evaluations(self):
        return [item["body"] for item in self.requests if item["path"] == "/api/evaluate"]


def select_host_files(page, kind, *names):
    """ホストの一覧から実際に選択し、指定したファイルがすべて表示されるまで待つ。"""
    from playwright.sync_api import expect

    page.locator(f"#{kind}-host").click()
    picker = page.locator("dialog#host-picker")
    expect(picker).to_be_visible()
    expect(picker.locator("#host-title")).to_contain_text(page.locator(f"#{kind}-title").inner_text())
    for name in names:
        choice = picker.locator(".host-file").filter(has_text=name).locator("input")
        expect(choice).to_have_attribute("type", "checkbox" if kind == "estimate" else "radio")
        choice.check()
    picker.locator("#host-load").click()
    expect(picker).to_be_hidden()
    for name in names:
        expect(page.locator(f"#{kind}-list")).to_contain_text(name)


def run_checks(page, fixture, output):
    """タブ状態、条件保持、入力境界、実行中ロックを実ブラウザで確認する。"""
    from playwright.sync_api import expect

    default_mappings = [{"source": name, "target": name} for name in (SOURCE, SECOND_SOURCE)]
    recorded_formats = ["1280 × 720 / rgb8", "640 × 480 / mono8"]
    details = page.locator(".preview-details")

    def check_host_ip():
        connection = page.locator("#connection")
        expect(connection).to_be_visible()
        expect(connection).to_have_text(f"ホスト {HOST_IP}")
        expect(connection).not_to_contain_text("API 接続済み")

    def assert_above(upper, lower):
        top = page.locator(upper).bounding_box()
        bottom = page.locator(lower).bounding_box()
        assert top["y"] + top["height"] <= bottom["y"], f"{upper} が {lower} の上にありません"

    def assert_same_css(reference, others, *properties):
        for prop in properties:
            expected = page.locator(reference).evaluate("(el, key) => getComputedStyle(el)[key]", prop)
            for selector in others:
                expect(page.locator(selector)).to_have_css(prop, expected)

    def assert_one_line(locator):
        assert locator.evaluate("""row => {
            const range = document.createRange();
            range.selectNodeContents(row);
            const rects = [...range.getClientRects()].filter(r => r.width > 0);
            return rects.length && Math.max(...rects.map(r => r.top)) < Math.min(...rects.map(r => r.bottom));
        }"""), f"{locator} が折り返されています"

    def check_mode(mode):
        selected = page.get_by_role("tab", selected=True)
        expect(selected).to_have_count(1)
        expect(selected).to_have_attribute("data-mode", mode)
        expect(selected).to_have_attribute("tabindex", "0")
        panel = page.get_by_role("tabpanel")
        expect(panel).to_have_attribute("id", selected.get_attribute("aria-controls"))
        expect(panel).to_have_attribute("aria-labelledby", selected.get_attribute("id"))
        expect(panel.locator(".control-column > *")).to_have_count(3)
        playback = panel.locator(".control-column > .source-panel + #mapping-panel + .playback-settings")
        expect(playback).to_be_visible()
        assert_above(".source-panel", "#mapping-panel")
        assert_above("#mapping-panel", ".playback-settings")
        expect(playback).to_have_attribute("aria-labelledby", "playback-heading")
        expect(playback.locator("#playback-heading")).to_have_text("再生設定")
        rate_row = playback.locator(":scope > .panel-heading:first-child + .rate-row")
        rate = rate_row.locator("#playback-rate")
        expect(rate).to_be_visible()
        expect(rate).to_have_attribute("aria-describedby", "rate-range")
        assert rate.evaluate("input => [Number(input.min), Number(input.max)]") == [0.1, 4.0]
        expect(rate_row.locator('label[for="playback-rate"]')).to_contain_text("再生速度")
        rate_range = rate_row.locator("#rate-range")
        expect(rate_range).to_be_visible()
        expect(rate_range).to_have_text("0.1〜4.0倍")
        expect(playback.locator("#rate-help")).to_have_count(0)
        assert_one_line(rate_row)
        expect(playback.locator(".rate-row + .initial-pose-settings #initial-pose-mode")).to_be_visible()
        expect(playback.locator(".clock-setting #publish-clock")).to_be_visible()
        expect(playback.locator(".clock-setting + #clock-help:last-child")).to_be_visible()
        expect(playback.locator(".timing-settings #save-poses")).to_be_visible()
        expect(playback.locator(".timing-settings #timing-enabled")).to_be_visible()
        expect(page.locator("#dds-player-shm")).to_be_visible()
        expect(page.locator("#dds-output-shm")).to_be_visible(visible=mode != "raw")
        assert_above(".dds-settings", ".clock-setting")
        expect(playback.locator(".timing-settings")).not_to_contain_text("姿勢の受信")
        assert_same_css(".clock-setting", (
            ".toggle-row:has(#save-poses)", ".toggle-row:has(#timing-enabled)",
        ), "border-top", "padding-top", "margin-top")
        rows = (".rate-row", ".initial-pose-settings", ".timing-settings", ".clock-setting", ".clock-note")
        for upper, lower in zip(rows, rows[1:]):
            assert_above(upper, lower)
        settings = playback.locator(":scope > .timing-settings + section.mode-settings")
        expect(settings).to_have_count(1)
        expect(settings.locator(".panel-heading .small-tag")).to_have_count(0)
        expect(settings).not_to_contain_text("STAMP保持")
        expect(settings).not_to_contain_text("I / P")
        expect(settings).to_be_visible(visible=mode != "raw")
        expect(settings.locator("#delay-ms")).to_be_visible(visible=mode == "delay")
        expect(settings.locator("#quality-mode")).to_be_visible(visible=mode == "h264")
        if mode != "raw":
            assert_above(".timing-settings", ".mode-settings")
            assert_above(".mode-settings", ".clock-setting")
            title = "遅延配信の条件" if mode == "delay" else "H.264配信の条件"
            expect(settings.get_by_role("heading")).to_have_text(title)

    def check_preview(state):
        expect(page.locator("#monitor-heading")).to_have_text("Preview")
        assert_same_css("#source-heading", (
            "#monitor-heading", "#playback-heading", "#mapping-heading", "#log-panel summary",
            "#files-heading", "#evaluation-settings", "#run-heading", "#scores-heading", "#plot-heading",
        ), "font-size", "font-weight")
        assert_same_css(".rate-row label", (
            ".toggle-row:has(#publish-clock) > span:first-child", ".toggle-row:has(#timing-enabled) > span:first-child",
            ".toggle-row:has(#save-poses) > span:first-child", "label[for=initial-pose-mode]",
        ), "font-size", "font-weight", "color")
        assert_same_css("#clock-help", ("#timing-help",), "font-size", "color")
        expect(page.locator(".monitor-heading .eyebrow")).to_have_count(0)
        badge = page.locator(".monitor-heading #playback-state")
        expect(badge).to_have_text(f"status:{state}")
        heading = page.locator("#monitor-heading").bounding_box()
        status = badge.bounding_box()
        assert 0 <= status["x"] - (heading["x"] + heading["width"]) <= 24, "状態はPreviewのすぐ右に表示"
        assert status["y"] <= heading["y"] + heading["height"] / 2 <= status["y"] + status["height"]
        expect(page.locator(".monitor-note:visible, .experiment-panel:visible")).to_have_count(0)
        assert_above(".monitor-metrics", ".monitor-heading")
        assert_above(".monitor-heading", "#previews")
        expect(page.locator(".monitor-metrics > div > span")).to_have_text(
            ["camera topic数", "プレビュー受信", "再生速度"]
        )
        expect(page.locator("#stream-count")).to_have_text("2")
        expect(page.locator("#current-rate")).to_be_visible()
        assert_one_line(page.locator(".monitor-metrics"))
        streams = fixture.bags[0]["topics"]
        expect(page.locator(".preview-card-heading .preview-source-label")).to_have_text(
            ["Image source topic"] * len(streams)
        )
        expect(page.locator(".preview-card-heading h4")).to_have_text([topic["name"] for topic in streams])
        topics = page.locator(".preview-info .preview-topics")
        expect(topics).to_have_text([f"topic : {topic['name']}" for topic in streams])
        expect(details).to_contain_text(recorded_formats)
        expect(page.locator("#previews")).not_to_contain_text("frame_id")
        expect(page.locator("#previews")).not_to_contain_text("camera_frame")
        for row in page.locator(".preview-info").all():
            expect(row.locator(".preview-details")).to_have_css("border-top-width", "0px")
            counter = row.locator(".preview-details > span").last
            if page.locator("#h264-decoder").is_visible() and page.locator("#h264-decoder").input_value() == "external":
                expect(counter).to_have_text("—")
            else:
                expect(counter).to_contain_text("frames")
            assert_one_line(row)

    def check_empty_targets():
        fields = page.locator("#mappings .mapping-target")
        expect(fields).to_have_count(len(default_mappings))
        for field in fields.all():
            expect(field).to_have_value("")
            expect(field).to_have_attribute("placeholder", "-")
            assert field.evaluate("input => input.checkValidity()")

    expect(page.locator("#play")).to_be_enabled()
    check_host_ip()
    expect(page.locator(".brand .eyebrow")).to_have_text("ROS 2")
    expect(page.locator("#playback-view .page-heading, #playback-view .environment-tag")).to_have_count(0)
    expect(page.get_by_role("tab")).to_have_text(["raw配信", "遅延配信", "H.264配信"])
    expect(page.locator("#source-heading")).to_have_text("Source")
    expect(page.locator(".source-panel")).not_to_contain_text("assets 内の rosbag")
    expect(page.locator('label#bag-path[for="bag-select"]')).to_have_text("assets/experiment.db3")
    assert_above("#bag-path", "#bag-select")
    expect(page.locator("#bag-message")).to_be_empty()
    expect(page.locator("#action-hint")).to_be_hidden()
    expect(page.locator("#playback-view")).not_to_contain_text("BASELINE")
    expect(page.locator(".playback-settings")).not_to_contain_text("ROSBAG2")
    check_preview("待機中")
    expect(page.locator("#received-count")).to_have_text("0枚")
    check_mode("raw")
    summary = page.locator("details#mapping-panel > summary")
    target = page.locator("#target-0")
    expect(summary).to_contain_text("トピック変換")
    expect(target).to_be_hidden()
    page.screenshot(path=str(output / "01-raw-desktop.png"), full_page=True)

    summary.click()
    expect(page.locator("#mappings .mapping-label")).to_have_text(["camera1", "camera2"])
    expect(page.locator("#mappings .mapping-source")).to_contain_text([SOURCE, SECOND_SOURCE])
    check_empty_targets()
    camera1 = page.locator("#mappings .mapping-label input").first
    camera1.uncheck()
    expect(details).to_contain_text(recorded_formats[1])
    camera1.check()
    target.fill(CUSTOM_TARGET)
    summary.click()
    expect(target).to_be_hidden()
    camera1_topic = page.locator(".preview-topics").first
    expect(page.locator(".preview-card-heading h4").first).to_have_text(SOURCE)
    expect(camera1_topic).to_have_text(f"topic : {CUSTOM_TARGET}")
    # 以前のバージョンは未変換の配信先にも記録名を保存していた。
    page.evaluate("""() => {
        const key = "vslam-benchmark-settings-v1";
        const saved = JSON.parse(localStorage.getItem(key));
        const second = saved.bags[saved.selectedBag].modes.raw.mappings[1];
        second.target = second.source;
        localStorage.setItem(key, JSON.stringify(saved));
    }""")
    page.reload()
    expect(page.locator("#play")).to_be_enabled()
    summary.click()
    expect(target).to_have_value(CUSTOM_TARGET)
    expect(page.locator("#target-1")).to_have_value("")
    target.fill("invalid")
    summary.click()
    page.locator("#play").click()
    expect(target).to_be_focused()
    assert not fixture.play_requests()
    page.locator("#reset-mappings").click()
    check_empty_targets()
    expect(camera1_topic).to_have_text(f"topic : {SOURCE}")
    summary.click()

    page.locator("#timing-enabled").check()
    page.locator("#tab-raw").press("ArrowRight")
    check_mode("delay")
    expect(page.locator("#tab-delay")).to_be_focused()
    expect(page.locator("#timing-enabled")).not_to_be_checked()
    page.locator("#publish-clock").check()
    summary.click()
    target.fill(CUSTOM_TARGET)
    summary.click()
    page.locator("#delay-ms").fill("125")
    expect(page.locator("#dds-warning")).to_be_hidden()
    page.locator("#dds-statistics").check()
    expect(page.locator("#dds-warning")).to_contain_text("SLAM側の設定が必要")
    page.locator("#dds-warning summary").click()
    expect(page.locator("#dds-warning code")).to_contain_text("HISTORY_LATENCY_TOPIC")
    expect(page.locator("#dds-warning a")).to_have_attribute("download", "")
    page.locator("#dds-player-shm").select_option("512")
    page.locator("#dds-output-shm").select_option("16384")
    page.locator(".dds-settings").screenshot(path=str(output / "dds-settings.png"))
    page.locator("#jitter-ms").fill("20")
    page.locator("#per-topic-delays input").first.fill("50")
    page.locator("#playback-rate").fill("0.5")
    page.locator("#playback-rate").dispatch_event("change")
    expect(page.locator("#current-rate")).to_have_text("0.5×")
    page.screenshot(path=str(output / "02-delay-desktop.png"), full_page=True)

    page.locator("#tab-delay").press("End")
    check_mode("h264")
    expect(page.locator("#tab-h264")).to_be_focused()
    expect(page.locator("#dds-statistics")).not_to_be_checked()
    expect(page.locator("#dds-output-shm")).to_have_value("0")
    expect(page.locator("#playback-rate")).to_have_value("1")
    expect(page.locator("#publish-clock")).not_to_be_checked()
    page.locator("#h264-crf").fill("23.5")
    assert page.locator("#h264-crf").evaluate("input => input.checkValidity()"), "Fractional CRF rejected"
    page.locator("#quality-mode").select_option("qp")
    expect(page.locator("#h264-qp")).to_be_visible()
    expect(page.locator("#h264-crf")).to_be_disabled()
    page.locator("#h264-qp").fill("18")
    page.locator('[data-gop="1"]').click()
    expect(page.locator("#h264-gop")).to_have_value("1")
    expect(page.locator("#gop-help")).to_contain_text("すべてIフレーム")
    page.locator('[data-gop="20"]').click()
    expect(page.locator("#gop-help")).to_contain_text("Pフレーム19枚")
    page.screenshot(path=str(output / "03-h264-desktop.png"), full_page=True)

    page.locator("#tab-h264").press("Home")
    check_mode("raw")
    expect(page.locator("#tab-raw")).to_be_focused()
    expect(page.locator("#timing-enabled")).to_be_checked()
    expect(page.locator("#timing-fields")).to_be_hidden()
    expect(page.locator("#timing-parameters")).to_be_visible()
    page.locator("#tab-delay").click()
    expect(page.locator("#delay-ms")).to_have_value("125")
    expect(page.locator("#jitter-ms")).to_have_value("20")
    expect(page.locator("#per-topic-delays input").first).to_have_value("50")
    expect(page.locator("#playback-rate")).to_have_value("0.5")
    page.reload()
    expect(page.locator("#tab-delay")).to_have_attribute("aria-selected", "true")
    expect(page.locator("#dds-player-shm")).to_have_value("512")
    expect(page.locator("#dds-output-shm")).to_have_value("16384")
    expect(page.locator("#dds-statistics")).to_be_checked()
    expect(page.locator("#delay-ms")).to_have_value("125")
    expect(page.locator("#publish-clock")).to_be_checked()
    expect(page.locator("#play")).to_be_enabled()

    page.locator("#jitter-ms").fill("200")
    request_count = len(fixture.play_requests())
    page.locator("#play").click()
    assert len(fixture.play_requests()) == request_count, "Invalid jitter started a run"
    page.locator("#jitter-ms").fill("20")
    page.locator("#play").click()
    expect(page.locator("#playback-state")).to_have_text("status:配信中")
    submitted = fixture.play_requests()[-1]
    assert submitted["mode"] == "delay", submitted
    assert submitted["dds"] == {"player_shm_kib": 512, "output_shm_kib": 16384, "statistics": True}
    expect(page.locator("#dds-output-shm")).to_be_disabled()
    expect(page.locator("#dds-statistics")).to_be_disabled()
    assert submitted["publish_clock"] and not submitted["timing"]["enabled"]
    assert submitted["mappings"] == [{"source": SOURCE, "target": CUSTOM_TARGET}, default_mappings[1]]
    expect(details).to_contain_text(recorded_formats)
    assert submitted["delay"]["delay_ms"] == 125, submitted
    assert submitted["delay"]["per_topic_delay_ms"][SOURCE] == 50, submitted
    assert submitted["rate"] == 0.5, submitted
    for tab in ("raw", "delay", "h264"):
        expect(page.locator(f"#tab-{tab}")).to_be_disabled()
    expect(page.locator("#delay-ms")).to_be_disabled()

    fixture.current["streams"][0].update(width=1600, height=1300, encoding="mono8", received_frames=62)
    fixture.current["streams"][1]["preview_error"] = "表示用画像を作成できません"
    fixture.current["dds_history"] = {
        "state": "measuring",
        "streams": [{**row, "received_frames": 57, "expected_frames": 62} for row in submitted["mappings"]],
        "total": {"received_frames": 114, "expected_frames": 124},
    }
    fixture.current["state"] = "draining"
    expect(page.locator("#playback-state")).to_have_text("status:残りの画像を送出中", timeout=5000)
    expect(page.locator("#dds-live")).to_contain_text("114")
    expect(page.locator("#received-count")).to_have_text("62枚")
    expect(target).to_have_value(CUSTOM_TARGET)
    expect(page.locator("#target-1")).to_have_value("")
    info = page.locator(".preview-info").first
    expect(info.locator(".preview-details")).to_contain_text("1600 × 1300 / mono8")
    expect(details.last).to_contain_text(recorded_formats[1])
    expect(info.locator(".preview-details")).to_contain_text("62 frames")
    assert_one_line(info)
    expect(page.locator("#previews .preview-error:visible")).to_contain_text("表示用画像を作成できません")
    assert_above(".preview-card:last-child .preview-details", "#previews .preview-error:visible")
    expect(page.locator("#tab-h264")).to_be_disabled()
    page.locator("#stop").click()
    expect(page.locator("#playback-state")).to_have_text("status:停止済み")
    expect(page.locator("#tab-h264")).to_be_enabled()
    summary.click()
    page.locator("#reset-mappings").click()
    expect(camera1_topic).to_have_text(f"topic : {SOURCE}")
    expect(details.first).to_contain_text(recorded_formats[0])
    expect(details.first).to_contain_text("0 frames")
    summary.click()

    page.locator("#tab-h264").click()
    expect(page.locator("#h264-qp")).to_have_value("18")
    page.locator("#quality-mode").select_option("bitrate")
    page.locator("#h264-bitrate").fill("4000")
    page.locator("#h264-gop").fill("0")
    request_count = len(fixture.play_requests())
    page.locator("#play").click()
    assert len(fixture.play_requests()) == request_count, "Invalid GOP started a run"
    page.locator('[data-gop="1"]').click()
    page.locator("#h264-decoder").select_option("external")
    expect(page.locator("#external-decoder-note")).to_contain_text("ROS_LOCALHOST_ONLY=0")
    expect(page.locator("#external-decoder-note")).to_contain_text("ROS_DOMAIN_ID")
    expect(page.locator("#received-count")).to_have_text("—")
    expect(page.locator(".preview-state")).to_have_text(["プレビュー対象外"] * 2)
    page.locator("#dds-output-shm").select_option("8192")
    expect(page.locator("#dds-output-help")).to_contain_text("受信コマンド")
    page.locator("#prepare-receiver").click()
    expect(page.locator(".mode-settings #receiver-instructions")).to_be_visible()
    expect(page.locator("#receiver-command")).to_contain_text("ros2 run")
    receiver, = [item["body"] for item in fixture.requests if item["path"] == "/api/receiver-config"]
    assert receiver["mappings"] == default_mappings
    assert receiver["dds"]["output_shm_kib"] == 8192
    page.locator("#play").click()
    expect(page.locator("#playback-state")).to_have_text("status:配信中")
    submitted = fixture.play_requests()[-1]
    assert submitted["mode"] == "h264", submitted
    assert submitted["mappings"] == default_mappings
    assert submitted["h264"]["quality_mode"] == "bitrate", submitted
    assert submitted["h264"]["bitrate_kbps"] == 4000, submitted
    assert submitted["h264"]["gop_size"] == 1, submitted
    assert submitted["h264"]["decoder"] == "external", submitted
    expect(page.locator("#received-count")).to_have_text("—")
    expect(page.locator(".preview-details > span:last-child")).to_have_text(["—", "—"])
    fixture.finish("finished")
    expect(page.locator("#playback-state")).to_have_text("status:再生完了")
    # 旧結果に保存された0枚も、プレビュー未計測として扱う。
    fixture.current.pop("preview_enabled")
    for stream in fixture.current["streams"]:
        stream["received_frames"] = 0
    with page.expect_response("**/api/status"):
        page.locator("#h264-decoder").select_option("local")
    expect(page.locator("#received-count")).to_have_text("0枚")
    page.locator("#h264-decoder").select_option("external")
    expect(page.locator("#received-count")).to_have_text("—")

    page.locator("#bag-select").select_option("demo/compressed.db3")
    expect(page.locator("#bag-path")).to_have_text("assets/demo/compressed.db3")
    expect(page.locator("#stream-count")).to_have_text("1")
    expect(page.locator(".preview-topics")).to_have_text("topic : /camera/compressed")
    expect(details).to_contain_text("— × — / —")
    page.locator("#tab-delay").click()
    expect(page.locator("#play")).to_be_disabled()
    expect(page.locator("#action-hint")).to_be_visible()
    expect(page.locator("#action-hint")).to_contain_text("raw Image")
    page.locator("#tab-raw").click()
    expect(page.locator("#play")).to_be_enabled()
    expect(page.locator("#action-hint")).to_be_hidden()
    expect(page.locator("#run-results")).to_be_hidden()
    page.locator("#nav-evaluation").click()
    expect(page.locator("#evaluation-view")).to_be_visible()
    check_host_ip()
    expect(page.locator("#run-results")).to_be_hidden()
    expect(page.locator("#run-save-status")).to_have_count(0)
    run_file = page.locator("#run-file")
    filename = Path(fixture.current["result_file"]).name
    run_file.set_input_files({"name": "bad.json", "mimeType": "application/json", "buffer": b"{"})
    expect(page.locator("#run-file-error")).to_be_visible()
    expect(page.locator("#run-results")).to_be_hidden()
    # The remote decoder can count across runs. Do not call an excess input count zero loss.
    fixture.current["frame_counts"] = [{
        **default_mappings[0], "expected_frames": 62, "stages": [
            {"key": "sender", "label": "エンコード", "published": 62},
            {"key": "receiver", "label": "外部デコード", "received": 64, "missing": 0},
        ],
    }]
    run_file.set_input_files({
        "name": filename, "mimeType": "application/json",
        "buffer": json.dumps({"schema_version": 1, "run": fixture.current}).encode(),
    })
    expect(page.locator("#run-file-error")).to_be_hidden()
    expect(page.locator("#run-list")).to_contain_text(filename)
    expect(page.locator("#evaluation-view #run-results")).to_be_visible()
    expect(page.locator("#run-heading")).to_have_text("実験結果")
    expect(page.locator("#run-description")).to_contain_text("experiment.db3 · H.264")
    expect(page.locator("#run-description")).to_contain_text("外部デコーダー")
    expect(page.locator("#run-description")).to_contain_text("帯域制限なし")
    expect(page.locator("#frame-rows")).to_contain_text("入力が前段の送出数を超過")
    expect(page.locator("#frame-rows tr:last-child td:last-child")).to_have_text("—")
    assert_above(".plot-panel", "#run-results")
    # 同名・同じ run_id でもクライアントから読み込んだファイルは診断取込の対象外。
    expect(page.locator("#counter-file")).to_be_disabled()
    expect(page.locator("#export-run")).to_have_count(0)
    page.locator("#nav-playback").click()
    page.locator("#bag-select").select_option("experiment.db3")
    for width in (320, 768, 390):
        page.set_viewport_size({"width": width, "height": 844})
        assert_one_line(page.locator("#stop"))
        for label in page.locator(".bag-metrics span").all():
            assert_one_line(label)
        for mode in ("raw", "delay", "h264"):
            page.locator(f"#tab-{mode}").click()
            check_mode(mode)
            assert page.evaluate("document.documentElement.scrollWidth <= innerWidth"), (mode, width)
    check_preview("再生完了")
    expect(target).to_be_hidden()
    summary.click()
    expect(target).to_be_visible()
    summary.click()
    expect(target).to_be_hidden()
    page.screenshot(path=str(output / "04-h264-mobile.png"), full_page=True)
    assert page.evaluate("document.documentElement.scrollWidth <= innerWidth"), "Mobile page overflows horizontally"


def tum(name, shift=0, drift=0, epoch=1700000000):
    rows = [
        f"{epoch}.{i * 50000000 + 1:09d} {i / 10 + shift} {drift * i} 0 0 0 0 1"
        for i in range(15)
    ]
    return {"name": name, "mimeType": "text/plain", "buffer": "\n".join(rows).encode()}


def check_evaluation(page, fixture, output):
    """実データに依存せず、ファイルの選択から比較結果の保存まで確認する。"""
    from playwright.sync_api import expect

    offset = len(fixture.requests)
    page.locator("#nav-evaluation").click()
    expect(page.locator("#run-results")).to_be_visible()
    expect(page.locator("#counter-file")).to_be_disabled()
    alignment = page.locator("#alignment")
    expect(alignment).to_have_value("none")
    expect(alignment.locator("option:checked")).to_contain_text("補正なし")
    inputs = page.locator(".evaluation-inputs")
    expect(inputs.locator("#gt-title")).to_have_text("基準軌跡（GT）")
    expect(inputs.locator("#estimate-title")).to_have_text("推定軌跡（SLAM）")
    expect(page.locator("#plot-prompt")).to_contain_text("基準軌跡（GT）")
    expect(inputs).not_to_contain_text("縮尺固定")
    expect(inputs).not_to_contain_text("サーバー上で比較し、保存しません。")
    expect(inputs).not_to_contain_text("キーフレームと実験結果はブラウザで表示します。")
    keyframes = {
        "name": "map.tum", "mimeType": "text/plain",
        "buffer": b"1 0 0 0 0 0 0 1\n1 0 1 0 0 0 1 0\n2 1 1 0 0 0 0 1\n",
    }
    picker = page.locator("#keyframe-file")
    toggle = page.locator("#show-keyframes")
    listing = page.locator("#keyframe-list")
    xy = page.locator("#xy-plot")
    picker.set_input_files(keyframes)
    expect(listing).to_contain_text("map.tum")
    expect(listing).to_contain_text("3 点")
    expect(toggle).to_be_checked()
    expect(xy).to_be_visible()
    expect(page.locator("#plot-time")).to_be_hidden()
    expect(page.locator("#scores")).to_be_hidden()
    toggle.uncheck()
    expect(xy).to_be_hidden()
    toggle.check()
    expect(xy).to_be_visible()
    listing.locator("button").click()
    expect(listing).to_be_empty()
    expect(xy).to_be_hidden()

    page.locator("#gt-file").set_input_files(tum("gt.txt"))
    expect(page.locator("#plot-status")).to_have_text("GTのみ")
    assert not fixture.evaluations(), "地図とGTのみで評価が実行された"
    estimates = page.locator("#estimate-files")
    estimates.set_input_files([tum("offset.txt", shift=2), tum("drift,2.txt", drift=0.01)])
    rows = page.locator("#score-body tr")
    offset_ate = rows.first.locator("td").first
    expect(rows).to_have_count(2)
    expect(page.locator("#scores thead th").first).to_have_text("推定軌跡（SLAM）")
    # 初期状態では、推定軌跡に加えた2 mのずれがそのまま位置ATEに現れる。
    expect(offset_ate).to_have_text("2.0000")
    assert [body["settings"]["alignment"] for body in fixture.evaluations()] == ["none", "none"]
    expect(rows.last.locator("td").first).to_have_text("0.0823")
    page.locator("#plot-time").fill("10")
    expect(page.locator("#plot-seconds")).to_have_text("0.500 s")
    assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
    page.screenshot(path=str(output / "05-evaluation-mobile.png"), full_page=True)
    page.set_viewport_size({"width": 1440, "height": 1080})
    alignment.select_option("first")
    expect(rows).to_have_count(2)
    expect(offset_ate).to_have_text("0.0000")
    expect(rows.last.locator("td").first).to_have_text("0.0823")
    alignment.select_option("none")
    expect(offset_ate).to_have_text("2.0000")
    expect(rows).to_have_count(2)
    progress = page.locator("#evaluation-progress")
    expect(progress).to_be_hidden()
    page.locator("#error-kind").select_option("rpe")
    expect(page.locator("#point-values")).to_contain_text("0.1000 m")
    # 地図の時刻が GT と重ならなくても全点を重ね、評価値や選択時刻には影響させない。
    evaluation_count = len(fixture.evaluations())
    scores = rows.all_text_contents()
    original = xy.evaluate("canvas => canvas.toDataURL()")
    picker.set_input_files(keyframes)
    expect(listing).to_contain_text("3 点")
    expect(page.locator("#evaluation-errors")).to_be_hidden()
    page.wait_for_function("before => document.querySelector('#xy-plot').toDataURL() !== before", arg=original)
    toggle.uncheck()
    page.wait_for_function("before => document.querySelector('#xy-plot').toDataURL() === before", arg=original)
    toggle.check()
    expect(page.locator("#plot-time")).to_have_value("10")
    assert rows.all_text_contents() == scores
    page.screenshot(path=str(output / "06-evaluation-desktop.png"), full_page=True)
    with page.expect_download() as downloaded:
        page.locator("#export-scores").click()
    report = json.loads(downloaded.value.path().read_text())
    assert report["engine"]["name"] == "evo" and report["engine"]["version"]
    assert report["settings"]["alignment"] == "none"
    assert report["settings"]["rpeMode"] == "time" and report["settings"]["rpeDeltaMs"] == 500
    assert report["results"][1]["gtCovered"] == 15
    with page.expect_download() as downloaded:
        page.locator("#export-points").click()
    with downloaded.value.path().open() as f:
        points = list(csv.DictReader(f))
    assert len(points) == 30
    assert points[0]["timestamp_s"] == "1700000000.000000001"
    assert "drift,2.txt" in points[-1]["run_label"]
    assert abs(float(points[-1]["rpe_m"]) - 0.1) < 1e-10
    assert len(fixture.evaluations()) == evaluation_count, "地図操作や保存で再評価された"

    # 時間基準とevo標準のフレーム基準を切り替え、時間に戻したときの値と結果も確認する。
    mode = page.locator("#rpe-mode")
    rpe_cell = rows.last.locator("td").nth(2)
    # 450 ms の1組も許容幅に入るため、500 ms の5組と合計してRMSEを算出。
    expect(rpe_cell).to_have_text("0.0984")
    mode.select_option("frames")
    page.locator("#rpe-interval").fill("5")
    expect(rpe_cell).to_have_text("0.0500")
    expect(progress).to_be_hidden()
    assert fixture.evaluations()[-1]["settings"]["rpeDelta"] == 5
    mode.select_option("time")
    expect(page.locator("#rpe-delta")).to_have_value("500")
    expect(rpe_cell).to_have_text("0.0984")
    expect(progress).to_be_hidden()

    with page.expect_response("**/api/evaluate") as response:
        estimates.set_input_files(tum("other.txt", epoch=1700000100))
    assert response.value.status == 400
    expect(page.locator("#evaluation-errors")).to_contain_text("対応する時刻がありません")
    expect(rows).to_have_count(2)
    page.locator("#nav-playback").click()
    expect(page.locator("#tab-h264")).to_have_attribute("aria-selected", "true")
    page.locator("#nav-evaluation").click()
    expect(rows).to_have_count(2)
    # 実際の評価結果を保留してから全解除し、遅れて届く結果が画面に戻らないことを確認。
    pending = []
    page.route("**/api/evaluate", lambda route: pending.append(route), times=1)
    with page.expect_request("**/api/evaluate"):
        estimates.set_input_files(tum("late.txt"))
    expect(progress).to_be_visible()
    expect(page.locator("#export-scores")).to_be_disabled()
    expect(page.locator("#export-points")).to_be_disabled()
    route = pending.pop()
    late = route.fetch()
    assert late.ok
    page.locator("#clear-files").click()
    route.fulfill(response=late)
    expect(progress).to_be_hidden()
    for kind in ("gt", "estimate", "keyframe", "run"):
        expect(page.locator(f"#{kind}-list")).to_be_empty()
    expect(page.locator("#run-results")).to_be_hidden()
    expect(xy).to_be_hidden()
    expect(page.locator("#scores")).to_be_hidden()
    expect(page.locator("#evaluation-errors")).to_be_hidden()
    expect(rows).to_have_count(0)

    # 同じUIからホストの軌跡と過去の実験結果を読み込み、複数の推定軌跡を比較する。
    host = output / "host"
    history = {**fixture.current, "run_id": "archive", "bag_id": "past.db3", "mode": "raw"}
    files = [
        ("assets/trajectory", tum("host gt.txt")),
        ("result/triorb_adapter/captures", tum("first.tum")),
        ("result/triorb_adapter/captures", tum("second.tum", shift=2)),
        ("result/triorb_adapter/keyframes", keyframes),
        ("result/runs", {"name": "benchmark-archive.json",
                         "buffer": json.dumps({"schema_version": 1, "run": history}).encode()}),
    ]
    for directory, file in files:
        path = host / directory / file["name"]
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(file["buffer"])
    select_host_files(page, "gt", "host gt.txt")
    select_host_files(page, "keyframe", "map.tum")
    select_host_files(page, "estimate", "first.tum", "second.tum")
    expect(rows).to_have_count(2)
    expect(progress).to_be_hidden()
    expect(xy).to_be_visible()
    select_host_files(page, "run", "benchmark-archive.json")
    # 配信側に次の /api/status が反映された後も、選択した結果を表示する。
    fixture.current["logs"] = ["Status updated after selecting an archived run."]
    expect(page.locator("#logs")).to_have_text(fixture.current["logs"][0])
    expect(page.locator("#run-description")).to_contain_text("past.db3")
    expect(page.locator("#counter-file")).to_be_disabled()
    page.locator('#run-list [aria-label$="を解除"]').click()
    expect(page.locator("#run-results")).to_be_hidden()
    expect(rows).to_have_count(2)
    expect(xy).to_be_visible()
    assert not any(item["body"] for item in fixture.requests[offset:] if item["path"] != "/api/evaluate")
    assert all(set(body) == {"groundTruth", "estimate", "settings"} for body in fixture.evaluations())


def check_evaluation_storage(page, fixture, output):
    """ホストの新旧の試行と、実験IDを持たない推定軌跡を同じ画面で評価する。"""
    from benchmark.run_results import save_run
    from playwright.sync_api import expect

    page.locator("#clear-files").click()
    host = output / "host"
    current, legacy = "1" * 32, "2" * 32
    estimates = {current: f"runs/{current}/trajectory.txt", legacy: f"poses/{legacy}/trajectory.txt"}
    reports = {current: f"{current}/benchmark-{current}.json", legacy: f"benchmark-{legacy}.json"}
    for i, (rid, name) in enumerate(estimates.items()):
        path = host / "result" / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(tum(path.name, shift=i)["buffer"])
        save_run(host / "result/runs" / reports[rid], {
            "state": "finished", "run_id": rid, "mode": "raw", "bag_id": "test.db3", "rate": 1,
            "logs": [], "streams": [], "pose_log": {"trajectory_file": "result/" + name},
        })

    def history(rid):
        return json.loads((host / "result/runs" / reports[rid]).read_text())["run"]["evaluations"]

    # 選択中のJSONや同名のクライアント軌跡から実験IDを推測しない。
    select_host_files(page, "run", reports[current])
    saved_rows = page.locator("#saved-evaluation-rows tr")
    expect(page.locator("#run-evaluations")).to_be_hidden()
    page.locator("#gt-file").set_input_files(tum("reference.tum"))
    select_host_files(page, "estimate", *estimates.values())
    expect(page.locator("#score-body details.score-storage")).to_have_count(2)
    expect(saved_rows).to_have_count(1)
    expect(saved_rows).to_contain_text("reference.tum")
    page.locator("#estimate-files").set_input_files(tum("trajectory.txt"))
    expect(page.locator("#score-body tr")).to_have_count(3)
    requests = fixture.evaluations()[-3:]
    assert {req["run_id"] for req in requests[:2]} == set(estimates)
    assert "run_id" not in requests[-1]
    for i, rid in enumerate(estimates):
        [saved] = history(rid)
        assert saved["run_id"] == rid and saved["groundTruthName"] == "reference.tum"
        assert abs(saved["summary"]["ate"]["rmse"] - i) < 1e-10
        assert json.loads((host / saved["summary_file"]).read_text()) == saved
        with (host / saved["points_file"]).open() as source:
            rows = list(csv.DictReader(source))
        assert len(rows) == 15 and all(row["run_id"] == rid for row in rows)

    # 手動出力では比較用の連番と永続的な実験IDを区別する。
    with page.expect_download() as downloaded:
        page.locator("#export-scores").click()
    report = json.loads(downloaded.value.path().read_text())
    assert report["plane"] == "xy_yaw"
    links = {str(item["id"]): item["run_id"] for item in report["results"]}
    assert set(links.values()) == {current, legacy, None}
    with page.expect_download() as downloaded:
        page.locator("#export-points").click()
    with downloaded.value.path().open() as source:
        rows = list(csv.DictReader(source))
    assert len(rows) == 45 and all((row["run_id"] or None) == links[row["id"]] for row in rows)

    # 条件を変更しても古い評価を残す。選択後に差し替わった軌跡には保存しない。
    (host / "result" / estimates[legacy]).write_bytes(tum("trajectory.txt", shift=3)["buffer"])
    page.locator("#alignment").select_option("first")
    expect(page.locator("#score-body tr")).to_have_count(3)
    expect(page.locator("#evaluation-warnings")).to_contain_text("一致しません")
    expect(page.locator("#score-body details.score-storage")).to_have_count(1)
    assert [item["settings"]["alignment"] for item in history(current)] == ["none", "first"]
    assert len(history(legacy)) == 1
    page.locator("#clear-files").click()
    select_host_files(page, "run", reports[current])
    expect(saved_rows).to_have_count(2)
    expect(saved_rows.last).to_contain_text("先頭姿勢")
    select_host_files(page, "run", reports[legacy])
    expect(saved_rows).to_have_count(1)
    expect(saved_rows).to_contain_text("1.0000")


def main():
    """一時HTTPサーバーを立て、検証結果と動画を保存する。"""
    import uvicorn
    from playwright.sync_api import sync_playwright

    sys.path.insert(0, str(ROOT / "backend"))
    from benchmark.app import create_app

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / ".artifacts" / "browser-experiments")
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    fixture = ApiFixture()
    host = output / "host"
    app = create_app(assets_dir=host / "assets", runtime=fixture, web_ui_dir=ROOT / "web-ui",
                     result_dir=host / "result")
    server = uvicorn.Server(uvicorn.Config(app, log_level="warning"))
    sock = socket.create_server(("127.0.0.1", 0))
    thread = threading.Thread(target=server.run, kwargs={"sockets": [sock]}, daemon=True)
    thread.start()
    errors = []

    def log_console_error(message):
        if message.type != "error":
            return
        # 時刻の範囲外を確認するテストでは、ブラウザ自身もHTTP 400を出力する。
        if (urlparse(message.location["url"]).path == "/api/evaluate"
                and message.text.startswith("Failed to load resource: the server responded with a status of 400")):
            return
        errors.append(message.text)

    try:
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch(headless=True, args=["--no-sandbox"])
            context = browser.new_context(
                viewport={"width": 1440, "height": 1080},
                record_video_dir=str(output / "video"),
                record_video_size={"width": 1440, "height": 1080},
            )
            page = context.new_page()
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.on("console", log_console_error)
            page.route("**/api/**", fixture.handle)
            try:
                page.goto(f"http://127.0.0.1:{sock.getsockname()[1]}", wait_until="networkidle")
                run_checks(page, fixture, output)
                check_evaluation(page, fixture, output)
                check_evaluation_storage(page, fixture, output)
                assert not errors, errors
            except Exception:
                page.screenshot(path=str(output / "failure.png"), full_page=True)
                raise
            finally:
                (output / "browser-report.json").write_text(json.dumps({
                    "verification": "FastAPI/evo with synthetic TUM data and a playback fixture. ROS was not used.",
                    "console_errors": errors, "play_requests": fixture.play_requests(),
                }, ensure_ascii=False, indent=2))
                video = page.video.path()
                context.close()
                browser.close()
                encoders = subprocess.run(["ffmpeg", "-hide_banner", "-encoders"],
                                          capture_output=True, text=True, check=True).stdout
                encoder = "libx264" if "libx264" in encoders else "h264_nvenc"
                subprocess.run([
                    "ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-i", str(video),
                    "-c:v", encoder, "-pix_fmt", "yuv420p", str(output / "browser-experiments.mp4"),
                ], check=True)
        print(f"Browser checks passed. Screenshots, video and request evidence: {output}")
    finally:
        server.should_exit = True
        thread.join(timeout=3)
        sock.close()


if __name__ == "__main__":
    main()
