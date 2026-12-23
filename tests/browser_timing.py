"""実行例: .venv/bin/python -m pytest -q tests/browser_timing.py（PlaywrightとChromiumが必要）。"""

from contextlib import contextmanager
import json
from pathlib import Path
import sqlite3

from fastapi.testclient import TestClient
from playwright.sync_api import expect, sync_playwright

from benchmark.app import create_app
from benchmark.counts import frame_counts
from benchmark.run_results import save_run
from benchmark.timing import TimingTrace
from browser_experiments import select_host_files
from test_experiment_api import ExperimentRuntime


class MeasuredRuntime(ExperimentRuntime):
    """配信のみ代替し、試行の条件検証・時刻集計・診断取込には実際のAPIを使う。"""

    def __init__(self, root):
        super().__init__()
        self.root = root

    def start(self, *args):
        run = super().start(*args)
        run["run_id"] = f"run-{len(self.calls)}"
        for stream in run["streams"]:
            stream.update(received_frames=1, expected_frames=run["expected_source_frames"][stream["source"]])
        if run["timing"]["enabled"]:
            trace = TimingTrace(run["timing"])
            trace.image(100, 0, fallback=True)
            trace.image(200, 50_000_000)
            trace.pose(100, 20_000_000)
            trace.pose(200, 70_000_000)
            run["timing_metrics"] = trace.snapshot()
        if run["mode"] == "h264" and run["h264"]["bandwidth_kbps"]:
            packet_counts = {"received_frames": 3, "published_frames": 2, "dropped_frames": 1}
            run["transport"] = {
                "bandwidth": {**packet_counts, "bandwidth_kbps": run["h264"]["bandwidth_kbps"],
                              "queued_frames": 0, "output_bytes": 1024, "dropped_bytes": 200,
                              "payload_kbps": 4500.5, "buffer_limit_drops": 1,
                              "buffer_bytes": 0, "peak_buffer_bytes": 512,
                              "duration_mean_ms": 10, "duration_p95_ms": 12, "duration_max_ms": 13},
                "streams": [{**run["streams"][0], "bandwidth": {**packet_counts, "received_frames": 2,
                                                                "published_frames": 1}}],
            }
        run["frame_counts"] = frame_counts(run)
        return run

    def stop(self):
        run = super().stop()
        run["result_file"] = f"result/runs/benchmark-{run['run_id']}.json"
        save_run(self.root / run["result_file"], run)
        return run

    def attach_counters(self, run_id, counters):
        assert run_id == self.current["run_id"]
        self.current["slam_counts"] = counters
        save_run(self.root / self.current["result_file"], self.current)
        return self.current


@contextmanager
def measured_page(tmp_path, make_bag):
    make_bag(tmp_path / "a.db3")
    make_bag(tmp_path / "b.db3")
    runtime = MeasuredRuntime(tmp_path)
    app = create_app(tmp_path, runtime, result_dir=tmp_path / "result")
    with TestClient(app) as client, sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page(viewport={"width": 1440, "height": 1080})
        errors = []
        page.on("pageerror", lambda error: errors.append(str(error)))

        def serve(route):
            req = route.request
            response = client.request(req.method, req.url,
                                      content=req.post_data_buffer, headers=req.headers)
            route.fulfill(status=response.status_code, headers=dict(response.headers), body=response.content)

        page.route("**/*", serve)
        page.goto("http://benchmark.test/")
        expect(page.locator("#play")).to_be_enabled()
        yield page, runtime, client
        assert not errors
        browser.close()


def test_pose_ui(tmp_path, make_bag, monkeypatch):
    def topics():
        return [
            dict(name="/loc", message_type="pose_covariance", type="geometry_msgs/msg/PoseWithCovarianceStamped"),
            dict(name="/loc", message_type="transform", type="geometry_msgs/msg/TransformStamped",
                 publisher_count=2),
        ]

    monkeypatch.setattr("benchmark.app.pose_topics", topics)
    with measured_page(tmp_path, make_bag) as (page, runtime, _):
        item = page.locator
        mode = item("#initial-pose-mode")
        timeout = item("#initial-pose-timeout-sec")
        save = item("#save-poses")
        topic = item("#timing-topic")
        msg_type = item("#timing-message-type")
        expect(mode).to_have_value("off")
        expect(timeout).to_be_hidden()
        expect(save).not_to_be_checked()
        expect(topic).to_be_hidden()
        expect(item("#pose-guidance")).to_be_hidden()
        # 初期定位待ちだけで姿勢を購読する。候補は同名でも型ごとに選べる。
        mode.select_option("once")
        expect(item("#pose-current")).to_be_visible()
        expect(item("#pose-current-topic")).to_have_text("/public_pose · 自動判別")
        expect(item("#pose-current-source")).to_contain_text("/camera1/image")
        expect(item("#pose-topic-example")).to_be_visible()
        expect(item("#stamp-help")).to_contain_text("header.stamp")
        item("#pose-guidance summary").click()
        expect(item("#pose-guidance details p").first).to_be_visible()
        expect(item("#pose-guidance details")).to_contain_text("配信ホスト")
        item("#pose-guidance summary").click()
        expect(timeout).to_have_value("90")
        expect(msg_type).to_have_value("auto")
        expect(item("#timing-tail-ms")).to_be_hidden()
        expect(item("#timing-period-ms")).to_be_disabled()
        timeout.fill("0")
        item("#play").click()
        assert not runtime.calls
        timeout.fill("2.5")
        expect(item("#timing-fields")).to_be_hidden()
        save.check()
        expect(item("#pose-current")).to_be_hidden()
        item("#pose-topics-button").click()
        choices = item("#pose-topic-choices button")
        expect(choices).to_have_count(2)
        expect(choices.first.locator(".pose-warning")).to_have_count(0)
        expect(choices.last.locator(".pose-warning")).to_contain_text("同じ型の配信元が2件")
        choices.first.click()
        expect(topic).to_have_value("/loc")
        expect(msg_type).to_have_value("pose_covariance")
        item("#pose-topics-button").click()
        choices.last.click()
        expect(msg_type).to_have_value("transform")
        save.uncheck()
        expect(item("#timing-fields")).to_be_hidden()
        expect(item("#pose-current-topic")).to_have_text("/loc · geometry_msgs/msg/TransformStamped")
        expect(item("#pose-topic-example")).to_be_hidden()
        item("#play").click()
        expect(mode).to_be_disabled()
        assert runtime.current["initial_pose"] == dict(mode="once", timeout_sec=2.5)
        assert not runtime.current["timing"]["enabled"] and not runtime.current["timing"]["save_poses"]
        assert runtime.current["timing"]["message_type"] == "transform"
        runtime.current["initial_pose_metrics"] = dict(state="waiting", sent_groups=1, wait_ms=1250)
        page.reload()
        expect(item("#playback-state")).to_contain_text("初回姿勢を待機中")
        expect(item("#timing-fields")).to_be_hidden()
        expect(item("#pose-status")).to_contain_text("1.250 秒")
        expect(save).to_be_disabled()
        expect(item("#stop")).to_be_enabled()
        runtime.current["initial_pose_metrics"]["state"] = "timeout"
        runtime.current["pose_log"] = dict(received=0)
        expect(item("#pose-status")).to_contain_text("姿勢の受信は0件")
        expect(item("#pose-status")).to_contain_text("再送していません")
        runtime.current["pose_log"]["received"] = 3
        expect(item("#pose-status")).to_contain_text("姿勢を3件受信")
        runtime.current["initial_pose_metrics"]["state"] = "stopped"
        item("#stop").click()
        expect(item("#pose-status")).to_contain_text("待機を停止")
        # 保存だけでも計時に依存せず、非表示の無効な設定を送らない。
        timeout.fill("0")
        mode.select_option("off")
        save.check()
        expect(topic).to_be_visible()
        fields = [save, topic, msg_type, item("#timing-reference-source"), item("#timing-enabled")]
        for upper, lower in zip(fields, fields[1:]):
            top, bottom = upper.bounding_box(), lower.bounding_box()
            assert top["y"] + top["height"] <= bottom["y"]
        item("#timing-tail-ms").fill("200")
        item("#timing-enabled").check()
        item("#timing-period-ms").fill("0")
        item("#timing-enabled").uncheck()
        topic.fill("/camera1/image")
        item("#play").click()
        assert len(runtime.calls) == 1
        topic.fill("/result")
        msg_type.select_option("auto")
        item("#play").click()
        expect(save).to_be_disabled()
        timing = runtime.current["timing"]
        assert timing["save_poses"] and not timing["enabled"]
        assert timing["tail_ms"] == 200 and timing["topic"] == "/result"
        assert timing["message_type"] == "auto"
        timing.update(requested_message_type="auto", message_type="odometry")
        run_id = "1" * 32
        runtime.current["run_id"] = run_id
        directory = f"result/poses/{run_id}"
        runtime.current["pose_log"] = dict(directory=directory, saved=12, received=15,
                                           trajectory_file=f"{directory}/trajectory.txt")
        (tmp_path / directory).mkdir(parents=True)
        (tmp_path / directory / "trajectory.txt").write_text("".join(
            f"{i}.000000000 {i} 0 0 0 0 0 1\n" for i in range(1, 13)))
        page.reload()
        expect(item("#pose-status")).to_contain_text("nav_msgs/msg/Odometry")
        expect(item("#pose-status")).to_contain_text("本計測のTUM 12 件")
        expect(msg_type).to_have_value("auto")
        item("#stop").click()
        item("#nav-evaluation").click()
        select_host_files(page, "run", f"benchmark-{run_id}.json")
        expect(item("#run-pose-status")).to_contain_text(f"{directory}/trajectory.txt")
        select_host_files(page, "estimate", f"poses/{run_id}/trajectory.txt")
        expect(item("#estimate-list")).to_contain_text("12 点")
        expect(item("#timing-metrics")).to_be_hidden()
        item("#clear-files").click()
        item("#nav-playback").click()
        # 待機・保存・計時は共通の姿勢入力欄を使い、モードとbagごとに記憶する。
        mode.select_option("repeat")
        expect(item("#initial-pose-help")).to_contain_text("1秒")
        timeout.fill("60")
        mode.select_option("advance")
        expect(item("#initial-pose-help")).to_contain_text("2秒")
        item("#timing-enabled").check()
        item("#timing-period-ms").fill("20")
        item("#tab-delay").click()
        expect(mode).to_have_value("off")
        expect(save).not_to_be_checked()
        item("#tab-raw").click()
        page.reload()
        expect(mode).to_have_value("advance")
        expect(timeout).to_have_value("60")
        expect(topic).to_have_value("/result")
        expect(save).to_be_checked()
        expect(item("#timing-enabled")).to_be_checked()
        page.set_viewport_size({"width": 390, "height": 844})
        item("#pose-topics-button").click()
        expect(choices).to_have_count(2)
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        item(".playback-settings").screenshot(path=tmp_path / "pose-mobile.png")
        item("#play").click()
        expect(item("#stop")).to_be_enabled()
        assert runtime.current["initial_pose"] == dict(mode="advance", timeout_sec=60)
        assert runtime.current["timing"]["enabled"] and runtime.current["timing"]["save_poses"]
        runtime.current["initial_pose_metrics"] = dict(state="ready", sent_groups=2, wait_ms=2200, skipped_frames=35)
        expect(item("#pose-status")).to_contain_text("スキップ 35 枚")
        item("#nav-evaluation").click()
        expect(item("#timing-highlights")).to_contain_text("本計測の初回姿勢まで")
        expect(item("#run-pose-status")).to_contain_text("初回姿勢を受信")


def test_keyframe_mode_ui(tmp_path, make_bag):
    def four_camera_bag(path):
        with sqlite3.connect(make_bag(path)) as db:
            for i in (4, 5):
                db.execute("INSERT INTO topics VALUES (?, ?, 'sensor_msgs/msg/Image', 'cdr')",
                           (i, f"/camera{i - 1}/image"))
                db.execute("INSERT INTO messages VALUES (?, ?, 1000000000, ?)", (i + 1, i, b"fixture"))

    with measured_page(tmp_path, four_camera_bag) as (page, runtime, _):
        item = page.locator
        mode = item("#h264-keyframe-mode")
        preview = item("#keyframe-preview")
        positions = item("#keyframe-positions dd")
        expect(mode).to_be_hidden()
        item("#tab-h264").click()
        expect(mode).to_have_value("aligned")
        expect(preview).to_be_hidden()
        mode.select_option("staggered")
        expect(positions).to_have_text(["0, 20, 40 …", "0, 5, 25 …", "0, 10, 30 …", "0, 15, 35 …"])
        item("#mode-panel-h264").screenshot(path=tmp_path / "keyframes.png")
        item("#h264-gop").fill("3")
        expect(item("#keyframe-overlap")).to_be_visible()
        item('[data-gop="1"]').click()
        expect(preview).to_be_hidden()
        expect(item("#keyframe-mode-help")).to_contain_text("全画像")
        item('[data-gop="20"]').click()
        expect(item("#keyframe-overlap")).to_be_hidden()
        item("#mapping-panel > summary").click()
        cameras = item("#mappings .mapping-label input")
        cameras.first.uncheck()
        expect(item("#keyframe-positions dt")).to_have_text(["camera2", "camera3", "camera4"])
        expect(positions).to_have_text(["0, 20, 40 …", "0, 6, 26 …", "0, 13, 33 …"])
        for i in (1, 2):
            cameras.nth(i).uncheck()
        expect(preview).to_be_hidden()
        expect(item("#keyframe-mode-help")).to_contain_text("複数のカメラ")
        item("#reset-mappings").click()
        expect(positions).to_have_count(4)
        item("#bag-select").select_option("b.db3")
        item("#tab-h264").click()
        expect(mode).to_have_value("aligned")
        item("#bag-select").select_option("a.db3")
        page.reload()
        expect(mode).to_have_value("staggered")
        page.set_viewport_size({"width": 320, "height": 840})
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        item("#play").click()
        expect(mode).to_be_disabled()
        assert runtime.current["h264"]["keyframe_mode"] == "staggered"
        # APIから別順で開始した場合、試行中だけリクエスト順の配置を表示する。
        runtime.current["streams"].reverse()
        expect(item("#keyframe-positions dt")).to_have_text(["camera4", "camera3", "camera2", "camera1"])
        runtime.current["transport"] = {"streams": [
            dict(**s, keyframe_offset=i * 5, sender={"keyframes": 2})
            for i, s in enumerate(runtime.current["streams"])
        ]}
        item("#stop").click()
        expect(item("#keyframe-positions dt")).to_have_text(["camera1", "camera2", "camera3", "camera4"])
        mode.select_option("aligned")
        item("#nav-evaluation").click()
        select_host_files(page, "run", Path(runtime.current["result_file"]).name)
        expect(item("#run-description")).to_contain_text("キーフレーム配置 均等に分散")
        item("#transport-details summary").click()
        expect(item("#transport-metrics")).to_contain_text("Iフレームの位相 15フレーム")
        # 旧形式の結果は既定の同時配置として読み込む。
        legacy = json.loads((tmp_path / runtime.current["result_file"]).read_text())
        del legacy["run"]["h264"]["keyframe_mode"]
        del legacy["run"]["transport"]
        item("#run-file").set_input_files({
            "name": "old.json", "mimeType": "application/json", "buffer": json.dumps(legacy).encode(),
        })
        expect(item("#run-description")).to_contain_text("キーフレーム配置 同時")
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        legacy["run"].update(mode="delay", delay=dict(delay_ms=0, dispatch_mode="immediate"))
        item("#run-file").set_input_files({
            "name": "relay.json", "mimeType": "application/json", "buffer": json.dumps(legacy).encode(),
        })
        expect(item("#run-description")).to_contain_text("即時中継")


def test_queue_policy_ui(tmp_path, make_bag):
    with measured_page(tmp_path, make_bag) as (page, runtime, _):
        item = page.locator
        policy = item("#h264-queue-policy")
        wait = item("#h264-max-wait-ms")
        sync = item("#h264-sync-cameras")
        bandwidth = item("#h264-bandwidth")
        item("#tab-h264").click()
        expect(policy).to_be_hidden()
        bandwidth.fill("1000")
        expect(policy).to_have_value("fifo")
        expect(wait).to_be_hidden()
        expect(sync).to_be_hidden()
        expect(item("#dds-selection-help")).to_be_hidden()
        item("#h264-keyframe-mode").select_option("staggered")
        policy.select_option("deadline")
        expect(item("#dds-selection-help")).to_be_visible()
        expect(wait).to_have_value("200")
        expect(sync).to_be_checked()
        item("#initial-pose-mode").select_option("once")
        expect(item("#h264-preparation-help")).to_be_visible()
        item("#initial-pose-mode").select_option("off")
        expect(item("#h264-preparation-help")).to_be_hidden()
        for invalid in ("0", "30001", "0.5", ""):
            wait.fill(invalid)
            item("#play").click()
            assert not runtime.calls
        wait.fill("150")
        sync.uncheck()
        page.reload()
        expect(policy).to_have_value("deadline")
        expect(wait).to_have_value("150")
        expect(sync).not_to_be_checked()
        item("#mapping-panel > summary").click()
        camera = item("#mappings .mapping-label input").first
        camera.uncheck()
        expect(sync).to_be_hidden()
        camera.check()
        sync.check()
        item("#dds-statistics").check()
        page.set_viewport_size({"width": 320, "height": 820})
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        item("#play").click()
        for field in (policy, wait, sync):
            expect(field).to_be_disabled()
        expect(item("#stop")).to_be_enabled()
        h264 = runtime.current["h264"]
        assert h264["queue_policy"] == "deadline" and h264["max_wait_ms"] == 150
        assert h264["sync_cameras"] and h264["keyframe_mode"] == "staggered"
        runtime.current["dds_history"] = dict(state="closed", streams=[])
        runtime.current["transport"]["selection"] = dict(
            sync_cameras=True, received_frames=8, published_frames=6, dropped_frames=2,
            queued_frames=0, expired_frames=2, published_groups=3, dropped_groups=1, duration_p95_ms=145.67)
        runtime.current["transport"]["streams"][0]["selection"] = dict(
            received_frames=4, published_frames=3, dropped_frames=1, expired_frames=1)
        item("#stop").click()
        expect(policy).to_be_enabled()
        saved = Path(runtime.current["result_file"]).name
        # 非表示の待ち時間の無効値は「最新画像を優先」の配信を妨げない。
        wait.fill("0")
        policy.select_option("latest")
        expect(wait).to_be_hidden()
        sync.uncheck()
        item("#play").click()
        expect(item("#stop")).to_be_enabled()
        assert runtime.current["h264"]["queue_policy"] == "latest"
        assert not runtime.current["h264"]["sync_cameras"]
        item("#nav-evaluation").click()
        expect(item("#run-description")).to_contain_text("最新画像を優先 · カメラ別")
        select_host_files(page, "run", saved)
        expect(item("#run-description")).to_contain_text("圧縮前の待ち時間上限 150 ms · 同期組単位")
        expect(item("#selection-frames")).to_contain_text("同期成立後の破棄（組） 1")
        expect(item("#selection-frames")).to_contain_text("145.67 ms")
        expect(item("#selection-drops")).to_contain_text("期限超過 2枚")
        expect(item("#dds-metrics")).to_contain_text("圧縮前に間引いた画像")
        item("#transport-details summary").click()
        expect(item("#transport-metrics")).to_contain_text("圧縮前の画像選別")
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        item("#nav-playback").click()
        item("#stop").click()
        bandwidth.fill("0")
        expect(item("#dds-selection-help")).to_be_hidden()
        expect(policy).to_be_hidden()
        item("#play").click()
        expect(item("#stop")).to_be_enabled()
        assert runtime.current["h264"]["queue_policy"] == "fifo"


def test_timing_ui(tmp_path, make_bag):
    with measured_page(tmp_path, make_bag) as (page, runtime, client):
        item = page.locator
        expect(item("#timing-fields")).to_be_hidden()
        item("#tab-delay").click()
        expect(item("#jitter-mode")).to_have_value("independent")
        item("#jitter-mode").select_option("common")
        item("#jitter-ms").fill("10")
        item("#timing-enabled").check()
        expect(item("#timing-fields")).to_be_hidden()
        expect(item("#timing-parameters")).to_be_visible()
        expect(item("#pose-current")).to_be_visible()
        expect(item("#timing-help")).to_contain_text("往復の通信時間")
        item("#mapping-panel > summary").click()
        camera1 = item("#mappings .mapping-label input").first
        camera1.uncheck()
        expect(item("#pose-current-source")).to_have_text("camera2 · /camera2/image")
        item("#save-poses").check()
        expect(item("#timing-reference-source option")).to_have_text([
            "選択中の先頭カメラ（camera2）", "camera2 · /camera2/image",
        ])
        expect(item("#per-topic-delays strong")).to_have_text("camera2")
        item("#per-topic-delays input").fill("35")
        camera1.check()
        item("#mapping-panel > summary").click()
        item("#timing-reference-source").select_option("/camera2/image")
        item("#timing-message-type").select_option("odometry")
        item("#timing-topic").fill("/corrected_odom")
        item("#save-poses").uncheck()
        expect(item("#timing-fields")).to_be_hidden()
        expect(item("#pose-current-topic")).to_have_text("/corrected_odom · nav_msgs/msg/Odometry")
        expect(item("#pose-current-source")).to_have_text("camera2 · /camera2/image")
        item("#timing-period-ms").fill("25")
        item("#timing-threshold-ms").fill("30")
        item("#timing-tail-ms").fill("300")
        item("#tab-h264").click()
        expect(item("#timing-enabled")).not_to_be_checked()
        item("#timing-enabled").check()
        expect(item("#timing-topic")).to_have_value("/public_pose")
        item("#timing-period-ms").fill("0")
        item("#timing-enabled").uncheck()
        expect(item("#timing-fields")).to_be_hidden()
        expect(item("#timing-period-ms")).to_be_disabled()
        item("#h264-bandwidth").fill("5000")
        item("#h264-buffer-mb").fill("50")
        item("#bag-select").select_option("b.db3")
        item("#tab-h264").click()
        expect(item("#h264-bandwidth")).to_have_value("0")
        expect(item("#h264-buffer-field")).to_be_hidden()
        item("#bag-select").select_option("a.db3")
        item("#tab-delay").click()
        page.reload()
        expect(item("#jitter-mode")).to_have_value("common")
        expect(item("#timing-reference-source")).to_have_value("/camera2/image")
        expect(item("#timing-fields")).to_be_hidden()
        item("#timing-period-ms").fill("0")
        item("#play").click()
        assert not runtime.calls
        item("#timing-period-ms").fill("25")
        item("#save-poses").check()
        item("#timing-topic").fill("/clock")
        item("#save-poses").uncheck()
        item("#play").click()
        assert not runtime.calls
        expect(item("#action-error")).to_contain_text("「姿勢ログを保存」をオン")
        item("#save-poses").check()
        item("#timing-topic").fill("/corrected_odom")
        item("#save-poses").uncheck()
        item("#play").click()
        expect(item("#timing-enabled")).to_be_disabled()
        expect(item("#jitter-mode")).to_be_disabled()
        expect(item("#playback-view #run-results")).to_have_count(0)
        item("#nav-evaluation").click()
        expect(item("#evaluation-view #run-results")).to_be_visible()
        expect(item("#run-heading")).to_have_text("計測中")
        expect(item("#counter-file")).to_be_disabled()
        assert runtime.current["timing"] == dict(enabled=True, save_poses=False, topic="/corrected_odom", message_type="odometry",
                                                 reference_source="/camera2/image", period_ms=25,
                                                 threshold_ms=30, tail_ms=300)
        assert runtime.current["delay"]["jitter_mode"] == "common"
        expect(item("#timing-values")).to_contain_text("20.00")
        expect(item("#timing-values tr").last).to_contain_text("50.00")
        expect(item("#timing-highlights")).to_contain_text("50.00 %")
        expect(item("#timing-warning")).to_contain_text("DDS")
        expect(item("#timing-plot")).to_be_visible()
        item("#timing-plot").press("ArrowRight")
        expect(item("#timing-cursor")).to_contain_text("20.00 ms")
        page.reload()
        item("#frame-heading").click()
        expect(item("#frame-rows")).to_contain_text("基準画像")
        item("#nav-playback").click()
        expect(item("#timing-topic")).to_have_value("/corrected_odom")
        expect(item("#timing-threshold-ms")).to_be_disabled()
        item("#stop").click()
        expect(item("#received-count")).to_have_text("2枚")
        item("#delay-ms").fill("200")
        item("#bag-select").select_option("b.db3")
        item("#tab-h264").click()
        item("#nav-evaluation").click()
        expect(item("#run-results")).to_be_hidden()
        expect(item("#run-save-status")).to_have_count(0)
        # 保存名と run_id の片方だけが一致するファイルには、診断値を取り込めない。
        saved = Path(runtime.current["result_file"])
        save_run(tmp_path / saved, {**runtime.current, "run_id": "different"})
        select_host_files(page, "run", saved.name)
        expect(item("#counter-file")).to_be_disabled()
        save_run(tmp_path / saved, runtime.current)
        save_run(tmp_path / saved.with_name("copy.json"), runtime.current)
        select_host_files(page, "run", "copy.json")
        expect(item("#counter-file")).to_be_disabled()
        select_host_files(page, "run", saved.name)
        expect(item("#run-heading")).to_have_text("実験結果")
        expect(item("#run-description")).to_contain_text("a.db3")
        expect(item("#run-description")).to_contain_text("遅延配信 · 100 ms")
        expect(item("#run-description")).to_contain_text("camera2 +35 ms")
        expect(item("#timing-source")).to_contain_text("camera2 · /camera2/image")
        expect(item("#frame-rows .frame-group").last).to_contain_text("camera2 · /camera2/image")
        expect(item("#timing-plot")).to_be_visible()
        expect(item("#counter-file")).to_be_enabled()

        def upload(data):
            item("#counter-file").set_input_files({
                "name": "diagnostics.json", "mimeType": "application/json", "buffer": data.encode(),
            })

        upload("invalid")
        expect(item("#counter-message")).to_contain_text("失敗")
        upload('{"run_id":"wrong","received_images":3}')
        expect(item("#counter-message")).to_contain_text("run_id")
        upload('{"received_images":3,"synced_bundles":1}')
        expect(item("#counter-message")).to_contain_text("反映")
        expect(item("#slam-count-values")).to_contain_text("画像受信（枚） 3")
        expect(item("#export-run")).to_have_count(0)
        exported = client.get("/api/run-export").json()["run"]
        assert exported["slam_counts"]["synced_bundles"] == 1
        assert exported["slam_counts"]["processed_bundles"] is None
        item("#run-results").screenshot(path=tmp_path / "timing.png")
        page.set_viewport_size({"width": 390, "height": 844})
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        item("#run-results").screenshot(path=tmp_path / "timing-mobile.png")
        item("#nav-playback").click()
        item("#bag-select").select_option("a.db3")
        expect(item("#delay-ms")).to_have_value("200")
        item("#tab-h264").click()
        expect(item("#h264-bandwidth")).to_have_value("5000")
        expect(item("#h264-buffer-mb")).to_have_value("50")
        item("#h264-bandwidth").fill("1000001")
        item("#play").click()
        assert len(runtime.calls) == 1
        item("#h264-bandwidth").fill("5000")
        item("#h264-buffer-mb").fill("15")
        item("#play").click()
        assert len(runtime.calls) == 1
        item("#h264-buffer-mb").fill("50")
        item("#play").click()
        expect(item("#h264-buffer-mb")).to_be_disabled()
        expect(item("#timing-enabled")).to_be_disabled()
        assert not runtime.current["timing"]["enabled"]
        # 別の配信を開始しても、過去のファイルは明示的に解除するまで表示し続ける。
        with page.expect_response("**/api/status"):
            item("#nav-evaluation").click()
        expect(item("#run-list")).to_contain_text(saved.name)
        expect(item("#run-heading")).to_have_text("実験結果")
        expect(item("#run-description")).to_contain_text("遅延配信 · 100 ms")
        expect(item("#counter-file")).to_be_disabled()
        item("#clear-files").click()
        expect(item("#run-heading")).to_have_text("計測中")
        expect(item("#run-description")).to_contain_text("配信ホストで復号 · 合計上限 5,000 kbps")
        expect(item("#bandwidth-packets")).to_contain_text("5,000 kbps")
        expect(item("#bandwidth-packets")).to_contain_text("H.264平均送出レート 4500.50 kbps")
        expect(item("#bandwidth-wait")).to_contain_text("帯域制限ノード内の滞留時間")
        expect(item("#bandwidth-wait")).to_contain_text("実回線の通信時間")
        expect(item("#bandwidth-loss")).to_contain_text("バッファ超過 1枚")
        expect(item("#bandwidth-packets")).to_contain_text("破棄 1")
        expect(item("#timing-metrics")).to_be_hidden()
        expect(item("#counter-message")).to_be_hidden()
        assert runtime.current["h264"]["max_buffer_mb"] == 50
        item("#nav-playback").click()
        item("#stop").click()
        item("#tab-delay").click()
        item("#nav-evaluation").click()
        expect(item("#run-results")).to_be_hidden()
        select_host_files(page, "run", Path(runtime.current["result_file"]).name)
        expect(item("#counter-file")).to_be_enabled()
        item("#transport-details summary").click()
        expect(item("#transport-metrics .transport-stream > strong")).to_have_text("camera1")
        expect(item("#transport-metrics .stage-label")).to_have_text("帯域制限")
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        item("#run-results").screenshot(path=tmp_path / "bandwidth-mobile.png")
        item("#clear-files").click()
        item("#nav-playback").click()
        item("#tab-h264").click()
        item("#h264-buffer-mb").fill("")
        item("#h264-bandwidth").fill("0")
        item("#play").click()
        expect(item("#stop")).to_be_enabled()
        item("#nav-evaluation").click()
        expect(item("#bandwidth-metrics")).to_be_hidden()
        item("#nav-playback").click()
        item("#stop").click()
        item("#tab-raw").click()
        item("#timing-enabled").check()
        item("#play").click()
        item("#nav-evaluation").click()
        expect(item("#timing-metrics")).to_be_visible()
        assert runtime.current["timing"]["reference_source"] == "/camera1/image"
        runtime.current.update(state="finished", result_save_error="書き込み権限がありません。")
        expect(item("#run-results")).to_be_hidden()
        expect(item("#run-save-error")).to_contain_text(runtime.current["result_save_error"])
        expect(item("#run-save-error")).to_be_visible()
