"""実行例: .venv/bin/python -m pytest -q tests/browser_timing.py（PlaywrightとChromiumが必要）。"""

from pathlib import Path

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


def test_timing_ui(tmp_path, make_bag):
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
        item = page.locator
        expect(item("#play")).to_be_enabled()
        expect(item("#timing-fields")).to_be_hidden()
        item("#tab-delay").click()
        expect(item("#jitter-mode")).to_have_value("independent")
        item("#jitter-mode").select_option("common")
        item("#jitter-ms").fill("10")
        item("#timing-enabled").check()
        item("#mapping-panel > summary").click()
        camera1 = item("#mappings .mapping-label input").first
        camera1.uncheck()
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
        item("#timing-period-ms").fill("0")
        item("#play").click()
        assert not runtime.calls
        item("#timing-period-ms").fill("25")
        item("#timing-topic").fill("/clock")
        item("#play").click()
        assert not runtime.calls
        item("#timing-topic").fill("/corrected_odom")
        item("#play").click()
        expect(item("#timing-enabled")).to_be_disabled()
        expect(item("#jitter-mode")).to_be_disabled()
        expect(item("#playback-view #run-results")).to_have_count(0)
        item("#nav-evaluation").click()
        expect(item("#evaluation-view #run-results")).to_be_visible()
        expect(item("#run-heading")).to_have_text("計測中")
        expect(item("#counter-file")).to_be_disabled()
        assert runtime.current["timing"] == dict(enabled=True, topic="/corrected_odom", message_type="odometry",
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
        expect(item("#bandwidth-packets")).to_contain_text("5,000 kbps")
        expect(item("#bandwidth-packets")).to_contain_text("4500.50 kbps")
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
        assert not errors
        browser.close()
