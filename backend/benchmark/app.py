"""Same-origin HTTP API and static UI. Run one worker: one ROS player is owned here."""

from __future__ import annotations

import json
import os
import socket
import threading
from contextlib import asynccontextmanager
from ipaddress import ip_address
from pathlib import Path

from fastapi import FastAPI, HTTPException, Query, Request
from fastapi.responses import JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles

from .catalog import BagCatalog, CatalogError
from .counts import CounterImport, slam_counts
from .evaluation import EvaluationRequest, evaluate
from .evaluation_files import EvaluationFiles
from .evaluation_store import save_evaluation
from .pose_topics import pose_topics
from .ros_runtime import IMAGE_TYPE, RosRuntime
from .run_results import export_payload
from .settings import PlayRequest, TOPIC_NAME


ROOT = Path(__file__).resolve().parents[2]


def _host_ip(server: tuple[str, int] | None) -> str | None:
    """Prefer the receiving interface, even on hosts with several addresses."""
    try:
        address = ip_address(server[0]) if server else None
    except ValueError:
        address = None
    if address and not address.is_unspecified and not address.is_loopback:
        return str(address)

    # localhost / SSH 転送では、OS が通常の通信に選ぶ送信元を調べる。
    # UDP ソケットに宛先を設定するだけで、パケットは送信しない。
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
            route.connect(("192.0.2.1", 9))
            return route.getsockname()[0]
    except OSError:
        return str(address) if address and address.is_loopback else None


def create_app(
    assets_dir: Path | None = None, runtime=None, web_ui_dir: Path | None = None,
    *, result_dir: Path = ROOT / "result",
) -> FastAPI:
    assets = assets_dir or Path(os.environ.get("ASSETS_DIR", ROOT / "assets"))
    catalog = BagCatalog(assets)
    files = EvaluationFiles(assets, result_dir)
    report_lock = threading.Lock()  # Serialize evaluations and diagnostic edits to a finished report.
    player = runtime if runtime is not None else RosRuntime(result_dir / "runs")

    @asynccontextmanager
    async def lifespan(app):
        yield
        player.close()

    app = FastAPI(title="vslam_image_transport_benchmark", lifespan=lifespan)
    app.state.catalog = catalog
    app.state.player = player

    @app.get("/api/health")
    def health():
        available, error = player.availability()
        return {"status": "ok", "ros_available": available, "ros_error": error}

    @app.get("/api/bags")
    def bags():
        available, error = player.availability()
        return {"bags": catalog.list_bags(), "ros_available": available, "ros_error": error}

    @app.get("/api/status")
    def status(request: Request):
        return {**player.status(), "host_ip": _host_ip(request.scope.get("server"))}

    @app.get("/api/pose-topics")
    def published_poses():
        try:
            return {"topics": pose_topics(), "error": None}
        except Exception as exc:
            # Direct entry with an explicit type is still useful before ROS starts.
            return {"topics": [], "error": f"姿勢トピックの候補を取得できません。{exc}"}

    @app.get("/api/evaluation-files/{kind}")
    def evaluation_files(kind: str):
        try:
            return JSONResponse(files.list_files(kind), headers={"Cache-Control": "no-store"})
        except (KeyError, OSError) as exc:
            raise HTTPException(404, "評価ファイルの一覧を取得できません。") from exc

    @app.get("/api/evaluation-files/{kind}/content")
    def evaluation_file(kind: str, name: str):
        try:
            source = files.open_file(kind, name)
        except (KeyError, OSError) as exc:
            raise HTTPException(404, "評価ファイルが見つかりません。一覧を更新してください。") from exc

        def chunks():
            with source:
                while chunk := source.read(256 * 1024):
                    yield chunk

        return StreamingResponse(
            chunks(), media_type="application/json" if kind == "run" else "text/plain",
            headers={"Cache-Control": "no-store", "X-Content-Type-Options": "nosniff"},
        )

    @app.post("/api/evaluate")
    def evaluate_trajectory(request: EvaluationRequest):
        """Return points and summary. Only a verified host trajectory can update a run."""
        try:
            result = evaluate(request)
        except ValueError as exc:
            raise HTTPException(400, str(exc)) from exc
        if request.run_id:
            try:
                with report_lock:
                    saved, history = save_evaluation(files, request, result)
                    if isinstance(player, RosRuntime):
                        player.remember_evaluations(request.run_id, history)
                result["saved"] = saved
            except (OSError, UnicodeError, json.JSONDecodeError):
                result["save_error"] = "実験ファイルを確認できないか、保存先に書き込めません。"
            except ValueError as exc:
                result["save_error"] = str(exc)
        return JSONResponse(result, headers={"Cache-Control": "no-store"})

    def resolve_request(request: PlayRequest):
        """再生と受信設定出力で、同じtopic・型・遅延の検証を通す。"""
        try:
            bag_path, bag = catalog.resolve(request.bag_id)
        except CatalogError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        known = {topic["name"]: topic for topic in bag["topics"]}
        sources, targets, mappings = set(), set(), []
        for mapping in request.mappings:
            if mapping.source not in known:
                raise HTTPException(400, f"bagに存在する画像topicを選択してください: {mapping.source}")
            if not known[mapping.source]["message_count"]:
                raise HTTPException(400, f"画像が記録されていません: {mapping.source}")
            if not TOPIC_NAME.fullmatch(mapping.target):
                raise HTTPException(400, f"配信先は有効な絶対topic名にしてください: {mapping.target}")
            if mapping.target in ("/clock", "/rosout", "/parameter_events"):
                raise HTTPException(400, "ROS標準topicは画像の配信先に指定できません。")
            if mapping.source in sources or mapping.target in targets:
                raise HTTPException(400, "配信元・配信先topicを重複させることはできません。")
            sources.add(mapping.source)
            targets.add(mapping.target)
            mappings.append({"source": mapping.source, "target": mapping.target, "type": known[mapping.source]["type"]})
        if not mappings:
            raise HTTPException(400, "少なくとも1つの画像topicを選択してください。")
        if request.mode != "raw" and any(mapping["type"] != IMAGE_TYPE for mapping in mappings):
            raise HTTPException(400, "遅延・H.264モードではraw sensor_msgs/msg/Imageを選択してください。")
        if request.mode == "delay":
            if set(request.delay.per_topic_delay_ms) - sources:
                raise HTTPException(400, "カメラ別の追加遅延は配信する画像topicだけに指定してください。")
            for source in sources:
                delay = request.delay.delay_ms + request.delay.per_topic_delay_ms.get(source, 0)
                if delay < request.delay.jitter_ms:
                    raise HTTPException(400, "各カメラの基本＋追加遅延は、揺らぎの幅以上にしてください。")
        if request.mode == "h264" and targets.intersection(target + "/ffmpeg" for target in targets):
            raise HTTPException(400, "raw配信先とH.264配信先（配信先/ffmpeg）が重複しています。")
        return bag_path, mappings, known

    @app.post("/api/play")
    def play(request: PlayRequest):
        bag_path, mappings, known = resolve_request(request)
        available, error = player.availability()
        if not available:
            raise HTTPException(503, error or "ROS 2 Jazzy環境で起動してください。")
        try:
            experiment = request.experiment()
            experiment["camera_numbers"] = {
                mapping["source"]: known[mapping["source"]]["camera_number"] for mapping in mappings
            }
            experiment["source_frame_rates"] = {
                mapping["source"]: (known[mapping["source"]].get("recorded_rate_hz") or 20.0) * request.rate
                for mapping in mappings
            }
            experiment["frame_rate_fallback_sources"] = [
                mapping["source"] for mapping in mappings
                if not known[mapping["source"]].get("recorded_rate_hz")
            ]
            experiment["expected_source_frames"] = {
                mapping["source"]: known[mapping["source"]]["message_count"] for mapping in mappings
            }
            return player.start(
                bag_path, request.bag_id, mappings, request.rate, request.publish_clock, experiment
            )
        except RuntimeError as exc:
            raise HTTPException(409, str(exc)) from exc
        except (OSError, ValueError) as exc:
            raise HTTPException(400, str(exc)) from exc

    @app.post("/api/receiver-config")
    def receiver_config(request: PlayRequest):
        """配信開始前に別ホストの受信コマンドを取得する。ROSは不要。"""
        _, mappings, _ = resolve_request(request)
        if request.mode != "h264":
            raise HTTPException(400, "外部受信設定はH.264モードで使用してください。")
        from .transport import receiver_configuration
        return receiver_configuration(mappings, request.h264.dict(), output_shm_kib=request.dds.output_shm_kib)

    @app.post("/api/run-counters")
    def import_counters(request: CounterImport):
        """Attach only explicitly reported subscriber/synchronizer counters to the selected run."""
        try:
            with report_lock:
                return player.attach_counters(request.run_id, slam_counts(request))
        except ValueError as exc:
            raise HTTPException(400, str(exc)) from exc

    @app.get("/api/run-export")
    def run_export():
        """現在または直近の実験条件と観測値をJSONで取得する。"""
        status = player.status(details=True) if isinstance(player, RosRuntime) else player.status()
        if not status.get("run_id"):
            raise HTTPException(404, "実験結果がありません。配信開始後に取得できます。")
        return Response(
            json.dumps(export_payload(status), ensure_ascii=False, indent=2, allow_nan=False),
            media_type="application/json",
            headers={"Content-Disposition": f'attachment; filename="benchmark-{status["run_id"]}.json"'},
        )

    @app.post("/api/stop")
    def stop():
        return player.stop()

    @app.get("/api/preview")
    def preview(topic: str = Query(...)):
        jpeg = player.preview(topic)
        if jpeg is None:
            raise HTTPException(404, "このtopicのプレビュー画像はまだありません。")
        return Response(jpeg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/api/{path:path}")
    def unknown_api(path: str):
        raise HTTPException(404, "APIがありません。")

    ui = web_ui_dir or Path(os.environ.get("WEB_UI_DIR", ROOT / "web-ui"))
    if ui.is_dir():
        app.mount("/", StaticFiles(directory=str(ui), html=True), name="web-ui")
    return app


app = create_app()
