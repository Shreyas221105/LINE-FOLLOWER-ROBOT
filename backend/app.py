"""FastAPI + WebSocket server bridging STM32 BLE/USB serial telemetry to the web dashboard."""

from __future__ import annotations

import asyncio
import json
import os
from contextlib import asynccontextmanager
from dataclasses import asdict
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, PlainTextResponse
from fastapi.staticfiles import StaticFiles

from .config import HARDWARE_SPEC, PARAM_SPECS, settings
from .metrics import RobotStateTracker
from .models import (
    CommandRequest,
    ModeSwitchRequest,
    ParamsUpdateRequest,
    RecordingRequest,
    SerialConfigRequest,
)
from .serial_bridge import RobotBridge, discover_serial_ports


def create_app(start_bridge: bool = True) -> FastAPI:
    tracker = RobotStateTracker()
    bridge = RobotBridge(tracker)
    ws_clients: set[WebSocket] = set()

    async def broadcast_loop() -> None:
        last_sent_wall = 0
        last_seq = -1
        last_conn = ""
        last_pending_sig = ""
        last_path_sig = ""
        while True:
            await asyncio.sleep(0.04)  # 25 Hz max push check
            if not ws_clients:
                continue
            snap = tracker.build_snapshot()
            seq = snap["telemetry"].get("sequence")
            conn = snap["connection"]["state"] + "|" + snap["connection"]["detail"]
            pending_sig = json.dumps(snap["params"]["pending"], sort_keys=True)
            path_info = snap.get("path", {})
            path_sig = f"{path_info.get('version')}:{path_info.get('point_count')}:{path_info.get('obstacle_count')}"
            now = snap["server_wall_ms"]
            # Push on new telemetry packet, state change, path reset/update, pending change, or 250ms heartbeat
            if (
                seq != last_seq
                or conn != last_conn
                or pending_sig != last_pending_sig
                or path_sig != last_path_sig
                or (now - last_sent_wall) >= 250
            ):
                last_seq = seq
                last_conn = conn
                last_pending_sig = pending_sig
                last_path_sig = path_sig
                last_sent_wall = now
                payload = json.dumps(snap)
                stale_clients: list[WebSocket] = []
                for ws in list(ws_clients):
                    try:
                        await ws.send_text(payload)
                    except Exception:
                        stale_clients.append(ws)
                for ws in stale_clients:
                    ws_clients.discard(ws)

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        task: asyncio.Task[None] | None = None
        if start_bridge:
            bridge.start()
            task = asyncio.create_task(broadcast_loop())
        try:
            yield
        finally:
            if task is not None:
                task.cancel()
                try:
                    await task
                except asyncio.CancelledError:
                    pass
            if start_bridge:
                bridge.stop()

    app = FastAPI(title="STM32 Line-Follower Control Station", version="1.0.0", lifespan=lifespan)
    app.state.tracker = tracker
    app.state.bridge = bridge

    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_credentials=False,
        allow_methods=["*"],
        allow_headers=["*"],
    )

    @app.get("/api/health")
    def get_health() -> dict[str, Any]:
        return {
            "status": "ok",
            "source_mode": tracker.source_mode,
            "connection_state": tracker.connection_state,
            "serial_port": tracker.serial_port,
            "port_exists": os.path.exists(tracker.serial_port),
        }

    @app.get("/api/spec")
    def get_spec() -> dict[str, Any]:
        return {
            "hardware": HARDWARE_SPEC,
            "params": {k: asdict(v) for k, v in PARAM_SPECS.items()},
        }

    @app.get("/api/state")
    def get_state() -> dict[str, Any]:
        return tracker.build_snapshot()

    @app.get("/api/ports")
    def get_ports() -> dict[str, Any]:
        return {
            "configured_port": tracker.serial_port,
            "baud_rate": tracker.baud_rate,
            "ports": discover_serial_ports(),
        }

    @app.post("/api/mode")
    def set_mode(req: ModeSwitchRequest) -> dict[str, Any]:
        bridge.switch_source_mode(req.source_mode)
        return tracker.build_snapshot()

    @app.post("/api/serial/config")
    def update_serial_config(req: SerialConfigRequest) -> dict[str, Any]:
        bridge.configure_serial(req.port.strip(), req.baud_rate)
        return tracker.build_snapshot()

    @app.post("/api/command")
    def post_command(req: CommandRequest) -> dict[str, Any]:
        try:
            return bridge.send_command(req.command)
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc

    @app.post("/api/params")
    def post_params(req: ParamsUpdateRequest) -> dict[str, Any]:
        try:
            return bridge.send_params_update(req.values)
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc

    @app.post("/api/params/reset")
    def reset_params() -> dict[str, Any]:
        try:
            return bridge.send_command(":RESET")
        except RuntimeError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc

    @app.get("/api/history")
    def get_history(limit: int = Query(default=1500, ge=1, le=6000)) -> dict[str, Any]:
        pts = list(tracker.history)[-limit:]
        return {"count": len(pts), "samples": pts}

    @app.post("/api/history/clear")
    def clear_history() -> dict[str, Any]:
        tracker.history.clear()
        tracker.add_event("SYSTEM", "INFO", "Telemetry graph history cleared")
        return {"cleared": True}

    @app.get("/api/path")
    def get_path(limit: int = Query(default=8000, ge=1, le=8000)) -> dict[str, Any]:
        pts = list(tracker.path_points)[-limit:]
        obs = list(tracker.obstacle_markers)
        return {
            "version": tracker.path_version,
            "points": pts,
            "obstacles": obs,
            "stats": {
                "point_count": len(tracker.path_points),
                "obstacle_count": len(obs),
                "total_distance_mm": tracker.derived.get("total_distance_mm", 0.0),
                "x_mm_est": tracker.derived.get("x_mm_est", 0.0),
                "y_mm_est": tracker.derived.get("y_mm_est", 0.0),
                "heading_deg_est": tracker.derived.get("heading_deg_est", 0.0),
            },
        }

    @app.post("/api/path/clear")
    def clear_path() -> dict[str, Any]:
        tracker.clear_path(log_event=True)
        return {"cleared": True, "path_version": tracker.path_version}

    @app.post("/api/recording")
    def set_recording(req: RecordingRequest) -> dict[str, Any]:
        if req.enabled and not tracker.recording_active:
            tracker.recorded_samples.clear()
            tracker.recording_active = True
            tracker.recording_started_ms = tracker.now_ms()
            tracker.add_event("SYSTEM", "INFO", "Started telemetry session recording")
        elif not req.enabled and tracker.recording_active:
            tracker.recording_active = False
            tracker.add_event(
                "SYSTEM",
                "INFO",
                f"Stopped telemetry recording ({len(tracker.recorded_samples)} samples captured)",
            )
        return {
            "active": tracker.recording_active,
            "started_ms": tracker.recording_started_ms,
            "recorded_count": len(tracker.recorded_samples),
        }

    @app.get("/api/events")
    def get_events(limit: int = Query(default=300, ge=1, le=2000)) -> dict[str, Any]:
        evs = list(tracker.events)[-limit:]
        return {"count": len(evs), "events": evs}

    @app.post("/api/events/clear")
    def clear_events() -> dict[str, Any]:
        tracker.events.clear()
        return {"cleared": True}

    @app.get("/api/export/telemetry.csv")
    def export_telemetry_csv(recorded: bool = Query(default=False)) -> PlainTextResponse:
        csv_body = tracker.export_telemetry_csv(recorded_only=recorded)
        return PlainTextResponse(
            content=csv_body,
            media_type="text/csv",
            headers={"Content-Disposition": 'attachment; filename="robot_telemetry.csv"'},
        )

    @app.get("/api/export/events.csv")
    def export_events_csv() -> PlainTextResponse:
        csv_body = tracker.export_events_csv()
        return PlainTextResponse(
            content=csv_body,
            media_type="text/csv",
            headers={"Content-Disposition": 'attachment; filename="robot_events.csv"'},
        )

    @app.get("/api/export/path.csv")
    def export_path_csv() -> PlainTextResponse:
        csv_body = tracker.export_path_csv()
        return PlainTextResponse(
            content=csv_body,
            media_type="text/csv",
            headers={"Content-Disposition": 'attachment; filename="robot_path.csv"'},
        )

    @app.websocket("/ws")
    async def websocket_endpoint(websocket: WebSocket) -> None:
        await websocket.accept()
        ws_clients.add(websocket)
        try:
            init_msg = {
                "type": "init",
                "hardware": HARDWARE_SPEC,
                "params": {k: asdict(v) for k, v in PARAM_SPECS.items()},
                "snapshot": tracker.build_snapshot(),
                "history": list(tracker.history)[-600:],
                "events": list(tracker.events)[-150:],
                "path_version": tracker.path_version,
                "path_points": list(tracker.path_points),
                "path_obstacles": list(tracker.obstacle_markers),
            }
            await websocket.send_text(json.dumps(init_msg))

            while True:
                raw = await websocket.receive_text()
                try:
                    msg = json.loads(raw)
                except json.JSONDecodeError:
                    await websocket.send_text(json.dumps({"type": "cmd_ack", "ok": False, "error": "invalid_json"}))
                    continue

                action = msg.get("action")
                req_id = msg.get("id")
                try:
                    if action == "command":
                        res = bridge.send_command(str(msg.get("command", "")))
                        await websocket.send_text(
                            json.dumps({"type": "cmd_ack", "id": req_id, "ok": True, "result": res})
                        )
                    elif action == "params":
                        parsed = ParamsUpdateRequest(values=msg.get("values") or {})
                        res = bridge.send_params_update(parsed.values)
                        await websocket.send_text(
                            json.dumps({"type": "cmd_ack", "id": req_id, "ok": True, "result": res})
                        )
                    elif action == "ping":
                        await websocket.send_text(json.dumps({"type": "pong", "id": req_id}))
                    else:
                        await websocket.send_text(
                            json.dumps({"type": "cmd_ack", "id": req_id, "ok": False, "error": "unknown_action"})
                        )
                except Exception as exc:
                    await websocket.send_text(
                        json.dumps({"type": "cmd_ack", "id": req_id, "ok": False, "error": str(exc)})
                    )
        except WebSocketDisconnect:
            ws_clients.discard(websocket)
        except Exception:
            ws_clients.discard(websocket)

    dist_dir = Path(__file__).resolve().parent.parent / "frontend" / "dist"
    if dist_dir.is_dir():
        @app.get("/")
        def serve_index() -> FileResponse:
            return FileResponse(
                dist_dir / "index.html",
                headers={"Cache-Control": "no-store"},
            )

        app.mount("/", StaticFiles(directory=str(dist_dir), html=True), name="frontend")

    return app


app = create_app(start_bridge=True)
