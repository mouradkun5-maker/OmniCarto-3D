"""FastAPI application factory, WebSocket endpoints, and CLI entrypoint for OmniCarto Studio."""

from __future__ import annotations

import argparse
import asyncio
import json
import os
from contextlib import asynccontextmanager
from pathlib import Path
from typing import AsyncIterator, Optional

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from .config import StudioSettings
from .job_manager import JobManager
from .mock_bridge import MockBridge
from .ros_bridge import LiveRos2Bridge, OfflineBridge, SlamBridgeBase, TelemetryHub
from .routers import configs, jobs, maps, ros, system


def _select_bridge(settings: StudioSettings, hub: TelemetryHub) -> SlamBridgeBase:
    override = (settings.mode_override or "").upper()
    if override == "MOCK":
        print("[OmniCarto Studio] Starting in MOCK mode (synthetic 10 Hz dual-LiDAR simulator).", flush=True)
        return MockBridge(settings, hub)
    if override == "OFFLINE":
        print("[OmniCarto Studio] Starting in OFFLINE mode (requested via --offline / env).", flush=True)
        return OfflineBridge(settings, hub)
    if override == "LIVE_ROS2":
        if LiveRos2Bridge.probe_available():
            print("[OmniCarto Studio] Connected to LIVE_ROS2 omnicarto_node.", flush=True)
            return LiveRos2Bridge(settings, hub)
        print(
            "[OmniCarto Studio] LIVE_ROS2 requested but rclpy or /omnicarto_node/get_state is unavailable; "
            "falling back to OFFLINE mode.",
            flush=True,
        )
        return OfflineBridge(settings, hub)

    # Auto-detect: LIVE_ROS2 if rclpy + omnicarto_node are online, otherwise graceful OFFLINE
    if LiveRos2Bridge.probe_available():
        print("[OmniCarto Studio] Auto-detected LIVE_ROS2 omnicarto_node.", flush=True)
        return LiveRos2Bridge(settings, hub)
    try:
        import rclpy  # type: ignore  # noqa: F401
        reason = "omnicarto_node lifecycle service is not online yet (hot-probe active every 3s)"
    except Exception as ex:
        reason = f"rclpy unavailable in current Python interpreter ({ex})"
    print(f"[OmniCarto Studio] Starting in OFFLINE mode: {reason}.", flush=True)
    return OfflineBridge(settings, hub)


def create_app(settings: Optional[StudioSettings] = None) -> FastAPI:
    cfg = settings or StudioSettings()
    hub = TelemetryHub(cfg)
    job_mgr = JobManager()
    bridge = _select_bridge(cfg, hub)

    @asynccontextmanager
    async def lifespan(app: FastAPI) -> AsyncIterator[None]:
        hub.bind_loop(asyncio.get_running_loop())
        await app.state.bridge.start()

        # Hot-detection loop: automatically upgrades OFFLINE -> LIVE_ROS2 if `omnicarto_node`
        # appears later, and downgrades LIVE_ROS2 -> OFFLINE if `omnicarto_node` disconnects.
        hot_probe_task: Optional[asyncio.Task[None]] = None
        if cfg.mode_override is None:
            async def _hot_probe_loop() -> None:
                while True:
                    await asyncio.sleep(3.0)
                    cur = app.state.bridge
                    if cur.mode == "OFFLINE":
                        online = await asyncio.to_thread(LiveRos2Bridge.probe_available, 0.3)
                        if online:
                            new_bridge = LiveRos2Bridge(cfg, hub)
                            try:
                                await new_bridge.start()
                                app.state.bridge = new_bridge
                            except Exception:
                                await new_bridge.stop()
                    elif isinstance(cur, LiveRos2Bridge):
                        if not cur.is_node_online():
                            await cur.stop()
                            app.state.bridge = OfflineBridge(cfg, hub)

            hot_probe_task = asyncio.create_task(_hot_probe_loop())

        try:
            yield
        finally:
            if hot_probe_task is not None:
                hot_probe_task.cancel()
                try:
                    await hot_probe_task
                except asyncio.CancelledError:
                    pass
            await app.state.bridge.stop()
            await job_mgr.shutdown_all()

    app = FastAPI(
        title="OmniCarto Studio Gateway",
        version=cfg.version,
        description="Web operations, visualization, and debugging gateway for OmniCarto-3D.",
        lifespan=lifespan,
    )

    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_credentials=True,
        allow_methods=["*"],
        allow_headers=["*"],
    )

    app.state.settings = cfg
    app.state.hub = hub
    app.state.bridge = bridge
    app.state.jobs = job_mgr

    app.include_router(system.router)
    app.include_router(ros.router)
    app.include_router(maps.router)
    app.include_router(configs.router)
    app.include_router(jobs.router)

    @app.websocket("/ws/telemetry")
    async def ws_telemetry(websocket: WebSocket) -> None:
        await websocket.accept()
        client_buf = hub.register_client()
        try:
            while True:
                items = await client_buf.pop_all(timeout=1.0)
                for _channel, payload in items:
                    if isinstance(payload, bytes):
                        await websocket.send_bytes(payload)
                    else:
                        await websocket.send_text(payload)
        except WebSocketDisconnect:
            pass
        except Exception:
            pass
        finally:
            hub.unregister_client(client_buf)

    @app.websocket("/ws/jobs/{job_id}")
    async def ws_job_stream(websocket: WebSocket, job_id: str) -> None:
        await websocket.accept()
        rec = job_mgr.get_job(job_id)
        if rec is None:
            await websocket.send_text(
                json.dumps({"type": "error", "message": f"Job '{job_id}' not found."})
            )
            await websocket.close(code=1008)
            return

        q = job_mgr.subscribe(job_id)
        try:
            # Replay buffered logs and current status immediately
            await websocket.send_text(
                json.dumps({"type": "snapshot", "job": rec.to_detail_dict()}, separators=(",", ":"))
            )
            if rec.status in ("SUCCEEDED", "FAILED", "CANCELLED"):
                return
            while True:
                msg = await q.get()
                await websocket.send_text(msg)
                parsed = json.loads(msg)
                if parsed.get("type") == "done":
                    break
        except WebSocketDisconnect:
            pass
        finally:
            job_mgr.unsubscribe(job_id, q)

    # Single-port production SPA static hosting (`omnicarto_web/backend/static/`)
    static_dir = Path(__file__).resolve().parent.parent / "static"
    if static_dir.is_dir():
        assets_dir = static_dir / "assets"
        if assets_dir.is_dir():
            app.mount("/assets", StaticFiles(directory=str(assets_dir)), name="assets")

        @app.get("/{full_path:path}", include_in_schema=False)
        async def serve_spa(full_path: str) -> FileResponse:
            if full_path.startswith("api/") or full_path.startswith("ws/"):
                raise HTTPException(status_code=404, detail="Endpoint not found.")
            candidate = (static_dir / full_path).resolve()
            static_real = static_dir.resolve()
            if (
                full_path
                and str(candidate).startswith(str(static_real) + os.sep)
                and candidate.is_file()
            ):
                return FileResponse(str(candidate))
            index_html = static_dir / "index.html"
            if index_html.is_file():
                return FileResponse(str(index_html))
            raise HTTPException(status_code=404, detail="Frontend static bundle not built.")

    return app


def main() -> None:
    parser = argparse.ArgumentParser(description="Run OmniCarto Studio FastAPI Gateway.")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument(
        "--data-roots",
        default="",
        help="Colon-separated allowed OMNICARTO_DATA_ROOTS directories.",
    )
    parser.add_argument(
        "--mock",
        action="store_true",
        help="Run with built-in 10 Hz synthetic dual-LiDAR/RTK/degeneracy simulator.",
    )
    parser.add_argument(
        "--offline",
        action="store_true",
        help="Force OFFLINE mode (disable ROS 2 live bridge probing).",
    )
    args = parser.parse_args()

    mode_override: Optional[str] = None
    if args.mock:
        mode_override = "MOCK"
    elif args.offline:
        mode_override = "OFFLINE"

    if args.data_roots.strip():
        os.environ["OMNICARTO_DATA_ROOTS"] = args.data_roots.strip()

    import uvicorn

    settings = StudioSettings(mode_override=mode_override)
    app = create_app(settings)
    uvicorn.run(app, host=args.host, port=args.port)


if __name__ == "__main__":
    main()
