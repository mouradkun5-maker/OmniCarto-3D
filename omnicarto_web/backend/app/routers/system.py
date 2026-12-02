"""System status and health endpoints."""

from __future__ import annotations

from typing import Any, Dict

from fastapi import APIRouter, Request

router = APIRouter(prefix="/api/system", tags=["system"])


@router.get("/status")
async def get_system_status(request: Request) -> Dict[str, Any]:
    settings = request.app.state.settings
    bridge = request.app.state.bridge
    hub = request.app.state.hub

    status = bridge.get_status()
    return {
        **status,
        "version": settings.version,
        "data_roots": [str(p) for p in settings.data_roots],
        "config_roots": [str(p) for p in settings.config_roots],
        "map_roots": [str(p) for p in settings.map_roots],
        "ws_clients": hub.client_count,
        "tools": {
            "config_validator_cli": str(settings.config_validator_cli)
            if settings.config_validator_cli
            else None,
            "omap_cli": str(settings.omap_cli) if settings.omap_cli else None,
            "offline_runner": str(settings.offline_runner) if settings.offline_runner else None,
            "inspect_script": str(settings.inspect_script) if settings.inspect_script else None,
            "evaluate_script": str(settings.evaluate_script) if settings.evaluate_script else None,
        },
    }
