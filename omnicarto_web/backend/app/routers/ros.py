"""ROS 2 Lifecycle & SLAM runtime service control endpoints."""

from __future__ import annotations

from typing import Any, Dict, Optional

from fastapi import APIRouter, HTTPException, Request
from pydantic import BaseModel, Field

from ..security import validate_path_in_roots

router = APIRouter(prefix="/api/ros", tags=["ros"])


class SaveMapRequest(BaseModel):
    omap_path: str = Field(..., description="Destination .omap path inside allowed data roots")
    pcd_path: str = Field(default="", description="Optional .pcd/.ply path inside allowed data roots")
    run_final_ba: bool = Field(default=True)


class SwitchModeRequest(BaseModel):
    target_mode: str = Field(..., description="MAPPING or PURE_LOCALIZATION")
    map_path: str = Field(default="", description="Prior .omap path when switching to PURE_LOCALIZATION")


class InitialPosePrior(BaseModel):
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw: Optional[float] = None
    qx: Optional[float] = None
    qy: Optional[float] = None
    qz: Optional[float] = None
    qw: Optional[float] = None


class TriggerRelocalizationRequest(BaseModel):
    initial_pose: Optional[InitialPosePrior] = None


@router.post("/lifecycle/{transition}")
async def lifecycle_transition(transition: str, request: Request) -> Dict[str, Any]:
    allowed = {"configure", "activate", "deactivate", "cleanup", "shutdown"}
    if transition.lower() not in allowed:
        raise HTTPException(
            status_code=400,
            detail=f"Invalid lifecycle transition '{transition}' (expected one of {sorted(allowed)}).",
        )
    bridge = request.app.state.bridge
    return await bridge.lifecycle_transition(transition.lower())


@router.post("/save_map")
async def save_map(body: SaveMapRequest, request: Request) -> Dict[str, Any]:
    settings = request.app.state.settings
    bridge = request.app.state.bridge
    safe_omap = validate_path_in_roots(body.omap_path, settings.data_roots, must_exist=False)
    safe_pcd = ""
    if body.pcd_path.strip():
        safe_pcd = str(validate_path_in_roots(body.pcd_path, settings.data_roots, must_exist=False))
    return await bridge.save_map(str(safe_omap), safe_pcd, body.run_final_ba)


@router.post("/switch_mode")
async def switch_mode(body: SwitchModeRequest, request: Request) -> Dict[str, Any]:
    settings = request.app.state.settings
    bridge = request.app.state.bridge
    safe_map = ""
    if body.map_path.strip():
        must_exist = bridge.mode != "MOCK"
        safe_map = str(
            validate_path_in_roots(body.map_path, settings.data_roots, must_exist=must_exist)
        )
    return await bridge.switch_mode(body.target_mode, safe_map)


@router.post("/trigger_relocalization")
async def trigger_relocalization(
    body: TriggerRelocalizationRequest, request: Request
) -> Dict[str, Any]:
    bridge = request.app.state.bridge
    prior_dict: Optional[Dict[str, float]] = None
    if body.initial_pose is not None:
        prior_dict = {
            "x": body.initial_pose.x,
            "y": body.initial_pose.y,
            "z": body.initial_pose.z,
        }
        if body.initial_pose.qw is not None:
            prior_dict["qx"] = float(body.initial_pose.qx or 0.0)
            prior_dict["qy"] = float(body.initial_pose.qy or 0.0)
            prior_dict["qz"] = float(body.initial_pose.qz or 0.0)
            prior_dict["qw"] = float(body.initial_pose.qw)
        elif body.initial_pose.yaw is not None:
            prior_dict["yaw"] = float(body.initial_pose.yaw)
    return await bridge.trigger_relocalization(prior_dict)
