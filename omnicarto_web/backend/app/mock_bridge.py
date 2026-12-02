"""High-performance synthetic MOCK SLAM simulator for pure frontend & E2E verification."""

from __future__ import annotations

import asyncio
import math
import time
from typing import Any, Dict, List, Optional

import numpy as np
from fastapi import HTTPException

from .config import StudioSettings
from .ros_bridge import SlamBridgeBase, TelemetryHub


class MockBridge(SlamBridgeBase):
    """10 Hz synthetic dual-LiDAR + trajectory + degeneracy + RTK simulator."""

    _VALID_TRANSITIONS = {
        ("unconfigured", "configure"): "inactive",
        ("inactive", "activate"): "active",
        ("active", "deactivate"): "inactive",
        ("inactive", "cleanup"): "unconfigured",
        ("unconfigured", "shutdown"): "finalized",
        ("inactive", "shutdown"): "finalized",
        ("active", "shutdown"): "finalized",
    }

    def __init__(self, settings: StudioSettings, hub: TelemetryHub) -> None:
        super().__init__(settings, hub)
        self._lifecycle_state = "active"
        self._slam_mode = "MAPPING"
        self._task: Optional[asyncio.Task[None]] = None
        self._running = False
        self._tick = 0
        self._pose_offset = np.zeros(3, dtype=np.float64)
        self._yaw_offset = 0.0
        self._traj_points: List[List[float]] = []
        self._wheel_slip_rejections = 0
        self._reloc_countdown = 0

        # Pre-generate a synthetic 3D architectural room/campus map for fast streaming
        rng = np.random.default_rng(42)
        n_map = 12000
        theta = rng.uniform(0.0, 2.0 * np.pi, n_map)
        radius = rng.uniform(6.0, 22.0, n_map)
        z = rng.uniform(-0.2, 6.5, n_map)
        self._base_map_xyz = np.stack(
            [radius * np.cos(theta), radius * np.sin(theta), z], axis=1
        ).astype("<f4")
        self._base_map_int = rng.uniform(10.0, 220.0, n_map).astype("<f4")

    @property
    def mode(self) -> str:
        return "MOCK"

    async def start(self) -> None:
        if self._running:
            return
        self._running = True
        ts_ns = time.time_ns()
        self.hub.publish_global_map(ts_ns, self._base_map_xyz, intensity=self._base_map_int)
        self._task = asyncio.create_task(self._sim_loop())

    async def stop(self) -> None:
        self._running = False
        if self._task is not None:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
            self._task = None

    def get_status(self) -> Dict[str, Any]:
        return {
            "mode": self.mode,
            "lifecycle_state": self._lifecycle_state,
            "slam_mode": self._slam_mode,
            "ros_connected": True,
            "node_name": "omnicarto_node_mock",
            "global_map_version": self.hub.global_map_version,
            "prior_map_version": self.hub.prior_map_version,
        }

    async def lifecycle_transition(self, transition: str) -> Dict[str, Any]:
        key = transition.lower()
        pair = (self._lifecycle_state, key)
        if pair not in self._VALID_TRANSITIONS:
            raise HTTPException(
                status_code=409,
                detail=(
                    f"Invalid lifecycle transition '{key}' from state '{self._lifecycle_state}'."
                ),
            )
        self._lifecycle_state = self._VALID_TRANSITIONS[pair]
        if self._lifecycle_state == "unconfigured":
            self._traj_points.clear()
        return {
            "success": True,
            "transition": key,
            "lifecycle_state": self._lifecycle_state,
        }

    async def save_map(
        self, omap_path: str, pcd_path: str = "", run_final_ba: bool = True
    ) -> Dict[str, Any]:
        return {
            "success": True,
            "message": (
                f"[MOCK] Saved map (final_ba={run_final_ba}) to '{omap_path}'"
                + (f" and '{pcd_path}'" if pcd_path else "")
            ),
            "omap_path": omap_path,
            "pcd_path": pcd_path,
        }

    async def switch_mode(self, target_mode: str, map_path: str = "") -> Dict[str, Any]:
        norm = target_mode.strip().upper()
        if norm in ("LOCALIZATION", "PURE_LOCALIZATION"):
            norm = "PURE_LOCALIZATION"
            self.hub.publish_prior_map(
                time.time_ns(), self._base_map_xyz, intensity=self._base_map_int
            )
        elif norm == "MAPPING":
            pass
        else:
            raise HTTPException(
                status_code=400,
                detail=f"Unsupported mode '{target_mode}' (expected MAPPING or PURE_LOCALIZATION).",
            )
        self._slam_mode = norm
        return {
            "success": True,
            "slam_mode": self._slam_mode,
            "map_path": map_path,
            "message": f"[MOCK] Switched SLAM mode to {self._slam_mode}.",
        }

    async def trigger_relocalization(
        self, initial_pose: Optional[Dict[str, float]] = None
    ) -> Dict[str, Any]:
        self._reloc_countdown = 5
        if initial_pose is not None:
            self._pose_offset = np.array(
                [
                    float(initial_pose.get("x", 0.0)),
                    float(initial_pose.get("y", 0.0)),
                    float(initial_pose.get("z", 0.0)),
                ],
                dtype=np.float64,
            )
            if "yaw" in initial_pose:
                self._yaw_offset = float(initial_pose["yaw"])
            elif "qw" in initial_pose and "qz" in initial_pose:
                qw = float(initial_pose["qw"])
                qz = float(initial_pose["qz"])
                self._yaw_offset = 2.0 * math.atan2(qz, qw)
            mode_desc = "manual prior"
        else:
            mode_desc = "automatic 4-stage global relocalization"
        return {
            "success": True,
            "strategy": mode_desc,
            "message": f"[MOCK] Triggered {mode_desc}.",
        }

    async def _sim_loop(self) -> None:
        period = 1.0 / max(1.0, self.settings.telemetry_max_hz)
        while self._running:
            t0 = time.monotonic()
            if self._lifecycle_state == "active":
                self._emit_tick()
            elapsed = time.monotonic() - t0
            await asyncio.sleep(max(0.005, period - elapsed))

    def _emit_tick(self) -> None:
        self._tick += 1
        t = self._tick * 0.1
        ts_ns = time.time_ns()

        # Smooth 3D figure-8 trajectory
        x = 8.0 * math.sin(0.18 * t) + self._pose_offset[0]
        y = 5.0 * math.sin(0.36 * t) + self._pose_offset[1]
        z = 1.5 + 0.8 * math.sin(0.25 * t) + self._pose_offset[2]
        yaw = math.atan2(5.0 * 0.36 * math.cos(0.36 * t), 8.0 * 0.18 * math.cos(0.18 * t)) + self._yaw_offset

        qz = math.sin(0.5 * yaw)
        qw = math.cos(0.5 * yaw)

        self._traj_points.append([x, y, z])
        if len(self._traj_points) > 1500:
            self._traj_points = self._traj_points[-1500:]

        # Dual-LiDAR synthetic scan (sensor_id=0 horizontal ring, sensor_id=1 vertical ring)
        n_per_lidar = 1200
        ang = np.linspace(0.0, 2.0 * np.pi, n_per_lidar, endpoint=False, dtype=np.float32) + np.float32(t)
        r0 = np.float32(7.5) + np.float32(1.5) * np.sin(3.0 * ang)
        z0 = np.float32(0.8) * np.sin(5.0 * ang)
        xyz0 = np.stack([r0 * np.cos(ang), r0 * np.sin(ang), z0], axis=1)

        r1 = np.float32(6.0) + np.float32(1.0) * np.cos(2.0 * ang)
        xyz1 = np.stack([np.float32(-0.5) + np.float32(0.3) * np.sin(ang), r1 * np.cos(ang), r1 * np.sin(ang)], axis=1)

        xyz = np.concatenate([xyz0, xyz1], axis=0).astype("<f4")
        intensity = np.concatenate(
            [
                np.full(n_per_lidar, 140.0, dtype="<f4"),
                np.full(n_per_lidar, 210.0, dtype="<f4"),
            ]
        )
        sensor_id = np.concatenate(
            [
                np.zeros(n_per_lidar, dtype=np.uint8),
                np.ones(n_per_lidar, dtype=np.uint8),
            ]
        )

        self.hub.publish_current_scan(ts_ns, xyz, intensity=intensity, sensor_id=sensor_id, force=True)
        self.hub.publish_trajectory(ts_ns, np.asarray(self._traj_points, dtype="<f4"), is_gt=False)

        # Periodic degeneracy wave & RTK status cycling
        degen_wave = 115.0 + 75.0 * math.sin(0.45 * t)  # dips below 80 periodically
        is_degen = degen_wave < 80.0
        if self._reloc_countdown > 0:
            health_state = "RELOCATING"
            self._reloc_countdown -= 1
        elif is_degen:
            health_state = "DEGRADED"
        else:
            health_state = "TRACKING"

        rtk_phase = (self._tick // 40) % 3
        rtk_types = ["FIX", "FLOAT", "SINGLE"]
        rtk_fix = rtk_types[rtk_phase]
        if self._tick % 25 == 0:
            self._wheel_slip_rejections += 1

        snapshot = {
            "timestamp_ns": ts_ns,
            "pose": {
                "x": round(x, 4),
                "y": round(y, 4),
                "z": round(z, 4),
                "qx": 0.0,
                "qy": 0.0,
                "qz": round(qz, 6),
                "qw": round(qw, 6),
            },
            "health_state": health_state,
            "degeneracy": {
                "eigenvalues": [
                    round(degen_wave, 2),
                    round(degen_wave + 32.0, 2),
                    round(185.0 + 10.0 * math.cos(t), 2),
                    240.5,
                    310.2,
                    415.8,
                ],
                "min_eigenvalue": round(degen_wave, 2),
                "is_degenerate": is_degen,
                "primary_vector": [round(math.cos(yaw), 4), round(math.sin(yaw), 4), 0.0]
                if is_degen
                else [0.0, 0.0, 0.0],
            },
            "lidars": [
                {"sensor_id": 0, "status": "ONLINE", "hz": 10.0, "points": n_per_lidar, "t_d_ms": 0.0},
                {"sensor_id": 1, "status": "ONLINE", "hz": 10.0, "points": n_per_lidar, "t_d_ms": 0.4},
            ],
            "rtk": {
                "fix_type": rtk_fix,
                "satellites": 18 if rtk_fix == "FIX" else (11 if rtk_fix == "FLOAT" else 6),
                "hdop": 0.72 if rtk_fix == "FIX" else (1.45 if rtk_fix == "FLOAT" else 2.8),
                "enu_aligned": rtk_fix != "SINGLE",
            },
            "wheel_slip_rejections": self._wheel_slip_rejections,
            "timings": {
                "slicer_ms": round(1.2 + 0.2 * math.sin(t), 2),
                "deskew_ms": round(2.8 + 0.3 * math.cos(t), 2),
                "ieskf_ms": round(8.5 + 1.1 * math.sin(0.7 * t), 2),
            },
        }
        self.hub.publish_telemetry_dict(snapshot, force=True)
