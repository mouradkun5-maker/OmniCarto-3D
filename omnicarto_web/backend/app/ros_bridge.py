"""ROS 2 Live Bridge, Offline Bridge, and Latest-Wins Telemetry Broadcast Hub."""

from __future__ import annotations

import asyncio
import json
import math
import struct
import threading
import time
from abc import ABC, abstractmethod
from typing import Any, Dict, List, Optional, Set

import numpy as np
from fastapi import HTTPException

from .binary_protocol import (
    BinaryMsgType,
    LatestWinsClientBuffer,
    encode_point_cloud_frame,
)
from .config import StudioSettings


class TelemetryHub:
    """Thread-safe multi-client WebSocket fan-out with per-client Latest-Wins backpressure."""

    def __init__(self, settings: StudioSettings) -> None:
        self.settings = settings
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._clients: Set[LatestWinsClientBuffer] = set()
        self._lock = threading.Lock()

        # Cached latest map blobs & versions (pushed only on version change or new client connect)
        self._global_map_blob: Optional[bytes] = None
        self._global_map_version: int = 0
        self._prior_map_blob: Optional[bytes] = None
        self._prior_map_version: int = 0
        self._latest_trajectory_blob: Optional[bytes] = None
        self._latest_gt_trajectory_blob: Optional[bytes] = None
        self._latest_telemetry_json: Optional[str] = None

        self._last_scan_push_t: float = 0.0
        self._last_telemetry_push_t: float = 0.0

    def bind_loop(self, loop: asyncio.AbstractEventLoop) -> None:
        self._loop = loop

    @property
    def global_map_version(self) -> int:
        return self._global_map_version

    @property
    def prior_map_version(self) -> int:
        return self._prior_map_version

    @property
    def client_count(self) -> int:
        with self._lock:
            return len(self._clients)

    def register_client(self) -> LatestWinsClientBuffer:
        buf = LatestWinsClientBuffer()
        with self._lock:
            self._clients.add(buf)
            if self._prior_map_blob is not None:
                buf.push_nowait("prior_map", self._prior_map_blob)
            if self._global_map_blob is not None:
                buf.push_nowait("global_map", self._global_map_blob)
            if self._latest_trajectory_blob is not None:
                buf.push_nowait("trajectory", self._latest_trajectory_blob)
            if self._latest_gt_trajectory_blob is not None:
                buf.push_nowait("gt_trajectory", self._latest_gt_trajectory_blob)
            if self._latest_telemetry_json is not None:
                buf.push_nowait("telemetry", self._latest_telemetry_json)
        return buf

    def unregister_client(self, buf: LatestWinsClientBuffer) -> None:
        with self._lock:
            self._clients.discard(buf)

    def _broadcast_channel(self, channel: str, payload: Any) -> None:
        with self._lock:
            clients = list(self._clients)
        if not clients:
            return

        def _deliver() -> None:
            for c in clients:
                c.push_nowait(channel, payload)

        loop = self._loop
        if loop is not None and loop.is_running():
            try:
                running_loop = asyncio.get_running_loop()
            except RuntimeError:
                running_loop = None
            if running_loop is loop:
                _deliver()
            else:
                loop.call_soon_threadsafe(_deliver)
        else:
            _deliver()

    def publish_telemetry_dict(self, snapshot: Dict[str, Any], *, force: bool = False) -> None:
        now = time.monotonic()
        min_period = 1.0 / max(1.0, self.settings.telemetry_max_hz)
        if not force and (now - self._last_telemetry_push_t) < min_period * 0.85:
            return
        self._last_telemetry_push_t = now
        text = json.dumps({"type": "telemetry", "data": snapshot}, separators=(",", ":"))
        with self._lock:
            self._latest_telemetry_json = text
        self._broadcast_channel("telemetry", text)

    def publish_current_scan(
        self,
        timestamp_ns: int,
        xyz: np.ndarray,
        intensity: Optional[np.ndarray] = None,
        sensor_id: Optional[np.ndarray] = None,
        *,
        force: bool = False,
    ) -> None:
        now = time.monotonic()
        min_period = 1.0 / max(1.0, self.settings.telemetry_max_hz)
        if not force and (now - self._last_scan_push_t) < min_period * 0.85:
            return
        self._last_scan_push_t = now
        blob = encode_point_cloud_frame(
            BinaryMsgType.CURRENT_SCAN,
            timestamp_ns,
            xyz,
            intensity=intensity,
            sensor_id=sensor_id,
            max_points=self.settings.max_current_scan_points,
        )
        self._broadcast_channel("current_scan", blob)

    def publish_global_map(
        self,
        timestamp_ns: int,
        xyz: np.ndarray,
        intensity: Optional[np.ndarray] = None,
        *,
        version: Optional[int] = None,
    ) -> None:
        with self._lock:
            if version is not None and version == self._global_map_version:
                return
            self._global_map_version = version if version is not None else (self._global_map_version + 1)
        blob = encode_point_cloud_frame(
            BinaryMsgType.GLOBAL_MAP,
            timestamp_ns,
            xyz,
            intensity=intensity,
            max_points=self.settings.max_map_points,
        )
        with self._lock:
            self._global_map_blob = blob
        self._broadcast_channel("global_map", blob)

    def publish_prior_map(
        self,
        timestamp_ns: int,
        xyz: np.ndarray,
        intensity: Optional[np.ndarray] = None,
        *,
        version: Optional[int] = None,
    ) -> None:
        with self._lock:
            if version is not None and version == self._prior_map_version:
                return
            self._prior_map_version = version if version is not None else (self._prior_map_version + 1)
        blob = encode_point_cloud_frame(
            BinaryMsgType.PRIOR_MAP,
            timestamp_ns,
            xyz,
            intensity=intensity,
            max_points=self.settings.max_map_points,
        )
        with self._lock:
            self._prior_map_blob = blob
        self._broadcast_channel("prior_map", blob)

    def publish_trajectory(self, timestamp_ns: int, xyz: np.ndarray, *, is_gt: bool = False) -> None:
        msg_type = BinaryMsgType.GT_TRAJECTORY if is_gt else BinaryMsgType.TRAJECTORY
        channel = "gt_trajectory" if is_gt else "trajectory"
        blob = encode_point_cloud_frame(msg_type, timestamp_ns, xyz)
        with self._lock:
            if is_gt:
                self._latest_gt_trajectory_blob = blob
            else:
                self._latest_trajectory_blob = blob
        self._broadcast_channel(channel, blob)


class SlamBridgeBase(ABC):
    """Common interface for LIVE_ROS2, OFFLINE, and MOCK bridges."""

    def __init__(self, settings: StudioSettings, hub: TelemetryHub) -> None:
        self.settings = settings
        self.hub = hub

    @property
    @abstractmethod
    def mode(self) -> str:
        """One of: 'LIVE_ROS2', 'OFFLINE', 'MOCK'."""

    async def start(self) -> None:
        return None

    async def stop(self) -> None:
        return None

    @abstractmethod
    def get_status(self) -> Dict[str, Any]:
        pass

    @abstractmethod
    async def lifecycle_transition(self, transition: str) -> Dict[str, Any]:
        pass

    @abstractmethod
    async def save_map(
        self, omap_path: str, pcd_path: str = "", run_final_ba: bool = True
    ) -> Dict[str, Any]:
        pass

    @abstractmethod
    async def switch_mode(self, target_mode: str, map_path: str = "") -> Dict[str, Any]:
        pass

    @abstractmethod
    async def trigger_relocalization(
        self, initial_pose: Optional[Dict[str, float]] = None
    ) -> Dict[str, Any]:
        pass


class OfflineBridge(SlamBridgeBase):
    """Graceful fallback when ROS 2 (`rclpy`) or `omnicarto_node` is unavailable."""

    @property
    def mode(self) -> str:
        return "OFFLINE"

    def get_status(self) -> Dict[str, Any]:
        return {
            "mode": self.mode,
            "lifecycle_state": "offline",
            "slam_mode": "IDLE",
            "ros_connected": False,
            "node_name": "omnicarto_node",
            "global_map_version": self.hub.global_map_version,
            "prior_map_version": self.hub.prior_map_version,
        }

    def _reject_offline(self, action: str) -> None:
        raise HTTPException(
            status_code=503,
            detail=(
                f"Cannot execute '{action}' in OFFLINE mode: ROS 2 'omnicarto_node' is not "
                "connected. Start omnicarto_node or launch backend with --mock."
            ),
        )

    async def lifecycle_transition(self, transition: str) -> Dict[str, Any]:
        self._reject_offline(f"lifecycle/{transition}")
        return {}

    async def save_map(
        self, omap_path: str, pcd_path: str = "", run_final_ba: bool = True
    ) -> Dict[str, Any]:
        self._reject_offline("save_map")
        return {}

    async def switch_mode(self, target_mode: str, map_path: str = "") -> Dict[str, Any]:
        self._reject_offline("switch_mode")
        return {}

    async def trigger_relocalization(
        self, initial_pose: Optional[Dict[str, float]] = None
    ) -> Dict[str, Any]:
        self._reject_offline("trigger_relocalization")
        return {}


def _extract_soa_from_pc2(
    msg: Any,
) -> tuple[np.ndarray, Optional[np.ndarray], Optional[np.ndarray]]:
    """Vectorized zero-Python-loop NumPy PointCloud2 parser extracting xyz, intensity, sensor_id."""
    n = int(msg.width) * int(msg.height)
    if n == 0 or msg.point_step <= 0:
        return np.empty((0, 3), dtype="<f4"), None, None

    field_map = {f.name: f for f in msg.fields}
    if not all(k in field_map for k in ("x", "y", "z")):
        return np.empty((0, 3), dtype="<f4"), None, None

    raw = np.frombuffer(msg.data, dtype=np.uint8)
    usable = min(n, raw.size // int(msg.point_step))
    if usable == 0:
        return np.empty((0, 3), dtype="<f4"), None, None
    mat = raw[: usable * int(msg.point_step)].reshape(usable, int(msg.point_step))

    x_off = int(field_map["x"].offset)
    y_off = int(field_map["y"].offset)
    z_off = int(field_map["z"].offset)
    if y_off == x_off + 4 and z_off == x_off + 8:
        xyz = np.ascontiguousarray(mat[:, x_off : x_off + 12]).view("<f4").reshape(usable, 3)
    else:
        x = np.ascontiguousarray(mat[:, x_off : x_off + 4]).view("<f4").reshape(usable)
        y = np.ascontiguousarray(mat[:, y_off : y_off + 4]).view("<f4").reshape(usable)
        z = np.ascontiguousarray(mat[:, z_off : z_off + 4]).view("<f4").reshape(usable)
        xyz = np.stack([x, y, z], axis=1)

    intensity: Optional[np.ndarray] = None
    if "intensity" in field_map:
        i_off = int(field_map["intensity"].offset)
        i_dt = int(field_map["intensity"].datatype)
        if i_dt == 7:  # FLOAT32
            intensity = np.ascontiguousarray(mat[:, i_off : i_off + 4]).view("<f4").reshape(usable)
        elif i_dt == 4:  # UINT16
            intensity = (
                np.ascontiguousarray(mat[:, i_off : i_off + 2]).view("<u2").reshape(usable).astype("<f4")
            )

    sensor_id: Optional[np.ndarray] = None
    if "sensor_id" in field_map:
        s_off = int(field_map["sensor_id"].offset)
        s_dt = int(field_map["sensor_id"].datatype)
        if s_dt == 2:  # UINT8
            sensor_id = np.ascontiguousarray(mat[:, s_off]).astype(np.uint8)
        elif s_dt == 4:  # UINT16
            sensor_id = (
                np.ascontiguousarray(mat[:, s_off : s_off + 2])
                .view("<u2")
                .reshape(usable)
                .astype(np.uint8)
            )

    finite = np.all(np.isfinite(xyz), axis=1)
    xyz = xyz[finite]
    if intensity is not None:
        intensity = intensity[finite]
    if sensor_id is not None:
        sensor_id = sensor_id[finite]
    return xyz, intensity, sensor_id


class LiveRos2Bridge(SlamBridgeBase):
    """Live ROS 2 bridge spinning `rclpy` in a dedicated background daemon thread."""

    _TRANSITION_IDS = {
        "configure": 1,
        "cleanup": 2,
        "activate": 3,
        "deactivate": 4,
        "shutdown": 5,
    }

    def __init__(self, settings: StudioSettings, hub: TelemetryHub) -> None:
        super().__init__(settings, hub)
        self._rclpy: Any = None
        self._node: Any = None
        self._executor: Any = None
        self._spin_thread: Optional[threading.Thread] = None
        self._running = False
        self._lifecycle_state = "unconfigured"
        self._slam_mode = "MAPPING"
        self._latest_pose = {"x": 0.0, "y": 0.0, "z": 0.0, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0}

    @property
    def mode(self) -> str:
        return "LIVE_ROS2"

    @classmethod
    def probe_available(cls, timeout_sec: float = 0.8) -> bool:
        """Check whether `rclpy` is importable AND `omnicarto_node` lifecycle service is online."""
        try:
            import rclpy  # type: ignore
            from lifecycle_msgs.srv import GetState  # type: ignore
        except Exception:
            return False

        inited_here = False
        try:
            if not rclpy.ok():
                rclpy.init(args=None)
                inited_here = True
            probe_node = rclpy.create_node("omnicarto_studio_probe")
            cli = probe_node.create_client(GetState, "/omnicarto_node/get_state")
            online = cli.wait_for_service(timeout_sec=timeout_sec)
            probe_node.destroy_node()
            if not online and inited_here:
                rclpy.shutdown()
            return bool(online)
        except Exception:
            if inited_here:
                try:
                    rclpy.shutdown()
                except Exception:
                    pass
            return False

    async def start(self) -> None:
        import rclpy  # type: ignore
        from rclpy.executors import MultiThreadedExecutor  # type: ignore
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # type: ignore
        from nav_msgs.msg import Odometry, Path as NavPath  # type: ignore
        from sensor_msgs.msg import PointCloud2  # type: ignore
        from lifecycle_msgs.srv import ChangeState, GetState  # type: ignore

        self._rclpy = rclpy
        if not rclpy.ok():
            rclpy.init(args=None)

        self._node = rclpy.create_node("omnicarto_studio_gateway")
        self._get_state_cli = self._node.create_client(GetState, "/omnicarto_node/get_state")
        self._change_state_cli = self._node.create_client(ChangeState, "/omnicarto_node/change_state")

        # Optional custom OmniCarto service clients
        self._save_map_cli = None
        self._switch_mode_cli = None
        self._trigger_reloc_cli = None
        try:
            from omnicarto_ros2.srv import SaveMap, SwitchMode, TriggerRelocalization  # type: ignore

            self._save_map_cli = self._node.create_client(SaveMap, "/omnicarto/save_map")
            self._switch_mode_cli = self._node.create_client(SwitchMode, "/omnicarto/switch_mode")
            self._trigger_reloc_cli = self._node.create_client(
                TriggerRelocalization, "/omnicarto/trigger_relocalization"
            )
            self._srv_types = (SaveMap, SwitchMode, TriggerRelocalization)
        except Exception:
            self._srv_types = None

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._node.create_subscription(
            PointCloud2, "/omnicarto/current_scan", self._on_current_scan, qos_profile_sensor_data
        )
        self._node.create_subscription(PointCloud2, "/omnicarto/global_map", self._on_global_map, map_qos)
        self._node.create_subscription(PointCloud2, "/omnicarto/prior_map", self._on_prior_map, map_qos)
        self._node.create_subscription(Odometry, "/omnicarto/odometry", self._on_odometry, 20)
        self._node.create_subscription(NavPath, "/omnicarto/trajectory", self._on_trajectory, 10)

        self._executor = MultiThreadedExecutor(num_threads=2)
        self._executor.add_node(self._node)
        self._running = True
        self._spin_thread = threading.Thread(target=self._spin_loop, daemon=True)
        self._spin_thread.start()

        # Sync initial Lifecycle state from omnicarto_node (e.g., already 'active' under autostart:=true)
        try:
            if self._get_state_cli.wait_for_service(timeout_sec=1.0):
                resp = await self._call_ros_service(
                    self._get_state_cli, GetState.Request(), timeout_sec=1.5
                )
                label = str(getattr(resp.current_state, "label", "")).strip().lower()
                if label:
                    self._lifecycle_state = label
        except Exception:
            pass

    def _spin_loop(self) -> None:
        while self._running and self._rclpy.ok():
            try:
                self._executor.spin_once(timeout_sec=0.05)
            except Exception:
                break

    async def stop(self) -> None:
        self._running = False
        if self._spin_thread is not None:
            self._spin_thread.join(timeout=1.5)
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None

    def is_node_online(self) -> bool:
        if not self._running or getattr(self, "_get_state_cli", None) is None:
            return False
        try:
            return bool(self._get_state_cli.service_is_ready())
        except Exception:
            return False

    def _on_current_scan(self, msg: Any) -> None:
        ts_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        xyz, intensity, sensor_id = _extract_soa_from_pc2(msg)
        self.hub.publish_current_scan(ts_ns, xyz, intensity=intensity, sensor_id=sensor_id)

    def _on_global_map(self, msg: Any) -> None:
        ts_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        xyz, intensity, _ = _extract_soa_from_pc2(msg)
        self.hub.publish_global_map(ts_ns, xyz, intensity=intensity)

    def _on_prior_map(self, msg: Any) -> None:
        ts_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        xyz, intensity, _ = _extract_soa_from_pc2(msg)
        self.hub.publish_prior_map(ts_ns, xyz, intensity=intensity)

    def _on_odometry(self, msg: Any) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._latest_pose = {
            "x": float(p.x),
            "y": float(p.y),
            "z": float(p.z),
            "qx": float(q.x),
            "qy": float(q.y),
            "qz": float(q.z),
            "qw": float(q.w),
        }
        ts_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        self.hub.publish_telemetry_dict(
            {
                "timestamp_ns": ts_ns,
                "pose": self._latest_pose,
                "health_state": "TRACKING",
                "degeneracy": {
                    "eigenvalues": [120.0, 140.0, 180.0, 210.0, 260.0, 320.0],
                    "min_eigenvalue": 120.0,
                    "is_degenerate": False,
                    "primary_vector": [0.0, 0.0, 0.0],
                },
                "lidars": [],
                "rtk": {"fix_type": "NONE", "satellites": 0, "hdop": 99.0, "enu_aligned": False},
                "wheel_slip_rejections": 0,
                "timings": {"slicer_ms": 0.0, "deskew_ms": 0.0, "ieskf_ms": 0.0},
            }
        )

    def _on_trajectory(self, msg: Any) -> None:
        if not msg.poses:
            return
        ts_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        xyz = np.array(
            [[ps.pose.position.x, ps.pose.position.y, ps.pose.position.z] for ps in msg.poses],
            dtype="<f4",
        )
        self.hub.publish_trajectory(ts_ns, xyz, is_gt=False)

    async def _call_ros_service(self, client: Any, req: Any, timeout_sec: float = 5.0) -> Any:
        if client is None or not client.wait_for_service(timeout_sec=1.0):
            raise HTTPException(status_code=503, detail="ROS 2 service is not available.")
        future = client.call_async(req)
        deadline = time.monotonic() + timeout_sec
        while not future.done():
            if time.monotonic() > deadline:
                raise HTTPException(status_code=504, detail="ROS 2 service call timed out.")
            await asyncio.sleep(0.02)
        return future.result()

    def get_status(self) -> Dict[str, Any]:
        return {
            "mode": self.mode,
            "lifecycle_state": self._lifecycle_state,
            "slam_mode": self._slam_mode,
            "ros_connected": True,
            "node_name": "omnicarto_node",
            "global_map_version": self.hub.global_map_version,
            "prior_map_version": self.hub.prior_map_version,
        }

    async def lifecycle_transition(self, transition: str) -> Dict[str, Any]:
        key = transition.lower()
        if key not in self._TRANSITION_IDS:
            raise HTTPException(status_code=400, detail=f"Unsupported lifecycle transition: {transition}")
        from lifecycle_msgs.srv import ChangeState  # type: ignore

        req = ChangeState.Request()
        req.transition.id = self._TRANSITION_IDS[key]
        resp = await self._call_ros_service(self._change_state_cli, req)
        if not resp.success:
            raise HTTPException(status_code=409, detail=f"Lifecycle transition '{key}' rejected by node.")
        state_map = {
            "configure": "inactive",
            "activate": "active",
            "deactivate": "inactive",
            "cleanup": "unconfigured",
            "shutdown": "finalized",
        }
        self._lifecycle_state = state_map.get(key, self._lifecycle_state)
        return {"success": True, "transition": key, "lifecycle_state": self._lifecycle_state}

    async def save_map(
        self, omap_path: str, pcd_path: str = "", run_final_ba: bool = True
    ) -> Dict[str, Any]:
        if self._srv_types is None:
            raise HTTPException(status_code=503, detail="omnicarto_ros2 Python service types unavailable.")
        SaveMap = self._srv_types[0]
        req = SaveMap.Request()
        req.omap_path = omap_path
        req.pcd_path = pcd_path
        req.run_final_ba = bool(run_final_ba)
        resp = await self._call_ros_service(self._save_map_cli, req, timeout_sec=30.0)
        return {"success": bool(resp.success), "message": str(resp.message)}

    async def switch_mode(self, target_mode: str, map_path: str = "") -> Dict[str, Any]:
        if self._srv_types is None:
            raise HTTPException(status_code=503, detail="omnicarto_ros2 Python service types unavailable.")
        SwitchMode = self._srv_types[1]
        req = SwitchMode.Request()
        req.target_mode = target_mode.upper()
        req.omap_path = map_path
        resp = await self._call_ros_service(self._switch_mode_cli, req, timeout_sec=15.0)
        if resp.success:
            self._slam_mode = target_mode.upper()
        return {"success": bool(resp.success), "message": str(resp.message), "slam_mode": self._slam_mode}

    async def trigger_relocalization(
        self, initial_pose: Optional[Dict[str, float]] = None
    ) -> Dict[str, Any]:
        if self._srv_types is None:
            raise HTTPException(status_code=503, detail="omnicarto_ros2 Python service types unavailable.")
        TriggerRelocalization = self._srv_types[2]
        req = TriggerRelocalization.Request()
        if initial_pose is not None:
            req.use_initial_pose = True
            req.initial_pose.position.x = float(initial_pose.get("x", 0.0))
            req.initial_pose.position.y = float(initial_pose.get("y", 0.0))
            req.initial_pose.position.z = float(initial_pose.get("z", 0.0))
            if "qw" in initial_pose:
                req.initial_pose.orientation.x = float(initial_pose.get("qx", 0.0))
                req.initial_pose.orientation.y = float(initial_pose.get("qy", 0.0))
                req.initial_pose.orientation.z = float(initial_pose.get("qz", 0.0))
                req.initial_pose.orientation.w = float(initial_pose.get("qw", 1.0))
            else:
                yaw = float(initial_pose.get("yaw", 0.0))
                req.initial_pose.orientation.z = math.sin(0.5 * yaw)
                req.initial_pose.orientation.w = math.cos(0.5 * yaw)
        else:
            req.use_initial_pose = False
        resp = await self._call_ros_service(self._trigger_reloc_cli, req, timeout_sec=15.0)
        return {"success": bool(resp.success), "message": str(resp.message)}
