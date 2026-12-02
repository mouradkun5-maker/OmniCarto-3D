"""Zero-copy Little-Endian SoA binary protocol for OmniCarto Studio WebSocket telemetry.

Frame Layout (Little-Endian):
  Header (24 bytes):
    [0..3]   Magic        : ASCII "OC3D" (4B)
    [4..5]   Version      : uint16 = 1   (2B)
    [6..7]   MsgType      : uint16       (2B)
    [8..15]  TimestampNs  : int64        (8B)
    [16..19] PointCount N : uint32       (4B)
    [20..23] Flags        : uint32       (4B)
             bit0: has_intensity
             bit1: has_sensor_id
             bit2: is_delta

  SoA Payload (directly feeds Three.js BufferAttribute without per-point loops):
    xyz       : float32[3 * N]  (12 * N bytes)
    intensity : float32[N]      ( 4 * N bytes, if bit0 == 1)
    sensor_id : uint8[N]        ( 1 * N bytes, if bit1 == 1)
"""

from __future__ import annotations

import asyncio
import struct
from dataclasses import dataclass
from enum import IntEnum
from typing import Dict, List, Optional, Tuple, Union

import numpy as np

MAGIC = b"OC3D"
PROTOCOL_VERSION = 1
HEADER_STRUCT = struct.Struct("<4sHHqII")
HEADER_SIZE = HEADER_STRUCT.size  # 24 bytes

FLAG_HAS_INTENSITY = 1 << 0
FLAG_HAS_SENSOR_ID = 1 << 1
FLAG_IS_DELTA = 1 << 2


class BinaryMsgType(IntEnum):
    CURRENT_SCAN = 1
    GLOBAL_MAP = 2
    PRIOR_MAP = 3
    TRAJECTORY = 4
    GT_TRAJECTORY = 5


@dataclass
class DecodedBinaryFrame:
    msg_type: BinaryMsgType
    timestamp_ns: int
    point_count: int
    flags: int
    xyz: np.ndarray  # shape (N, 3), float32
    intensity: Optional[np.ndarray] = None  # shape (N,), float32
    sensor_id: Optional[np.ndarray] = None  # shape (N,), uint8

    @property
    def has_intensity(self) -> bool:
        return bool(self.flags & FLAG_HAS_INTENSITY)

    @property
    def has_sensor_id(self) -> bool:
        return bool(self.flags & FLAG_HAS_SENSOR_ID)

    @property
    def is_delta(self) -> bool:
        return bool(self.flags & FLAG_IS_DELTA)


def downsample_soa(
    xyz: np.ndarray,
    intensity: Optional[np.ndarray],
    sensor_id: Optional[np.ndarray],
    max_points: int,
) -> Tuple[np.ndarray, Optional[np.ndarray], Optional[np.ndarray]]:
    """Uniform stride downsampling preserving SoA alignment when `len(xyz) > max_points`."""
    n = int(xyz.shape[0])
    if max_points <= 0 or n <= max_points:
        return xyz, intensity, sensor_id
    # Uniformly spaced indices over [0, n-1] -> exact count == max_points
    idx = np.linspace(0, n - 1, num=max_points, dtype=np.int64)
    return (
        xyz[idx],
        intensity[idx] if intensity is not None else None,
        sensor_id[idx] if sensor_id is not None else None,
    )


def encode_point_cloud_frame(
    msg_type: Union[BinaryMsgType, int],
    timestamp_ns: int,
    xyz: np.ndarray,
    *,
    intensity: Optional[np.ndarray] = None,
    sensor_id: Optional[np.ndarray] = None,
    is_delta: bool = False,
    max_points: Optional[int] = None,
) -> bytes:
    """Encode SoA point cloud arrays into the 24B-header Little-Endian binary wire format."""
    xyz_arr = np.asarray(xyz, dtype="<f4")
    if xyz_arr.size == 0:
        xyz_arr = np.empty((0, 3), dtype="<f4")
    elif xyz_arr.ndim != 2 or xyz_arr.shape[1] != 3:
        raise ValueError(f"xyz must have shape (N, 3), got {xyz_arr.shape}")

    n = int(xyz_arr.shape[0])

    int_arr: Optional[np.ndarray] = None
    if intensity is not None:
        int_arr = np.asarray(intensity, dtype="<f4").reshape(-1)
        if int_arr.shape[0] != n:
            raise ValueError(f"intensity length {int_arr.shape[0]} != xyz length {n}")

    sid_arr: Optional[np.ndarray] = None
    if sensor_id is not None:
        sid_arr = np.asarray(sensor_id, dtype=np.uint8).reshape(-1)
        if sid_arr.shape[0] != n:
            raise ValueError(f"sensor_id length {sid_arr.shape[0]} != xyz length {n}")

    if max_points is not None and n > max_points:
        xyz_arr, int_arr, sid_arr = downsample_soa(xyz_arr, int_arr, sid_arr, max_points)
        n = int(xyz_arr.shape[0])

    flags = 0
    if int_arr is not None:
        flags |= FLAG_HAS_INTENSITY
    if sid_arr is not None:
        flags |= FLAG_HAS_SENSOR_ID
    if is_delta:
        flags |= FLAG_IS_DELTA

    header = HEADER_STRUCT.pack(
        MAGIC,
        PROTOCOL_VERSION,
        int(msg_type),
        int(timestamp_ns),
        n,
        flags,
    )

    parts = [header, np.ascontiguousarray(xyz_arr, dtype="<f4").tobytes()]
    if int_arr is not None:
        parts.append(np.ascontiguousarray(int_arr, dtype="<f4").tobytes())
    if sid_arr is not None:
        parts.append(np.ascontiguousarray(sid_arr, dtype=np.uint8).tobytes())
    return b"".join(parts)


def decode_point_cloud_frame(payload: bytes) -> DecodedBinaryFrame:
    """Decode and strictly validate a 24B-header SoA binary frame."""
    if len(payload) < HEADER_SIZE:
        raise ValueError(f"Binary frame too short: {len(payload)} < {HEADER_SIZE} bytes.")

    magic, version, raw_msg_type, timestamp_ns, n, flags = HEADER_STRUCT.unpack_from(payload, 0)
    if magic != MAGIC:
        raise ValueError(f"Invalid binary frame magic: {magic!r} (expected {MAGIC!r}).")
    if version != PROTOCOL_VERSION:
        raise ValueError(f"Unsupported binary protocol version: {version} (expected {PROTOCOL_VERSION}).")

    msg_type = BinaryMsgType(raw_msg_type)
    has_intensity = bool(flags & FLAG_HAS_INTENSITY)
    has_sensor_id = bool(flags & FLAG_HAS_SENSOR_ID)

    expected_len = HEADER_SIZE + 12 * n + (4 * n if has_intensity else 0) + (n if has_sensor_id else 0)
    if len(payload) != expected_len:
        raise ValueError(
            f"Binary frame length mismatch: got {len(payload)} bytes, expected {expected_len} bytes "
            f"(N={n}, flags=0x{flags:x})."
        )

    offset = HEADER_SIZE
    xyz_bytes = 12 * n
    xyz = np.frombuffer(payload, dtype="<f4", count=3 * n, offset=offset).reshape(n, 3).copy()
    offset += xyz_bytes

    intensity: Optional[np.ndarray] = None
    if has_intensity:
        intensity = np.frombuffer(payload, dtype="<f4", count=n, offset=offset).copy()
        offset += 4 * n

    sensor_id: Optional[np.ndarray] = None
    if has_sensor_id:
        sensor_id = np.frombuffer(payload, dtype=np.uint8, count=n, offset=offset).copy()
        offset += n

    return DecodedBinaryFrame(
        msg_type=msg_type,
        timestamp_ns=timestamp_ns,
        point_count=n,
        flags=flags,
        xyz=xyz,
        intensity=intensity,
        sensor_id=sensor_id,
    )


class LatestWinsClientBuffer:
    """Single-slot per-channel coalescing buffer for a WebSocket client.

    Guarantees O(1) bounded memory and zero producer blocking: if a slow consumer has not yet
    drained a channel, newer frames overwrite the pending slot and increment `dropped_frames`.
    """

    def __init__(self) -> None:
        self._slots: Dict[str, Union[bytes, str]] = {}
        self._event = asyncio.Event()
        self.dropped_frames: int = 0
        self.enqueued_frames: int = 0
        self.sent_frames: int = 0

    def push_nowait(self, channel: str, frame: Union[bytes, str]) -> bool:
        """Overwrite the slot for `channel` without ever blocking. Returns True if an older frame was dropped."""
        dropped = channel in self._slots
        if dropped:
            self.dropped_frames += 1
        self._slots[channel] = frame
        self.enqueued_frames += 1
        self._event.set()
        return dropped

    @property
    def pending_count(self) -> int:
        return len(self._slots)

    async def pop_all(self, timeout: Optional[float] = None) -> List[Tuple[str, Union[bytes, str]]]:
        """Wait until at least one slot is ready and drain all currently pending slots atomically."""
        if not self._slots:
            if timeout is None:
                await self._event.wait()
            else:
                try:
                    await asyncio.wait_for(self._event.wait(), timeout=timeout)
                except asyncio.TimeoutError:
                    return []
        items = list(self._slots.items())
        self._slots.clear()
        self._event.clear()
        self.sent_frames += len(items)
        return items
