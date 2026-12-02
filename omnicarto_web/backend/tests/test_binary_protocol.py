"""Unit tests for the 24B-header Little-Endian SoA binary protocol & Latest-Wins backpressure."""

from __future__ import annotations

import asyncio
import struct
import time

import numpy as np
import pytest

from app.binary_protocol import (
    HEADER_SIZE,
    MAGIC,
    PROTOCOL_VERSION,
    BinaryMsgType,
    LatestWinsClientBuffer,
    decode_point_cloud_frame,
    encode_point_cloud_frame,
)
from app.config import StudioSettings
from app.ros_bridge import TelemetryHub


def test_empty_point_cloud_roundtrip() -> None:
    xyz = np.empty((0, 3), dtype="<f4")
    intensity = np.empty((0,), dtype="<f4")
    sensor_id = np.empty((0,), dtype=np.uint8)
    ts = 1_700_000_000_123_456_789

    blob = encode_point_cloud_frame(
        BinaryMsgType.CURRENT_SCAN,
        ts,
        xyz,
        intensity=intensity,
        sensor_id=sensor_id,
    )
    assert len(blob) == HEADER_SIZE
    assert blob[:4] == MAGIC

    dec = decode_point_cloud_frame(blob)
    assert dec.msg_type == BinaryMsgType.CURRENT_SCAN
    assert dec.timestamp_ns == ts
    assert dec.point_count == 0
    assert dec.has_intensity
    assert dec.has_sensor_id
    assert not dec.is_delta
    assert dec.xyz.shape == (0, 3)
    assert dec.intensity is not None and dec.intensity.shape == (0,)
    assert dec.sensor_id is not None and dec.sensor_id.shape == (0,)


def test_25000_points_multi_sensor_bit_exact_roundtrip() -> None:
    rng = np.random.default_rng(12345)
    n = 25_000
    xyz = rng.uniform(-50.0, 50.0, size=(n, 3)).astype("<f4")
    intensity = rng.uniform(0.0, 255.0, size=(n,)).astype("<f4")
    sensor_id = (np.arange(n) % 4).astype(np.uint8)
    ts = 1_796_100_000_000_000_001

    blob = encode_point_cloud_frame(
        BinaryMsgType.CURRENT_SCAN,
        ts,
        xyz,
        intensity=intensity,
        sensor_id=sensor_id,
        is_delta=True,
    )
    expected_bytes = HEADER_SIZE + 12 * n + 4 * n + n
    assert len(blob) == expected_bytes

    # Verify exact Little-Endian 24B header layout
    magic, ver, mtype, raw_ts, raw_n, flags = struct.unpack_from("<4sHHqII", blob, 0)
    assert magic == b"OC3D"
    assert ver == PROTOCOL_VERSION
    assert mtype == int(BinaryMsgType.CURRENT_SCAN)
    assert raw_ts == ts
    assert raw_n == n
    assert flags == 0b111

    dec = decode_point_cloud_frame(blob)
    assert dec.point_count == n
    assert dec.is_delta
    assert np.array_equal(dec.xyz, xyz)
    assert dec.intensity is not None and np.array_equal(dec.intensity, intensity)
    assert dec.sensor_id is not None and np.array_equal(dec.sensor_id, sensor_id)


def test_downsampling_and_corrupt_frame_rejection() -> None:
    xyz = np.ones((40_000, 3), dtype="<f4")
    blob = encode_point_cloud_frame(
        BinaryMsgType.CURRENT_SCAN, 100, xyz, max_points=25_000
    )
    dec = decode_point_cloud_frame(blob)
    assert dec.point_count == 25_000
    assert dec.intensity is None
    assert dec.sensor_id is None

    # Corrupt magic
    with pytest.raises(ValueError, match="magic"):
        decode_point_cloud_frame(b"BAD!" + blob[4:])

    # Truncated payload
    with pytest.raises(ValueError, match="length mismatch"):
        decode_point_cloud_frame(blob[:-4])


@pytest.mark.asyncio
async def test_slow_consumer_backpressure_latest_wins() -> None:
    """Verify slow WebSocket consumer drops old frames, stays O(1) memory, and never blocks producer."""
    buf = LatestWinsClientBuffer()

    # Fast producer pushes 500 frames synchronously without awaiting consumer
    t0 = time.monotonic()
    for i in range(500):
        frame = encode_point_cloud_frame(
            BinaryMsgType.CURRENT_SCAN,
            i,
            np.array([[float(i), 0.0, 0.0]], dtype="<f4"),
        )
        buf.push_nowait("current_scan", frame)
    elapsed = time.monotonic() - t0

    assert elapsed < 0.5  # Zero producer blocking
    assert buf.pending_count == 1  # Strictly bounded O(1) slot per channel
    assert buf.dropped_frames == 499

    items = await buf.pop_all(timeout=0.5)
    assert len(items) == 1
    ch, latest_blob = items[0]
    assert ch == "current_scan"
    assert isinstance(latest_blob, bytes)
    dec = decode_point_cloud_frame(latest_blob)
    assert dec.timestamp_ns == 499
    assert dec.xyz[0, 0] == pytest.approx(499.0)


@pytest.mark.asyncio
async def test_telemetry_hub_map_version_dedup_and_new_client_sync(tmp_path) -> None:
    settings = StudioSettings(data_roots=[tmp_path], mode_override="OFFLINE")
    hub = TelemetryHub(settings)
    hub.bind_loop(asyncio.get_running_loop())

    xyz = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], dtype="<f4")
    hub.publish_global_map(1000, xyz, version=1)
    assert hub.global_map_version == 1

    # New client connecting later immediately receives cached global_map
    client = hub.register_client()
    items = await client.pop_all(timeout=0.2)
    assert any(ch == "global_map" for ch, _ in items)

    # Publishing same version=1 is a no-op (does not re-broadcast!)
    hub.publish_global_map(2000, xyz, version=1)
    assert client.pending_count == 0

    # Publishing version=2 broadcasts immediately
    hub.publish_global_map(3000, xyz, version=2)
    items2 = await client.pop_all(timeout=0.2)
    assert len(items2) == 1 and items2[0][0] == "global_map"
    hub.unregister_client(client)
