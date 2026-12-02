"""End-to-end tests for MOCK mode REST APIs, lifecycle, relocalization, WS telemetry & job cancel."""

from __future__ import annotations

import asyncio
import json
import sys
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from app.binary_protocol import BinaryMsgType, decode_point_cloud_frame
from app.config import StudioSettings
from app.job_manager import JobManager
from app.main import create_app


def _make_mock_client(tmp_path: Path) -> TestClient:
    settings = StudioSettings(
        data_roots=[tmp_path],
        config_roots=[tmp_path],
        map_roots=[tmp_path],
        cache_dir=tmp_path / ".cache",
        mode_override="MOCK",
    )
    app = create_app(settings)
    return TestClient(app)


def test_mock_system_lifecycle_and_services(tmp_path: Path) -> None:
    with _make_mock_client(tmp_path) as client:
        # 1. System status
        st = client.get("/api/system/status")
        assert st.status_code == 200
        data = st.json()
        assert data["mode"] == "MOCK"
        assert data["lifecycle_state"] == "active"
        assert data["slam_mode"] == "MAPPING"

        # 2. Lifecycle transitions: active -> deactivate -> cleanup -> configure -> activate
        assert client.post("/api/ros/lifecycle/deactivate").json()["lifecycle_state"] == "inactive"
        assert client.post("/api/ros/lifecycle/cleanup").json()["lifecycle_state"] == "unconfigured"
        # Invalid transition from unconfigured -> activate must fail with 409
        assert client.post("/api/ros/lifecycle/activate").status_code == 409
        assert client.post("/api/ros/lifecycle/configure").json()["lifecycle_state"] == "inactive"
        assert client.post("/api/ros/lifecycle/activate").json()["lifecycle_state"] == "active"

        # 3. Save map (within allowed data root)
        r_save = client.post(
            "/api/ros/save_map",
            json={"omap_path": str(tmp_path / "out.omap"), "run_final_ba": True},
        )
        assert r_save.status_code == 200
        assert r_save.json()["success"] is True

        # 4. Switch mode to PURE_LOCALIZATION
        r_sw = client.post(
            "/api/ros/switch_mode",
            json={"target_mode": "PURE_LOCALIZATION", "map_path": str(tmp_path / "prior.omap")},
        )
        assert r_sw.status_code == 200
        assert r_sw.json()["slam_mode"] == "PURE_LOCALIZATION"

        # 5. Manual & automatic relocalization
        r_reloc_auto = client.post("/api/ros/trigger_relocalization", json={})
        assert r_reloc_auto.status_code == 200
        assert r_reloc_auto.json()["success"] is True

        r_reloc_man = client.post(
            "/api/ros/trigger_relocalization",
            json={"initial_pose": {"x": 2.5, "y": -1.0, "z": 0.5, "yaw": 1.57}},
        )
        assert r_reloc_man.status_code == 200
        assert r_reloc_man.json()["strategy"] == "manual prior"


def test_mock_websocket_telemetry_binary_and_json(tmp_path: Path) -> None:
    with _make_mock_client(tmp_path) as client:
        got_scan = False
        got_map = False
        got_json = False

        with client.websocket_connect("/ws/telemetry") as ws:
            for _ in range(15):
                msg = ws.receive()
                if "bytes" in msg and msg["bytes"] is not None:
                    dec = decode_point_cloud_frame(msg["bytes"])
                    if dec.msg_type == BinaryMsgType.CURRENT_SCAN:
                        assert dec.point_count > 0
                        assert dec.has_intensity
                        assert dec.has_sensor_id
                        assert dec.sensor_id is not None
                        # Verify dual-LiDAR sensor_ids (0 and 1)
                        assert set(dec.sensor_id.tolist()) == {0, 1}
                        got_scan = True
                    elif dec.msg_type == BinaryMsgType.GLOBAL_MAP:
                        assert dec.point_count > 0
                        got_map = True
                elif "text" in msg and msg["text"] is not None:
                    obj = json.loads(msg["text"])
                    if obj.get("type") == "telemetry":
                        d = obj["data"]
                        assert "pose" in d
                        assert "health_state" in d
                        assert len(d["degeneracy"]["eigenvalues"]) == 6
                        assert len(d["lidars"]) == 2
                        assert "rtk" in d
                        assert "timings" in d
                        got_json = True
                if got_scan and got_map and got_json:
                    break

        assert got_scan and got_map and got_json


def test_offline_mode_graceful_degradation(tmp_path: Path) -> None:
    settings = StudioSettings(
        data_roots=[tmp_path],
        config_roots=[tmp_path],
        map_roots=[tmp_path],
        mode_override="OFFLINE",
    )
    app = create_app(settings)
    with TestClient(app) as client:
        st = client.get("/api/system/status").json()
        assert st["mode"] == "OFFLINE"
        assert st["ros_connected"] is False
        # Live ROS control returns 503 gracefully
        assert client.post("/api/ros/lifecycle/activate").status_code == 503
        # Offline browsing & maps listing remain 100% available
        assert client.get("/api/fs/browse").status_code == 200
        assert client.get("/api/maps").status_code == 200


@pytest.mark.asyncio
async def test_async_job_progress_and_clean_cancellation() -> None:
    mgr = JobManager()

    # Start a long-running Python child that prints progress lines and sleeps
    code = (
        "import sys, time\n"
        "print('[====> ] 25.0% | 12.5x realtime | Frames: 120 | Loops: 2', flush=True)\n"
        "time.sleep(30)\n"
    )
    rec = await mgr.start_subprocess_job("offline_run", [sys.executable, "-c", code])

    # Wait briefly until progress line is parsed
    for _ in range(30):
        if rec.progress_pct >= 25.0:
            break
        await asyncio.sleep(0.05)

    assert rec.status == "RUNNING"
    assert rec.progress_pct == pytest.approx(25.0)
    assert rec.realtime_factor == pytest.approx(12.5)
    assert rec.processed_frames == 120
    assert rec.loops_closed == 2

    # Cancel cleanly via process-group SIGTERM
    cancelled = await mgr.cancel_job(rec.job_id, grace_sec=1.0)
    assert cancelled is not None
    assert cancelled.status == "CANCELLED"
    assert cancelled.finished_at is not None
