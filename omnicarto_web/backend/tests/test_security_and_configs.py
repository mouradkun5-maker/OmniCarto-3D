"""Security sandbox (path traversal 403) and C++ config_validator_cli atomic save tests."""

from __future__ import annotations

from pathlib import Path

from fastapi.testclient import TestClient

from app.config import StudioSettings
from app.main import create_app


VALID_YAML = """\
platform:
  type: "UGV"
  base_frame_id: "base_link"
sensors:
  imu:
    sensor_id: 0
    frame_id: "imu_link"
    rate_hz: 100.0
    gravity_norm_mps2: 9.81
    accel_noise_cov: {diagonal: [5.0e-3, 5.0e-3, 5.0e-3]}
    gyro_noise_cov: {diagonal: [5.0e-4, 5.0e-4, 5.0e-4]}
    accel_bias_rw_cov: {diagonal: [1.0e-5, 1.0e-5, 1.0e-5]}
    gyro_bias_rw_cov: {diagonal: [1.0e-6, 1.0e-6, 1.0e-6]}
  lidars:
    - sensor_id: 0
      name: "lidar0"
      scan_rate_hz: 10.0
      extrinsic:
        parent_frame: "imu_link"
        child_frame: "lidar0"
        rotation: {w: 1.0, x: 0.0, y: 0.0, z: 0.0}
        translation: [0.0, 0.0, 0.25]
algorithm:
  mode: "MAPPING"
"""

INVALID_YAML = """\
platform:
  type: "UGV"
sensors:
  imu:
    rate_hz: 100.0
    accel_noise_cov: {diagonal: [-1.0, 0.01, 0.01]}
  lidars:
    - sensor_id: 0
      name: "l0"
      scan_rate_hz: 10.0
      extrinsic:
        parent_frame: "imu_link"
        child_frame: "lidar0"
        rotation: {w: 2.0, x: 0.0, y: 0.0, z: 0.0}
        translation: [0.0, 0.0, 0.2]
    - sensor_id: 0
      name: "l1"
      scan_rate_hz: 10.0
      extrinsic:
        parent_frame: "imu_link"
        child_frame: "lidar1"
        rotation: {w: 1.0, x: 0.0, y: 0.0, z: 0.0}
        translation: [0.0, 0.0, 0.3]
algorithm:
  mode: "MAPPING"
"""


def _make_client(tmp_path: Path, mode: str = "OFFLINE") -> TestClient:
    cfg_dir = tmp_path / "configs"
    cfg_dir.mkdir(parents=True, exist_ok=True)
    settings = StudioSettings(
        data_roots=[tmp_path],
        config_roots=[cfg_dir],
        map_roots=[tmp_path],
        cache_dir=tmp_path / ".cache",
        mode_override=mode,
    )
    app = create_app(settings)
    return TestClient(app)


def test_path_traversal_blocked_with_403(tmp_path: Path) -> None:
    with _make_client(tmp_path, mode="MOCK") as client:
        # Traversal on config read
        r1 = client.get("/api/configs/read", params={"path": "../../etc/passwd"})
        assert r1.status_code == 403

        # Absolute outside-root path on fs browse & file download
        r2 = client.get("/api/fs/browse", params={"path": "/etc"})
        assert r2.status_code == 403

        r3 = client.get("/api/fs/file", params={"path": "/etc/passwd"})
        assert r3.status_code == 403

        # Traversal on config save
        r4 = client.post(
            "/api/configs/save",
            json={"path": str(tmp_path / "../../tmp/evil.yaml"), "yaml_text": VALID_YAML},
        )
        assert r4.status_code == 403

        # Traversal on ROS save_map
        r5 = client.post(
            "/api/ros/save_map",
            json={"omap_path": "../../etc/evil.omap"},
        )
        assert r5.status_code == 403


def test_config_validate_and_atomic_save_with_backup(tmp_path: Path) -> None:
    cfg_file = tmp_path / "configs" / "robot.yaml"
    cfg_file.parent.mkdir(parents=True, exist_ok=True)
    cfg_file.write_text(VALID_YAML, encoding="utf-8")

    with _make_client(tmp_path, mode="OFFLINE") as client:
        # 1. Validate invalid YAML via C++ config_validator_cli
        r_bad = client.post("/api/configs/validate", json={"yaml_text": INVALID_YAML})
        assert r_bad.status_code == 200
        body_bad = r_bad.json()
        assert body_bad["valid"] is False
        fields = {e["field"] for e in body_bad["errors"]}
        assert "sensors.imu.accel_noise_cov" in fields
        assert "sensors.lidars[0].extrinsic.rotation" in fields
        assert "sensors.lidars[1].sensor_id" in fields

        # 2. Attempt to save invalid YAML -> MUST return 422 and NOT overwrite original file!
        r_save_bad = client.post(
            "/api/configs/save",
            json={"path": str(cfg_file), "yaml_text": INVALID_YAML},
        )
        assert r_save_bad.status_code == 422
        assert cfg_file.read_text(encoding="utf-8") == VALID_YAML
        assert not Path(f"{cfg_file}.bak").exists()

        # 3. Save valid updated YAML -> 200, atomic replace, `.bak` contains original content!
        updated_yaml = VALID_YAML.replace("rate_hz: 100.0", "rate_hz: 200.0")
        r_save_ok = client.post(
            "/api/configs/save",
            json={"path": str(cfg_file), "yaml_text": updated_yaml},
        )
        assert r_save_ok.status_code == 200
        save_data = r_save_ok.json()
        assert save_data["saved"] is True
        assert save_data["validation"]["valid"] is True
        assert save_data["validation"]["summary"]["imu_rate_hz"] == 200.0

        bak_file = Path(f"{cfg_file}.bak")
        assert bak_file.is_file()
        assert bak_file.read_text(encoding="utf-8") == VALID_YAML
        assert cfg_file.read_text(encoding="utf-8") == updated_yaml
