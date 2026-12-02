"""Configuration and tool discovery for OmniCarto Studio backend."""

from __future__ import annotations

import os
import shutil
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional


def _default_workspace_root() -> Path:
    # omnicarto_web/backend/app/config.py -> repo root is 3 levels up
    return Path(__file__).resolve().parents[3]


def _find_binary(candidates: List[Path], fallback_cmd: str) -> Optional[Path]:
    for cand in candidates:
        if cand.is_file() and os.access(cand, os.X_OK):
            return cand
    found = shutil.which(fallback_cmd)
    return Path(found) if found else None


@dataclass
class StudioSettings:
    version: str = "0.1.0-w1"
    workspace_root: Path = field(default_factory=_default_workspace_root)
    data_roots: List[Path] = field(default_factory=list)
    config_roots: List[Path] = field(default_factory=list)
    map_roots: List[Path] = field(default_factory=list)
    cache_dir: Optional[Path] = None
    mode_override: Optional[str] = None  # "MOCK" | "OFFLINE" | "LIVE_ROS2" | None

    # Telemetry rate & point budget limits
    max_current_scan_points: int = 25000
    max_map_points: int = 250000
    telemetry_max_hz: float = 10.0

    # Discovered CLI tool paths (can be overridden in tests)
    config_validator_cli: Optional[Path] = None
    omap_cli: Optional[Path] = None
    offline_runner: Optional[Path] = None
    inspect_script: Optional[Path] = None
    evaluate_script: Optional[Path] = None

    def __post_init__(self) -> None:
        self.workspace_root = Path(os.path.realpath(self.workspace_root))

        if not self.data_roots:
            env_roots = os.environ.get("OMNICARTO_DATA_ROOTS", "").strip()
            if env_roots:
                self.data_roots = [
                    Path(os.path.realpath(os.path.expanduser(p)))
                    for p in env_roots.split(os.pathsep)
                    if p.strip()
                ]
            else:
                self.data_roots = [
                    Path(os.path.realpath(self.workspace_root / "config")),
                    Path(os.path.realpath(self.workspace_root / "dataset")),
                    Path(os.path.realpath(self.workspace_root / "maps")),
                    Path(os.path.realpath(self.workspace_root / "output")),
                ]
        else:
            self.data_roots = [Path(os.path.realpath(p)) for p in self.data_roots]

        if not self.config_roots:
            cfg_dir = Path(os.path.realpath(self.workspace_root / "config"))
            self.config_roots = [cfg_dir] if cfg_dir in self.data_roots else list(self.data_roots)
        else:
            self.config_roots = [Path(os.path.realpath(p)) for p in self.config_roots]

        if not self.map_roots:
            self.map_roots = list(self.data_roots)
        else:
            self.map_roots = [Path(os.path.realpath(p)) for p in self.map_roots]

        if self.cache_dir is None:
            self.cache_dir = self.workspace_root / "omnicarto_web" / ".cache"
        else:
            self.cache_dir = Path(os.path.realpath(self.cache_dir))

        if self.mode_override is None:
            env_mode = os.environ.get("OMNICARTO_WEB_MODE", "").strip().upper()
            if env_mode in ("MOCK", "OFFLINE", "LIVE_ROS2"):
                self.mode_override = env_mode

        ws = self.workspace_root
        if self.config_validator_cli is None:
            self.config_validator_cli = _find_binary(
                [
                    ws / "build" / "omnicarto_core" / "config_validator_cli",
                    ws / "build" / "omnicarto_core" / "omnicarto_core" / "config_validator_cli",
                    ws / "install" / "omnicarto_core" / "bin" / "config_validator_cli",
                    ws / "build" / "tools" / "config_validator_cli" / "config_validator_cli",
                ],
                "config_validator_cli",
            )
        if self.omap_cli is None:
            self.omap_cli = _find_binary(
                [
                    ws / "build" / "omnicarto_core" / "omap_cli",
                    ws / "build" / "omnicarto_core" / "omnicarto_core" / "omap_cli",
                    ws / "install" / "omnicarto_core" / "bin" / "omap_cli",
                    ws / "build" / "tools" / "omap_cli" / "omap_cli",
                ],
                "omap_cli",
            )
        if self.offline_runner is None:
            self.offline_runner = _find_binary(
                [
                    ws / "install" / "omnicarto_ros2" / "lib" / "omnicarto_ros2" / "offline_runner",
                    ws / "build" / "omnicarto_ros2" / "offline_runner",
                ],
                "offline_runner",
            )
        if self.inspect_script is None:
            cand = ws / "tools" / "dataset" / "inspect_and_convert_bag.py"
            self.inspect_script = cand if cand.is_file() else None
        if self.evaluate_script is None:
            cand = ws / "tools" / "benchmark" / "evaluate_and_plot.py"
            self.evaluate_script = cand if cand.is_file() else None
