"""Async offline job endpoints (inspect, offline_run, evaluate) and sandboxed filesystem browser."""

from __future__ import annotations

import json
import os
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional
from urllib.parse import quote

from fastapi import APIRouter, HTTPException, Query, Request
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field

from ..config import StudioSettings
from ..job_manager import JobManager, JobRecord
from ..security import validate_path_in_roots

router = APIRouter(tags=["jobs_and_fs"])


def _python_for_tools() -> str:
    return "/usr/bin/python3" if os.path.isfile("/usr/bin/python3") else sys.executable


def _build_ros2_subprocess_env(settings: StudioSettings) -> Dict[str, str]:
    """Ensure ROS 2 & workspace shared libraries (`libomnicarto_ros2_component.so`, `rosbag2_storage`)
    are always discoverable even if the user launched OmniCarto Studio without sourcing setup.bash.
    """
    env = dict(os.environ)
    ws = settings.workspace_root

    lib_dirs: List[str] = []
    ament_dirs: List[str] = []

    for pkg in ("omnicarto_ros2", "omnicarto_core"):
        pkg_root = ws / "install" / pkg
        pkg_lib = pkg_root / "lib"
        if pkg_lib.is_dir():
            lib_dirs.append(str(pkg_lib))
        if pkg_root.is_dir():
            ament_dirs.append(str(pkg_root))

    for distro in ("humble", "jazzy", "iron", "foxy"):
        ros_root = Path(f"/opt/ros/{distro}")
        ros_lib = ros_root / "lib"
        if ros_lib.is_dir():
            lib_dirs.append(str(ros_lib))
            ros_arch_lib = ros_lib / "x86_64-linux-gnu"
            if ros_arch_lib.is_dir():
                lib_dirs.append(str(ros_arch_lib))
            ament_dirs.append(str(ros_root))
            break

    if lib_dirs:
        prev_ld = env.get("LD_LIBRARY_PATH", "")
        env["LD_LIBRARY_PATH"] = os.pathsep.join(lib_dirs + ([prev_ld] if prev_ld else []))
    if ament_dirs:
        prev_ament = env.get("AMENT_PREFIX_PATH", "")
        env["AMENT_PREFIX_PATH"] = os.pathsep.join(
            ament_dirs + ([prev_ament] if prev_ament else [])
        )
    return env


def _parse_inspect_report(logs: List[str]) -> Dict[str, Any]:
    raw_text = "\n".join(logs)
    warnings: List[str] = []
    suggested_patches: Dict[str, Any] = {}
    topics: List[Dict[str, Any]] = []

    for line in logs:
        if "[WARN" in line or "WARN:" in line:
            warnings.append(line)
        if "invert_accel: true" in line:
            suggested_patches["sensors.imu.invert_accel"] = True
        if "imu_acc_unit_is_g: true" in line:
            suggested_patches["sensors.imu.imu_acc_unit_is_g"] = True
        if 'point_time_reference: "start"' in line:
            suggested_patches["sensors.lidars[0].point_time_reference"] = "start"
        elif 'point_time_reference: "end"' in line:
            suggested_patches["sensors.lidars[0].point_time_reference"] = "end"

        m_topic = re.match(
            r"^\s*(/\S+)\s+(\S+/\S+)\s+(\d+)\s+([\d.]+)\s+([\d.]+)\s*$",
            line,
        )
        if m_topic:
            topics.append(
                {
                    "topic": m_topic.group(1),
                    "type": m_topic.group(2),
                    "count": int(m_topic.group(3)),
                    "duration_sec": float(m_topic.group(4)),
                    "rate_hz": float(m_topic.group(5)),
                }
            )

    return {
        "topics": topics,
        "warnings": warnings,
        "suggested_patches": suggested_patches,
        "raw_report": raw_text,
    }


class InspectJobRequest(BaseModel):
    bag_path: str


class OfflineRunJobRequest(BaseModel):
    bag_path: str
    config_path: str
    mode: str = Field(default="mapping", description="mapping or localization")
    input_omap: str = ""
    output_omap: str = ""
    output_tum: str = ""
    export_viz_mcap: str = ""
    output_stats_json: str = ""
    sort_window_sec: float = Field(default=1.0, gt=0.0)


class EvaluateJobRequest(BaseModel):
    est_tum: str
    gt_tum: str = ""
    stats_json: str = ""
    out_dir: str


@router.post("/api/jobs/inspect")
async def start_inspect_job(body: InspectJobRequest, request: Request) -> Dict[str, Any]:
    settings: StudioSettings = request.app.state.settings
    jobs: JobManager = request.app.state.jobs

    safe_bag = validate_path_in_roots(body.bag_path, settings.data_roots, must_exist=True)
    script = settings.inspect_script
    if script is None or not script.is_file():
        raise HTTPException(status_code=503, detail="inspect_and_convert_bag.py not found.")

    cmd = [_python_for_tools(), str(script), str(safe_bag)]
    rec = await jobs.start_subprocess_job(
        "inspect",
        cmd,
        cwd=str(settings.workspace_root),
        on_complete=lambda r: _parse_inspect_report(r.logs),
    )
    return rec.to_summary_dict()


@router.post("/api/jobs/offline_run")
async def start_offline_run_job(body: OfflineRunJobRequest, request: Request) -> Dict[str, Any]:
    settings: StudioSettings = request.app.state.settings
    jobs: JobManager = request.app.state.jobs

    runner = settings.offline_runner
    if runner is None or not runner.is_file():
        raise HTTPException(status_code=503, detail="offline_runner binary not found.")

    safe_bag = validate_path_in_roots(body.bag_path, settings.data_roots, must_exist=True)
    safe_cfg = validate_path_in_roots(
        body.config_path, settings.data_roots, must_exist=True, must_be_file=True
    )

    mode = body.mode.strip().lower()
    if mode not in ("mapping", "localization"):
        raise HTTPException(status_code=400, detail="mode must be 'mapping' or 'localization'.")

    cmd = [
        str(runner),
        "--bag",
        str(safe_bag),
        "--config",
        str(safe_cfg),
        "--mode",
        mode,
        "--sort_window_sec",
        f"{body.sort_window_sec:.3f}",
    ]

    artifacts: Dict[str, str] = {}
    if body.input_omap.strip():
        safe_in = validate_path_in_roots(
            body.input_omap, settings.data_roots, must_exist=True, must_be_file=True
        )
        cmd.extend(["--input-omap", str(safe_in)])
    if body.output_omap.strip():
        safe_out = validate_path_in_roots(body.output_omap, settings.data_roots, must_exist=False)
        safe_out.parent.mkdir(parents=True, exist_ok=True)
        cmd.extend(["--output-omap", str(safe_out)])
        artifacts["output_omap"] = str(safe_out)
    if body.output_tum.strip():
        safe_tum = validate_path_in_roots(body.output_tum, settings.data_roots, must_exist=False)
        safe_tum.parent.mkdir(parents=True, exist_ok=True)
        cmd.extend(["--output-tum", str(safe_tum)])
        artifacts["output_tum"] = str(safe_tum)
    if body.export_viz_mcap.strip():
        safe_mcap = validate_path_in_roots(
            body.export_viz_mcap, settings.data_roots, must_exist=False
        )
        safe_mcap.parent.mkdir(parents=True, exist_ok=True)
        cmd.extend(["--export_viz_mcap", str(safe_mcap)])
        artifacts["export_viz_mcap"] = str(safe_mcap)
    stats_path: Optional[Path] = None
    if body.output_stats_json.strip():
        stats_path = validate_path_in_roots(
            body.output_stats_json, settings.data_roots, must_exist=False
        )
        stats_path.parent.mkdir(parents=True, exist_ok=True)
        cmd.extend(["--output_stats_json", str(stats_path)])
        artifacts["output_stats_json"] = str(stats_path)

    def _on_done(_rec: JobRecord) -> Dict[str, Any]:
        out: Dict[str, Any] = {"artifacts": artifacts}
        if stats_path is not None and stats_path.is_file():
            try:
                out["stats"] = json.loads(stats_path.read_text(encoding="utf-8"))
            except Exception:
                pass
        return out

    rec = await jobs.start_subprocess_job(
        "offline_run",
        cmd,
        cwd=str(settings.workspace_root),
        env=_build_ros2_subprocess_env(settings),
        on_complete=_on_done,
    )
    return rec.to_summary_dict()


@router.post("/api/jobs/evaluate")
async def start_evaluate_job(body: EvaluateJobRequest, request: Request) -> Dict[str, Any]:
    settings: StudioSettings = request.app.state.settings
    jobs: JobManager = request.app.state.jobs

    script = settings.evaluate_script
    if script is None or not script.is_file():
        raise HTTPException(status_code=503, detail="evaluate_and_plot.py not found.")

    safe_est = validate_path_in_roots(
        body.est_tum, settings.data_roots, must_exist=True, must_be_file=True
    )
    safe_out_dir = validate_path_in_roots(body.out_dir, settings.data_roots, must_exist=False)
    safe_out_dir.mkdir(parents=True, exist_ok=True)

    cmd = [_python_for_tools(), str(script), "--est", str(safe_est), "--out-dir", str(safe_out_dir)]
    if body.gt_tum.strip():
        safe_gt = validate_path_in_roots(
            body.gt_tum, settings.data_roots, must_exist=True, must_be_file=True
        )
        cmd.extend(["--gt", str(safe_gt)])
    if body.stats_json.strip():
        safe_stats = validate_path_in_roots(
            body.stats_json, settings.data_roots, must_exist=True, must_be_file=True
        )
        cmd.extend(["--stats", str(safe_stats)])

    def _on_done(_rec: JobRecord) -> Dict[str, Any]:
        report_md_path = safe_out_dir / "report.md"
        report_md = (
            report_md_path.read_text(encoding="utf-8") if report_md_path.is_file() else ""
        )
        images = [
            {
                "name": p.name,
                "path": str(p),
                "url": f"/api/fs/file?path={quote(str(p))}",
            }
            for p in sorted(safe_out_dir.glob("*.png"))
        ]
        return {
            "out_dir": str(safe_out_dir),
            "report_md": report_md,
            "images": images,
        }

    rec = await jobs.start_subprocess_job(
        "evaluate",
        cmd,
        cwd=str(settings.workspace_root),
        on_complete=_on_done,
    )
    return rec.to_summary_dict()


@router.get("/api/jobs")
async def list_jobs(request: Request) -> Dict[str, Any]:
    jobs: JobManager = request.app.state.jobs
    items = jobs.list_jobs()
    return {"jobs": items, "count": len(items)}


@router.get("/api/jobs/{job_id}")
async def get_job(job_id: str, request: Request) -> Dict[str, Any]:
    jobs: JobManager = request.app.state.jobs
    rec = jobs.get_job(job_id)
    if rec is None:
        raise HTTPException(status_code=404, detail=f"Job '{job_id}' not found.")
    return rec.to_detail_dict()


@router.post("/api/jobs/{job_id}/cancel")
async def cancel_job(job_id: str, request: Request) -> Dict[str, Any]:
    jobs: JobManager = request.app.state.jobs
    rec = await jobs.cancel_job(job_id)
    if rec is None:
        raise HTTPException(status_code=404, detail=f"Job '{job_id}' not found.")
    return rec.to_summary_dict()


@router.get("/api/fs/browse")
async def browse_filesystem(
    request: Request,
    path: Optional[str] = Query(default=None, description="Directory path inside OMNICARTO_DATA_ROOTS"),
) -> Dict[str, Any]:
    settings: StudioSettings = request.app.state.settings
    if not path:
        return {
            "path": "",
            "roots": [str(r) for r in settings.data_roots],
            "entries": [
                {
                    "name": r.name or str(r),
                    "path": str(r),
                    "is_dir": True,
                    "exists": r.exists(),
                }
                for r in settings.data_roots
            ],
        }

    safe_dir = validate_path_in_roots(path, settings.data_roots, must_exist=True, must_be_dir=True)
    entries: List[Dict[str, Any]] = []
    for child in sorted(safe_dir.iterdir(), key=lambda p: (not p.is_dir(), p.name.lower())):
        try:
            st = child.stat()
            entries.append(
                {
                    "name": child.name,
                    "path": os.path.realpath(str(child)),
                    "is_dir": child.is_dir(),
                    "size_bytes": 0 if child.is_dir() else st.st_size,
                    "mtime": st.st_mtime,
                }
            )
        except OSError:
            continue

    return {
        "path": str(safe_dir),
        "entries": entries,
        "count": len(entries),
    }


@router.get("/api/fs/file")
async def download_whitelisted_file(
    request: Request,
    path: str = Query(..., description="File path inside OMNICARTO_DATA_ROOTS"),
) -> FileResponse:
    settings: StudioSettings = request.app.state.settings
    safe_file = validate_path_in_roots(
        path, settings.data_roots, must_exist=True, must_be_file=True
    )
    return FileResponse(path=str(safe_file), filename=safe_file.name)
