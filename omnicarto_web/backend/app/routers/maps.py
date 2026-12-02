"""`.omap` map repository management: metadata scanning, SoA binary preview, crop & export."""

from __future__ import annotations

import asyncio
import hashlib
import os
import re
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
from urllib.parse import quote

import numpy as np
from fastapi import APIRouter, HTTPException, Query, Request, Response
from pydantic import BaseModel, Field

from ..binary_protocol import BinaryMsgType, encode_point_cloud_frame
from ..config import StudioSettings
from ..security import validate_path_in_roots

router = APIRouter(prefix="/api/maps", tags=["maps"])

# Module-level mtime caches keyed by (realpath, mtime_ns)
_INFO_CACHE: Dict[Tuple[str, int], Dict[str, Any]] = {}
_PREVIEW_CACHE: Dict[Tuple[str, int, float], bytes] = {}


def _map_id_for_path(real_path: str) -> str:
    return hashlib.sha1(real_path.encode("utf-8")).hexdigest()[:12]


def _scan_omap_files(settings: StudioSettings) -> Dict[str, Path]:
    found: Dict[str, Path] = {}
    for root in settings.map_roots:
        if not root.exists():
            continue
        for p in sorted(root.rglob("*.omap")):
            if not p.is_file():
                continue
            rp = os.path.realpath(str(p))
            found[_map_id_for_path(rp)] = Path(rp)
    return found


def _parse_omap_cli_info(stdout_text: str) -> Dict[str, Any]:
    info: Dict[str, Any] = {
        "format_version": None,
        "platform_type": "UNKNOWN",
        "map_frame_id": "map",
        "description": "",
        "has_geo_anchor": False,
        "geo_anchor_lla": None,
        "keyframes": 0,
        "edges": 0,
        "loops": 0,
        "submaps": 0,
        "total_points": 0,
        "descriptors": 0,
        "landmarks_6d": 0,
        "landmarks_3d": 0,
    }

    for line in stdout_text.splitlines():
        line = line.strip()
        if m := re.match(r"Format Version\s*:\s*v(\d+)", line):
            info["format_version"] = int(m.group(1))
        elif m := re.match(r"Platform Profile\s*:\s*(\S+)", line):
            info["platform_type"] = m.group(1)
        elif m := re.match(r"Map Frame ID\s*:\s*(.+)", line):
            info["map_frame_id"] = m.group(1).strip()
        elif m := re.match(r"Description\s*:\s*(.+)", line):
            desc = m.group(1).strip()
            info["description"] = "" if desc == "(none)" else desc
        elif m := re.match(r"GeoAnchor Locked\s*:\s*(YES|NO)", line):
            info["has_geo_anchor"] = m.group(1) == "YES"
        elif m := re.match(
            r"WGS84 Origin LLA\s*:\s*\[([-\d.]+)\s*deg,\s*([-\d.]+)\s*deg,\s*([-\d.]+)\s*m\]",
            line,
        ):
            info["geo_anchor_lla"] = {
                "lat_deg": float(m.group(1)),
                "lon_deg": float(m.group(2)),
                "alt_m": float(m.group(3)),
            }
        elif m := re.match(r"Keyframes\s*:\s*(\d+)", line):
            info["keyframes"] = int(m.group(1))
        elif m := re.match(r"PoseGraph Edges\s*:\s*(\d+)\s*\(Loops:\s*(\d+)\)", line):
            info["edges"] = int(m.group(1))
            info["loops"] = int(m.group(2))
        elif m := re.match(r"Submaps\s*:\s*(\d+)", line):
            info["submaps"] = int(m.group(1))
        elif m := re.match(r"Total 3D Points\s*:\s*(\d+)", line):
            info["total_points"] = int(m.group(1))
        elif m := re.match(r"Descriptors\s*:\s*(\d+)", line):
            info["descriptors"] = int(m.group(1))
        elif m := re.match(r"Landmarks \(6D/3D\)\s*:\s*(\d+)\s*/\s*(\d+)", line):
            info["landmarks_6d"] = int(m.group(1))
            info["landmarks_3d"] = int(m.group(2))

    return info


async def _get_omap_metadata(settings: StudioSettings, path: Path) -> Dict[str, Any]:
    st = path.stat()
    rp = str(path)
    cache_key = (rp, st.st_mtime_ns)
    if cache_key in _INFO_CACHE:
        return _INFO_CACHE[cache_key]

    meta: Dict[str, Any] = {
        "map_id": _map_id_for_path(rp),
        "name": path.name,
        "path": rp,
        "size_bytes": st.st_size,
        "mtime": st.st_mtime,
    }

    cli = settings.omap_cli
    if cli is not None and cli.is_file():
        proc = await asyncio.create_subprocess_exec(
            str(cli),
            "info",
            rp,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.PIPE,
        )
        out_b, err_b = await proc.communicate()
        if proc.returncode == 0:
            meta.update(_parse_omap_cli_info(out_b.decode("utf-8", errors="replace")))
        else:
            meta["parse_error"] = err_b.decode("utf-8", errors="replace").strip()
    else:
        meta["parse_error"] = "omap_cli binary not found."

    _INFO_CACHE[cache_key] = meta
    return meta


def _parse_ascii_pcd_xyz_intensity(pcd_path: Path) -> Tuple[np.ndarray, Optional[np.ndarray]]:
    """Parse ASCII PCD exported by `omap_cli export_pcd` into float32 (N,3) xyz and optional intensity."""
    fields: List[str] = []
    data_start = 0
    lines = pcd_path.read_text(encoding="utf-8", errors="replace").splitlines()
    for idx, line in enumerate(lines):
        if line.startswith("FIELDS "):
            fields = line.split()[1:]
        elif line.startswith("DATA "):
            data_start = idx + 1
            break

    if not fields or data_start >= len(lines):
        return np.empty((0, 3), dtype="<f4"), None

    rows = []
    for line in lines[data_start:]:
        s = line.strip()
        if not s:
            continue
        parts = s.split()
        if len(parts) >= 3:
            rows.append([float(v) for v in parts[: len(fields)]])
    if not rows:
        return np.empty((0, 3), dtype="<f4"), None

    arr = np.asarray(rows, dtype="<f4")
    xi = fields.index("x") if "x" in fields else 0
    yi = fields.index("y") if "y" in fields else 1
    zi = fields.index("z") if "z" in fields else 2
    xyz = arr[:, [xi, yi, zi]].astype("<f4")
    intensity = (
        arr[:, fields.index("intensity")].astype("<f4")
        if "intensity" in fields and arr.shape[1] > fields.index("intensity")
        else None
    )
    return xyz, intensity


class CropMapRequest(BaseModel):
    output_path: str
    min_bound: List[float] = Field(..., min_length=3, max_length=3)
    max_bound: List[float] = Field(..., min_length=3, max_length=3)


class ExportMapRequest(BaseModel):
    output_path: str
    color_mode: str = Field(default="elevation", description="elevation or intensity")
    voxel_leaf_m: float = Field(default=0.0, ge=0.0)
    binary: bool = Field(default=True)


@router.get("")
async def list_maps(request: Request) -> Dict[str, Any]:
    settings: StudioSettings = request.app.state.settings
    omap_files = _scan_omap_files(settings)
    items = []
    for path in omap_files.values():
        items.append(await _get_omap_metadata(settings, path))
    return {"maps": items, "count": len(items)}


@router.get("/{map_id}/preview")
async def preview_map_binary(
    map_id: str,
    request: Request,
    voxel_leaf_m: float = Query(default=0.5, ge=0.05, le=5.0),
) -> Response:
    settings: StudioSettings = request.app.state.settings
    omap_files = _scan_omap_files(settings)
    if map_id not in omap_files:
        raise HTTPException(status_code=404, detail=f"Map '{map_id}' not found.")

    path = omap_files[map_id]
    st = path.stat()
    cache_key = (str(path), st.st_mtime_ns, round(voxel_leaf_m, 3))
    if cache_key in _PREVIEW_CACHE:
        return Response(content=_PREVIEW_CACHE[cache_key], media_type="application/octet-stream")

    cli = settings.omap_cli
    if cli is None or not cli.is_file():
        raise HTTPException(status_code=503, detail="omap_cli binary not found.")

    assert settings.cache_dir is not None
    settings.cache_dir.mkdir(parents=True, exist_ok=True)
    tmp_pcd = settings.cache_dir / f"preview_{map_id}_{st.st_mtime_ns}_{voxel_leaf_m:.2f}.pcd"

    proc = await asyncio.create_subprocess_exec(
        str(cli),
        "export_pcd",
        str(path),
        str(tmp_pcd),
        "--color",
        "intensity",
        "--voxel",
        f"{voxel_leaf_m:.3f}",
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.PIPE,
    )
    _, err_b = await proc.communicate()
    if proc.returncode != 0 or not tmp_pcd.is_file():
        raise HTTPException(
            status_code=500,
            detail=f"omap_cli preview export failed: {err_b.decode('utf-8', errors='replace')}",
        )

    try:
        xyz, intensity = _parse_ascii_pcd_xyz_intensity(tmp_pcd)
    finally:
        try:
            tmp_pcd.unlink(missing_ok=True)
        except OSError:
            pass

    blob = encode_point_cloud_frame(
        BinaryMsgType.PRIOR_MAP,
        time.time_ns(),
        xyz,
        intensity=intensity,
        max_points=settings.max_map_points,
    )
    _PREVIEW_CACHE[cache_key] = blob
    return Response(content=blob, media_type="application/octet-stream")


@router.post("/{map_id}/crop")
async def crop_map(map_id: str, body: CropMapRequest, request: Request) -> Dict[str, Any]:
    settings: StudioSettings = request.app.state.settings
    omap_files = _scan_omap_files(settings)
    if map_id not in omap_files:
        raise HTTPException(status_code=404, detail=f"Map '{map_id}' not found.")

    src_path = omap_files[map_id]
    dst_path = validate_path_in_roots(body.output_path, settings.data_roots, must_exist=False)
    dst_path.parent.mkdir(parents=True, exist_ok=True)

    if any(mn > mx for mn, mx in zip(body.min_bound, body.max_bound)):
        raise HTTPException(status_code=400, detail="min_bound must be <= max_bound on all axes.")

    cli = settings.omap_cli
    if cli is None or not cli.is_file():
        raise HTTPException(status_code=503, detail="omap_cli binary not found.")

    cmd = [
        str(cli),
        "crop",
        str(src_path),
        str(dst_path),
        "--min",
        *(str(v) for v in body.min_bound),
        "--max",
        *(str(v) for v in body.max_bound),
    ]
    proc = await asyncio.create_subprocess_exec(
        *cmd, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE
    )
    out_b, err_b = await proc.communicate()
    if proc.returncode != 0:
        raise HTTPException(
            status_code=500,
            detail=f"omap_cli crop failed: {err_b.decode('utf-8', errors='replace')}",
        )

    meta = await _get_omap_metadata(settings, dst_path)
    return {
        "success": True,
        "message": out_b.decode("utf-8", errors="replace").strip(),
        "map": meta,
    }


@router.post("/{map_id}/export")
async def export_map(map_id: str, body: ExportMapRequest, request: Request) -> Dict[str, Any]:
    settings: StudioSettings = request.app.state.settings
    omap_files = _scan_omap_files(settings)
    if map_id not in omap_files:
        raise HTTPException(status_code=404, detail=f"Map '{map_id}' not found.")

    if body.color_mode not in ("elevation", "intensity"):
        raise HTTPException(status_code=400, detail="color_mode must be 'elevation' or 'intensity'.")

    src_path = omap_files[map_id]
    dst_path = validate_path_in_roots(body.output_path, settings.data_roots, must_exist=False)
    dst_path.parent.mkdir(parents=True, exist_ok=True)

    cli = settings.omap_cli
    if cli is None or not cli.is_file():
        raise HTTPException(status_code=503, detail="omap_cli binary not found.")

    cmd = [
        str(cli),
        "export_pcd",
        str(src_path),
        str(dst_path),
        "--color",
        body.color_mode,
    ]
    if body.voxel_leaf_m > 0.0:
        cmd.extend(["--voxel", f"{body.voxel_leaf_m:.4f}"])
    if body.binary:
        cmd.append("--binary")

    proc = await asyncio.create_subprocess_exec(
        *cmd, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE
    )
    out_b, err_b = await proc.communicate()
    if proc.returncode != 0:
        raise HTTPException(
            status_code=500,
            detail=f"omap_cli export_pcd failed: {err_b.decode('utf-8', errors='replace')}",
        )

    return {
        "success": True,
        "path": str(dst_path),
        "size_bytes": dst_path.stat().st_size if dst_path.exists() else 0,
        "download_url": f"/api/fs/file?path={quote(str(dst_path))}",
        "message": out_b.decode("utf-8", errors="replace").strip(),
    }
