"""YAML configuration management, C++ pre-validation, and atomic backup save endpoints."""

from __future__ import annotations

import asyncio
import json
from pathlib import Path
from typing import Any, Dict, List, Optional

import yaml
from fastapi import APIRouter, HTTPException, Query, Request
from pydantic import BaseModel

from ..config import StudioSettings
from ..security import atomic_write_text_with_backup, validate_path_in_roots

router = APIRouter(prefix="/api/configs", tags=["configs"])


class ValidateConfigRequest(BaseModel):
    yaml_text: Optional[str] = None
    path: Optional[str] = None


class SaveConfigRequest(BaseModel):
    path: str
    yaml_text: str


async def run_config_validator_stdin(settings: StudioSettings, yaml_text: str) -> Dict[str, Any]:
    """Run C++ `config_validator_cli --stdin` and return parsed JSON result."""
    cli = settings.config_validator_cli
    if cli is None or not cli.is_file():
        raise HTTPException(
            status_code=503,
            detail="config_validator_cli binary not found. Please build omnicarto_core first.",
        )

    proc = await asyncio.create_subprocess_exec(
        str(cli),
        "--stdin",
        stdin=asyncio.subprocess.PIPE,
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.PIPE,
    )
    stdout_bytes, stderr_bytes = await proc.communicate(yaml_text.encode("utf-8"))
    raw_out = stdout_bytes.decode("utf-8", errors="replace").strip()
    if not raw_out:
        err_msg = stderr_bytes.decode("utf-8", errors="replace").strip()
        raise HTTPException(
            status_code=500,
            detail=f"config_validator_cli produced empty output (rc={proc.returncode}): {err_msg}",
        )
    try:
        return json.loads(raw_out)
    except json.JSONDecodeError as ex:
        raise HTTPException(
            status_code=500,
            detail=f"config_validator_cli returned invalid JSON: {ex} ({raw_out[:200]})",
        )


@router.get("")
async def list_configs(request: Request) -> Dict[str, Any]:
    settings: StudioSettings = request.app.state.settings
    items: List[Dict[str, Any]] = []
    seen = set()

    for root in settings.config_roots:
        if not root.exists():
            continue
        for ext in ("*.yaml", "*.yml"):
            for p in sorted(root.rglob(ext)):
                rp = str(p.resolve())
                if rp in seen or not p.is_file():
                    continue
                seen.add(rp)
                st = p.stat()
                items.append(
                    {
                        "name": p.name,
                        "path": rp,
                        "rel_path": str(p.relative_to(root)),
                        "size_bytes": st.st_size,
                        "mtime": st.st_mtime,
                    }
                )
    return {"configs": items, "count": len(items)}


@router.get("/read")
async def read_config(
    request: Request,
    path: str = Query(..., description="Path to YAML config inside allowed roots"),
) -> Dict[str, Any]:
    settings: StudioSettings = request.app.state.settings
    safe_path = validate_path_in_roots(
        path, settings.data_roots, must_exist=True, must_be_file=True
    )
    raw_yaml = safe_path.read_text(encoding="utf-8")
    structured: Any = None
    parse_error: Optional[str] = None
    try:
        structured = yaml.safe_load(raw_yaml)
    except yaml.YAMLError as ex:
        parse_error = str(ex)

    return {
        "path": str(safe_path),
        "name": safe_path.name,
        "raw_yaml": raw_yaml,
        "structured": structured,
        "parse_error": parse_error,
    }


@router.post("/validate")
async def validate_config(body: ValidateConfigRequest, request: Request) -> Dict[str, Any]:
    settings: StudioSettings = request.app.state.settings
    if body.yaml_text is not None:
        yaml_text = body.yaml_text
    elif body.path:
        safe_path = validate_path_in_roots(
            body.path, settings.data_roots, must_exist=True, must_be_file=True
        )
        yaml_text = safe_path.read_text(encoding="utf-8")
    else:
        raise HTTPException(status_code=400, detail="Must provide either 'yaml_text' or 'path'.")

    return await run_config_validator_stdin(settings, yaml_text)


@router.post("/save")
async def save_config(body: SaveConfigRequest, request: Request) -> Dict[str, Any]:
    settings: StudioSettings = request.app.state.settings
    safe_path = validate_path_in_roots(body.path, settings.data_roots, must_exist=False)

    # Mandatory C++ pre-validation BEFORE touching disk!
    validation = await run_config_validator_stdin(settings, body.yaml_text)
    if not validation.get("valid", False):
        raise HTTPException(
            status_code=422,
            detail={
                "message": "Configuration validation failed; original file was not modified.",
                "validation": validation,
            },
        )

    backup_path: Optional[Path] = atomic_write_text_with_backup(
        safe_path, body.yaml_text, create_backup=True
    )
    return {
        "saved": True,
        "path": str(safe_path),
        "backup_path": str(backup_path) if backup_path else None,
        "validation": validation,
    }
