"""Path whitelist sandbox and atomic file write utilities."""

from __future__ import annotations

import os
import shutil
import tempfile
from pathlib import Path
from typing import Optional, Sequence

from fastapi import HTTPException


def is_within_roots(real_path: str, allowed_roots: Sequence[Path]) -> bool:
    """Return True iff `real_path` is equal to or strictly inside one of `allowed_roots`."""
    for root in allowed_roots:
        root_real = os.path.realpath(str(root))
        if real_path == root_real or real_path.startswith(root_real + os.sep):
            return True
    return False


def validate_path_in_roots(
    raw_path: str,
    allowed_roots: Sequence[Path],
    *,
    must_exist: bool = False,
    must_be_file: bool = False,
    must_be_dir: bool = False,
) -> Path:
    """Validate `raw_path` against `allowed_roots` using `os.path.realpath`.

    Raises HTTP 403 on path traversal / outside-whitelist access, HTTP 400 on malformed paths,
    and HTTP 404 if `must_exist=True` and the target does not exist.
    """
    if not raw_path or "\x00" in raw_path:
        raise HTTPException(status_code=400, detail="Invalid or empty path.")

    expanded = os.path.expanduser(raw_path)
    # If relative path is provided, anchor against the first allowed root when available
    if not os.path.isabs(expanded) and allowed_roots:
        candidate = os.path.join(str(allowed_roots[0]), expanded)
    else:
        candidate = expanded

    real_target = os.path.realpath(candidate)
    if not is_within_roots(real_target, allowed_roots):
        raise HTTPException(
            status_code=403,
            detail=f"Access denied: path '{raw_path}' is outside allowed OMNICARTO_DATA_ROOTS.",
        )

    target = Path(real_target)
    if must_exist and not target.exists():
        raise HTTPException(status_code=404, detail=f"Path not found: '{raw_path}'.")
    if must_be_file and target.exists() and not target.is_file():
        raise HTTPException(status_code=400, detail=f"Expected a file path: '{raw_path}'.")
    if must_be_dir and target.exists() and not target.is_dir():
        raise HTTPException(status_code=400, detail=f"Expected a directory path: '{raw_path}'.")
    return target


def atomic_write_text_with_backup(
    target: Path,
    content: str,
    *,
    create_backup: bool = True,
) -> Optional[Path]:
    """Atomically write `content` to `target` using temp file + `os.replace`, creating `.bak`."""
    target.parent.mkdir(parents=True, exist_ok=True)

    backup_path: Optional[Path] = None
    if create_backup and target.exists():
        backup_path = Path(f"{target}.bak")
        shutil.copy2(target, backup_path)

    tmp_path: Optional[str] = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            dir=str(target.parent),
            prefix=f".{target.name}.",
            suffix=".tmp",
            delete=False,
        ) as tmp_file:
            tmp_path = tmp_file.name
            tmp_file.write(content)
            tmp_file.flush()
            os.fsync(tmp_file.fileno())
        os.replace(tmp_path, str(target))
        tmp_path = None
    finally:
        if tmp_path is not None and os.path.exists(tmp_path):
            try:
                os.unlink(tmp_path)
            except OSError:
                pass

    return backup_path
