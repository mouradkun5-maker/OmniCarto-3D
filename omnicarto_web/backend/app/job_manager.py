"""Concurrent-safe async subprocess job manager with process-group cancellation & WS log streaming."""

from __future__ import annotations

import asyncio
import json
import os
import re
import signal
import time
import uuid
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Set


_PROGRESS_PCT_RE = re.compile(r"(\d+(?:\.\d+)?)%")
_REALTIME_RE = re.compile(r"(\d+(?:\.\d+)?)x\s+realtime", re.IGNORECASE)
_FRAMES_RE = re.compile(r"Frames:\s*(\d+)")
_LOOPS_RE = re.compile(r"Loops:\s*(\d+)")


@dataclass
class JobRecord:
    job_id: str
    job_type: str  # "inspect" | "offline_run" | "evaluate" | "custom"
    command: List[str]
    status: str = "PENDING"  # PENDING | RUNNING | SUCCEEDED | FAILED | CANCELLED
    created_at: float = field(default_factory=time.time)
    started_at: Optional[float] = None
    finished_at: Optional[float] = None
    return_code: Optional[int] = None
    progress_pct: float = 0.0
    realtime_factor: Optional[float] = None
    processed_frames: int = 0
    loops_closed: int = 0
    logs: List[str] = field(default_factory=list)
    result: Dict[str, Any] = field(default_factory=dict)
    error: Optional[str] = None

    def to_summary_dict(self) -> Dict[str, Any]:
        return {
            "job_id": self.job_id,
            "job_type": self.job_type,
            "status": self.status,
            "created_at": self.created_at,
            "started_at": self.started_at,
            "finished_at": self.finished_at,
            "return_code": self.return_code,
            "progress_pct": round(self.progress_pct, 2),
            "realtime_factor": self.realtime_factor,
            "processed_frames": self.processed_frames,
            "loops_closed": self.loops_closed,
            "result": self.result,
            "error": self.error,
        }

    def to_detail_dict(self) -> Dict[str, Any]:
        d = self.to_summary_dict()
        d["command"] = self.command
        d["logs"] = self.logs[-500:]
        return d


class JobManager:
    """Manages async background CLI jobs with clean process-group cancellation."""

    def __init__(self, max_log_lines: int = 2000) -> None:
        self._jobs: Dict[str, JobRecord] = {}
        self._procs: Dict[str, asyncio.subprocess.Process] = {}
        self._tasks: Dict[str, asyncio.Task[None]] = {}
        self._subscribers: Dict[str, Set[asyncio.Queue[str]]] = {}
        self._max_log_lines = max_log_lines

    def list_jobs(self) -> List[Dict[str, Any]]:
        return [
            rec.to_summary_dict()
            for rec in sorted(self._jobs.values(), key=lambda r: r.created_at, reverse=True)
        ]

    def get_job(self, job_id: str) -> Optional[JobRecord]:
        return self._jobs.get(job_id)

    def subscribe(self, job_id: str) -> asyncio.Queue[str]:
        q: asyncio.Queue[str] = asyncio.Queue(maxsize=256)
        self._subscribers.setdefault(job_id, set()).add(q)
        return q

    def unsubscribe(self, job_id: str, q: asyncio.Queue[str]) -> None:
        subs = self._subscribers.get(job_id)
        if subs is not None:
            subs.discard(q)

    def _emit_ws(self, job_id: str, payload: Dict[str, Any]) -> None:
        subs = self._subscribers.get(job_id)
        if not subs:
            return
        text = json.dumps(payload, separators=(",", ":"))
        for q in list(subs):
            if q.full():
                try:
                    q.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            try:
                q.put_nowait(text)
            except asyncio.QueueFull:
                pass

    def _parse_progress_line(self, rec: JobRecord, line: str) -> None:
        m_pct = _PROGRESS_PCT_RE.search(line)
        if m_pct:
            rec.progress_pct = max(rec.progress_pct, min(100.0, float(m_pct.group(1))))
        m_rt = _REALTIME_RE.search(line)
        if m_rt:
            rec.realtime_factor = float(m_rt.group(1))
        m_fr = _FRAMES_RE.search(line)
        if m_fr:
            rec.processed_frames = int(m_fr.group(1))
        m_lp = _LOOPS_RE.search(line)
        if m_lp:
            rec.loops_closed = int(m_lp.group(1))

    async def start_subprocess_job(
        self,
        job_type: str,
        command: List[str],
        *,
        cwd: Optional[str] = None,
        env: Optional[Dict[str, str]] = None,
        on_complete: Optional[Callable[[JobRecord], Dict[str, Any]]] = None,
    ) -> JobRecord:
        job_id = uuid.uuid4().hex[:12]
        rec = JobRecord(job_id=job_id, job_type=job_type, command=list(command))
        self._jobs[job_id] = rec
        task = asyncio.create_task(self._run_job(rec, cwd=cwd, env=env, on_complete=on_complete))
        self._tasks[job_id] = task
        return rec

    async def _run_job(
        self,
        rec: JobRecord,
        *,
        cwd: Optional[str],
        env: Optional[Dict[str, str]],
        on_complete: Optional[Callable[[JobRecord], Dict[str, Any]]],
    ) -> None:
        rec.status = "RUNNING"
        rec.started_at = time.time()
        self._emit_ws(rec.job_id, {"type": "status", "job": rec.to_summary_dict()})

        try:
            proc = await asyncio.create_subprocess_exec(
                *rec.command,
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.STDOUT,
                cwd=cwd,
                env=env,
                start_new_session=True,
            )
            self._procs[rec.job_id] = proc

            assert proc.stdout is not None
            buf = b""
            while True:
                chunk = await proc.stdout.read(4096)
                if not chunk:
                    break
                buf += chunk
                # Split on both \n and \r so progress bars stream smoothly
                while b"\n" in buf or b"\r" in buf:
                    idx_n = buf.find(b"\n")
                    idx_r = buf.find(b"\r")
                    idxs = [i for i in (idx_n, idx_r) if i >= 0]
                    cut = min(idxs)
                    raw_line = buf[:cut]
                    buf = buf[cut + 1 :]
                    line = raw_line.decode("utf-8", errors="replace").strip()
                    if not line:
                        continue
                    rec.logs.append(line)
                    if len(rec.logs) > self._max_log_lines:
                        rec.logs = rec.logs[-self._max_log_lines :]
                    self._parse_progress_line(rec, line)
                    self._emit_ws(
                        rec.job_id,
                        {
                            "type": "log",
                            "line": line,
                            "progress_pct": round(rec.progress_pct, 2),
                            "realtime_factor": rec.realtime_factor,
                            "processed_frames": rec.processed_frames,
                            "loops_closed": rec.loops_closed,
                        },
                    )
            if buf:
                tail = buf.decode("utf-8", errors="replace").strip()
                if tail:
                    rec.logs.append(tail)
                    self._parse_progress_line(rec, tail)
                    self._emit_ws(
                        rec.job_id,
                        {
                            "type": "log",
                            "line": tail,
                            "progress_pct": round(rec.progress_pct, 2),
                            "realtime_factor": rec.realtime_factor,
                            "processed_frames": rec.processed_frames,
                            "loops_closed": rec.loops_closed,
                        },
                    )

            rc = await proc.wait()
            rec.return_code = rc
            if rec.status == "CANCELLED":
                pass
            elif rc == 0:
                rec.status = "SUCCEEDED"
                rec.progress_pct = 100.0
                if on_complete is not None:
                    try:
                        rec.result = on_complete(rec)
                    except Exception as ex:
                        rec.result = {"postprocess_warning": str(ex)}
            else:
                rec.status = "FAILED"
                rec.error = f"Process exited with code {rc}."
        except Exception as ex:
            if rec.status != "CANCELLED":
                rec.status = "FAILED"
                rec.error = str(ex)
        finally:
            rec.finished_at = time.time()
            self._procs.pop(rec.job_id, None)
            self._emit_ws(rec.job_id, {"type": "done", "job": rec.to_summary_dict()})

    async def cancel_job(self, job_id: str, grace_sec: float = 1.5) -> Optional[JobRecord]:
        rec = self._jobs.get(job_id)
        if rec is None:
            return None
        if rec.status in ("SUCCEEDED", "FAILED", "CANCELLED"):
            return rec

        rec.status = "CANCELLED"
        rec.error = "Cancelled by user."
        proc = self._procs.get(job_id)
        if proc is not None and proc.returncode is None:
            try:
                pgid = os.getpgid(proc.pid)
                os.killpg(pgid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                await asyncio.wait_for(proc.wait(), timeout=grace_sec)
            except asyncio.TimeoutError:
                try:
                    pgid = os.getpgid(proc.pid)
                    os.killpg(pgid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                try:
                    await asyncio.wait_for(proc.wait(), timeout=1.0)
                except asyncio.TimeoutError:
                    pass
        task = self._tasks.get(job_id)
        if task is not None and not task.done():
            try:
                await asyncio.wait_for(task, timeout=1.0)
            except asyncio.TimeoutError:
                task.cancel()
        return rec

    async def shutdown_all(self) -> None:
        for job_id, rec in list(self._jobs.items()):
            if rec.status in ("PENDING", "RUNNING"):
                await self.cancel_job(job_id, grace_sec=0.5)
