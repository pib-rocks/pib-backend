"""The job queue: every twin, training and robot job runs the matching fixed script
(skill_lab/pipeline/<script>.py) in its own process and reports through progress.json.

Two lanes, one job at a time each, so a teacher test or "Run in twin" never waits hours behind a
training run: "interactive" (plan previews, teacher tests, twin runs, robot runs, installs) and "training"
(training, benchmark). A robot run pauses the training lane (SIGSTOP) while it runs, if configured.
State lives in <data_dir>/jobs/<id>/job.json, so the queue survives a restart (running jobs are
marked interrupted).
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path
from typing import Callable

from .config import SERVICE_DIR, settings
from .store import now_iso, read_json, write_json

SCRIPTS = {
    "install_library": ("install_library", "interactive"),
    "teacher_test": ("teacher_test", "interactive"),
    "preview": ("preview", "interactive"),
    "twin_run": ("twin_run", "interactive"),
    "robot_run": ("robot_run", "interactive"),
    "train": ("train_pipeline", "training"),
    "benchmark": ("benchmark", "training"),
}
FINISHED = ("done", "failed", "cancelled", "interrupted")


class JobManager:
    def __init__(self, jobs_dir: Path | None = None):
        self.dir = Path(jobs_dir) if jobs_dir else settings().jobs_dir
        self.dir.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.procs: dict[str, subprocess.Popen] = {}
        self.paused_by_robot: set[str] = set()
        self.on_done: list[Callable[[dict], None]] = []
        self._stop = threading.Event()
        for jdir in self.dir.iterdir():
            job = read_json(jdir / "job.json") if jdir.is_dir() else None
            if job and job.get("status") in ("running", "paused"):
                job.update(status="interrupted", finished_at=now_iso(), error="the service restarted while it ran")
                write_json(jdir / "job.json", job)
        from . import pibguard
        pibguard.set_robot_run(False)                     # no robot run survives a restart
        self.thread = threading.Thread(target=self._loop, name="skill-lab-jobs", daemon=True)
        self.thread.start()

    # ---- public --------------------------------------------------------------------------------------
    def submit(self, kind: str, spec: dict, title: str, skill_id: str | None = None) -> dict:
        if kind not in SCRIPTS:
            raise ValueError(f"unknown job kind {kind}")
        jid = f"{time.strftime('%Y%m%d-%H%M%S')}-{kind}-{uuid.uuid4().hex[:6]}"
        job = {"id": jid, "kind": kind, "lane": SCRIPTS[kind][1], "title": title, "skill_id": skill_id,
               "status": "queued", "created_at": now_iso(), "spec": {**spec, "skill_id": skill_id}}
        with self.lock:
            (self.dir / jid).mkdir(parents=True)
            write_json(self.dir / jid / "job.json", job)
        return self.get(jid)

    def get(self, jid: str) -> dict:
        jdir = self.dir / jid
        job = read_json(jdir / "job.json")
        if job is None:
            raise KeyError(jid)
        job["progress"] = read_json(jdir / "progress.json", {}) or {}
        job["result"] = read_json(jdir / "result.json")
        return job

    def list(self, limit: int = 50) -> list[dict]:
        out = []
        for jdir in sorted(self.dir.iterdir(), reverse=True):
            if jdir.is_dir() and (jdir / "job.json").exists():
                try:
                    out.append(self.get(jdir.name))
                except KeyError:
                    continue
            if len(out) >= limit:
                break
        return out

    def log_tail(self, jid: str, lines: int = 40) -> list[str]:
        path = self.dir / jid / "log.txt"
        if not path.exists():
            return []
        with open(path, encoding="utf-8", errors="replace") as fh:
            return fh.read().splitlines()[-lines:]

    def cancel(self, jid: str) -> dict:
        with self.lock:
            job = self.get(jid)
            if job["status"] == "queued":
                self._set(jid, status="cancelled", finished_at=now_iso())
            elif job["status"] in ("running", "paused"):
                proc = self.procs.get(jid)
                if proc:
                    try:
                        os.killpg(proc.pid, signal.SIGCONT)
                        os.killpg(proc.pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                self._set(jid, status="cancelled", finished_at=now_iso())
        return self.get(jid)

    def pause(self, jid: str, by_robot: bool = False) -> None:
        with self.lock:
            proc = self.procs.get(jid)
            if proc and self.get(jid)["status"] == "running":
                os.killpg(proc.pid, signal.SIGSTOP)
                self._set(jid, status="paused")
                if by_robot:
                    self.paused_by_robot.add(jid)

    def resume(self, jid: str) -> None:
        with self.lock:
            proc = self.procs.get(jid)
            if proc and self.get(jid)["status"] == "paused":
                os.killpg(proc.pid, signal.SIGCONT)
                self._set(jid, status="running")
                self.paused_by_robot.discard(jid)

    def busy(self, lane: str | None = None) -> bool:
        return any(j["status"] in ("running", "paused", "queued") and (lane is None or j["lane"] == lane)
                   for j in self.list(200))

    def stop(self) -> None:
        self._stop.set()

    # ---- internals -----------------------------------------------------------------------------------
    def _set(self, jid: str, **fields) -> None:
        path = self.dir / jid / "job.json"
        job = read_json(path)
        job.update(fields)
        write_json(path, job)

    def _start(self, job: dict) -> None:
        module, _ = SCRIPTS[job["kind"]]
        jdir = self.dir / job["id"]
        env = dict(os.environ)
        if job["spec"].get("servo_mode") is not None:
            env["PIB_WORST"] = str(job["spec"]["servo_mode"])
        env["PYTHONPATH"] = os.pathsep.join([str(SERVICE_DIR), env.get("PYTHONPATH", "")])
        log = open(jdir / "log.txt", "a", encoding="utf-8")
        from . import pibguard
        guard_cfg = settings().get("pib_guard") or {}
        guarded = bool(guard_cfg.get("enabled", True))
        # pib first (8 Dec 2026): everything but a robot run at the lowest CPU and I/O priority, so that pib's own
        # software, ros-skill-runner included, always goes first.
        low = guarded and job["kind"] != "robot_run" and str(guard_cfg.get("priority", "idle")) != "normal"
        mode = str(guard_cfg.get("priority", "idle"))
        # the job lowers its own priority first thing (common.parse), before it starts workers or threads
        env["SKILL_LAB_JOB_PRIORITY"] = mode if low else "normal"
        proc = subprocess.Popen([sys.executable, "-m", f"skill_lab.pipeline.{module}", "--job", str(jdir)],
                                cwd=str(SERVICE_DIR), env=env, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        self.procs[job["id"]] = proc
        self._set(job["id"], status="running", started_at=now_iso(), pid=proc.pid,
                  priority=(mode if low else "normal"))
        if job["kind"] == "robot_run":
            pibguard.set_robot_run(True, job["id"])
            # With the guard, trainings pause themselves at the next layout or batch (they read robot_run.json);
            # without it (or pause_mode "sigstop"), the training lane is stopped at once, as before.
            if settings().get("training.pause_when_robot_runs", True) and \
                    (not guarded or str(guard_cfg.get("pause_mode", "clean")) == "sigstop"):
                for other in self.list(200):
                    if other["lane"] == "training" and other["status"] == "running":
                        self.pause(other["id"], by_robot=True)

    def _finish(self, jid: str, rc: int) -> None:
        job = self.get(jid)
        if job["status"] in FINISHED:
            status = job["status"]
        else:
            res = job.get("result") or {}
            # a teacher test that ran to the end is done even when too few layouts passed: the skill says
            # "teacher failed N/M" and the fix rounds start; only a crash makes the job (and the skill) failed
            ran = rc == 0 and (res.get("ok", True) or job["kind"] == "teacher_test")
            status = "done" if ran else "failed"
            err = None
            if rc != 0:
                tail = self.log_tail(jid, 12)
                err = next((l for l in reversed(tail) if "Error" in l or "error" in l), tail[-1] if tail else f"exit code {rc}")
            self._set(jid, status=status, finished_at=now_iso(), returncode=rc, error=err)
        self.procs.pop(jid, None)
        job = self.get(jid)
        if job["kind"] == "robot_run":
            from . import pibguard
            pibguard.set_robot_run(False)
            for other in list(self.paused_by_robot):
                self.resume(other)
        for cb in self.on_done:
            try:
                cb(job)
            except Exception as exc:              # a hook must not stop the queue
                print("job hook failed:", exc, flush=True)

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                with self.lock:
                    for jid, proc in list(self.procs.items()):
                        rc = proc.poll()
                        if rc is not None:
                            self._finish(jid, rc)
                    jobs = self.list(200)
                    for lane in ("interactive", "training"):
                        active = [j for j in jobs if j["lane"] == lane and j["status"] in ("running", "paused")]
                        if active:
                            continue
                        queued = sorted([j for j in jobs if j["lane"] == lane and j["status"] == "queued"],
                                        key=lambda j: j["created_at"])
                        if queued:
                            self._start(queued[0])
            except Exception as exc:
                print("job loop error:", exc, flush=True)
            self._stop.wait(float(settings().get("training.poll_s", 2.0)) / 2)
