"""Shared helpers of the pipeline scripts: arguments, progress reporting, worker pools."""

from __future__ import annotations

import argparse
import gc
import json
import multiprocessing as mp
import os
import sys
import time
from pathlib import Path

from ..store import now_iso, read_json, write_json


class Progress:
    """progress.json in the job folder: stage, fraction 0..1 of the whole job, ETA, a short message.

    `stages` maps stage id -> (label, weight); fractions of a stage are scaled by its weight.
    """

    def __init__(self, job_dir: Path, stages: dict[str, tuple[str, float]]):
        self.job_dir = Path(job_dir)
        self.stages = stages
        total = sum(w for _, w in stages.values()) or 1.0
        self.offsets, acc = {}, 0.0
        for sid, (_, w) in stages.items():
            self.offsets[sid] = (acc / total, w / total)
            acc += w
        self.t0 = time.time()
        self.stage_t0: dict[str, float] = {}
        self.current = None
        self.frac = 0.0
        self.extra: dict = {}
        # pib first: time paused while pib is busy is not slow progress, so it stays out of the time left
        self.paused_s: dict[str, float] = {}
        self.pause_t0: float | None = None
        self.eta_given: tuple[str, float] | None = None   # (stage, seconds left) a stage worked out itself

    def update(self, stage: str, frac: float, message: str = "", eta_s: float | None = None, **extra) -> None:
        """`eta_s`: seconds left in this stage when the stage knows better than elapsed / fraction (a training
        counts its steps); it stays until the next one, also while paused."""
        now = time.time()
        if stage != self.current:
            self.current = stage
            self.stage_t0[stage] = now
            self.eta_given = None
        if "paused" in extra:                       # pibguard: paused=<reason> when it stops, paused=None after
            if extra["paused"] and self.pause_t0 is None:
                self.pause_t0 = now
            elif not extra["paused"] and self.pause_t0 is not None:
                self.paused_s[stage] = self.paused_s.get(stage, 0.0) + now - self.pause_t0
                self.pause_t0 = None
        if eta_s is not None:
            self.eta_given = (stage, max(0.0, float(eta_s)))
        self.frac = frac
        off, w = self.offsets[stage]
        overall = max(0.0, min(1.0, off + w * max(0.0, min(1.0, frac))))
        el = now - self.t0
        stage_el = (now - self.stage_t0[stage] - self.paused_s.get(stage, 0.0)
                    - (now - self.pause_t0 if self.pause_t0 is not None else 0.0))
        if self.eta_given is not None and self.eta_given[0] == stage:
            stage_eta = self.eta_given[1]
        else:
            stage_eta = (stage_el / frac - stage_el) if frac > 0.02 else None
        self.extra.update(extra)
        write_json(self.job_dir / "progress.json", {
            "stage": stage, "stage_label": self.stages[stage][0], "stage_fraction": round(frac, 4),
            "fraction": round(overall, 4), "elapsed_s": round(el, 1),
            "stage_eta_s": None if stage_eta is None else round(stage_eta, 1),
            "message": message, "updated_at": now_iso(), **self.extra})

    def note(self, message: str, **extra) -> None:
        """A new message (and fields) where the job stands now, e.g. "paused: pib busy (...)"."""
        if self.current is not None:
            self.update(self.current, self.frac, message, **extra)

    def set_extra(self, **extra) -> None:
        """Fields written with every update from now on (e.g. the CPU temperature)."""
        self.extra.update(extra)

    def result(self, result: dict) -> None:
        write_json(self.job_dir / "result.json", result)


def parse(description: str, extra=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=description)
    ap.add_argument("--job", required=True, help="job folder (progress.json, result.json, log)")
    if extra:
        extra(ap)
    args = ap.parse_args()
    apply_job_priority()
    return args


def apply_job_priority() -> str | None:
    """pib first (8 Dec 2026): a job started by the queue with SKILL_LAB_JOB_PRIORITY (idle or nice) lowers its
    own CPU and I/O priority before anything else; its workers and threads inherit it."""
    mode = os.environ.get("SKILL_LAB_JOB_PRIORITY")
    if not mode or mode == "normal":
        return None
    from ..pibguard import lower_priority
    took = lower_priority(mode)
    log(f"priority: {took} (pib first)")
    return took


def memory_room(read=None) -> int:
    """Bytes this process can still use: the smaller of the container's memory limit less what the container uses
    now (cgroup v2, then v1) and what the machine has available (MemAvailable). Trainings check it before loading
    their samples. The machine counts too since 22 Nov: on the 8 GB VM the desktop, a browser and pib's own
    containers use about 3 GB, so a 5 GB container limit alone would let a training push the VM into swap."""
    def from_file(path):
        try:
            return Path(path).read_text().strip()
        except OSError:
            return None
    read = read or from_file
    rooms = []
    for limit_f, used_f in (("/sys/fs/cgroup/memory.max", "/sys/fs/cgroup/memory.current"),
                            ("/sys/fs/cgroup/memory/memory.limit_in_bytes", "/sys/fs/cgroup/memory/memory.usage_in_bytes")):
        limit, used = read(limit_f), read(used_f)
        if limit and used and limit.isdigit() and used.isdigit() and int(limit) < 1 << 60:
            rooms.append(max(0, int(limit) - int(used)))
            break
    for line in (read("/proc/meminfo") or "").splitlines():
        if line.startswith("MemAvailable:"):
            rooms.append(int(line.split()[1]) * 1024)
            break
    return min(rooms) if rooms else 1 << 62


def job_spec(job_dir: Path) -> dict:
    """job.json's top level (id, kind, skill_id, ...). The API's request is nested under "spec": see job_request."""
    return read_json(Path(job_dir) / "job.json", {}) or {}


def job_request(job_dir: Path) -> dict:
    """What the API asked this job to do (layouts, seed, ...) on top of job.json's top level. Reading only the top
    level lost the request: a teacher test asked for 20 layouts ran the default 5 (21 Nov, VM)."""
    job = job_spec(job_dir)
    return {**job, **(job.get("spec") or {})}


def log(*parts) -> None:
    print(time.strftime("%H:%M:%S"), *parts, flush=True)


def pool(workers: int, initializer, initargs=(), method: str | None = None, guard=None, prog=None,
         stage: str | None = None):
    """fork by default (fast); spawn after torch is loaded in this process (fork + OpenMP can hang).
    With a guard (skill_lab.pibguard, 8 Dec 2026) the pool runs as many workers as pib leaves room for, decided
    again between items, and waits while pib is busy; `workers` is then the most it uses."""
    ctx = mp.get_context(method or ("spawn" if sys.platform == "darwin" else "fork"))
    return ResilientPool(workers, initializer, initargs, ctx, guard=guard, prog=prog, stage=stage)


def _then_collect(fn, item):
    """One item, then Python's cycle collector. Each layout's twin (MuJoCo model and data: megabytes of C memory)
    sits in reference cycles, and Python's collector counts Python objects, not bytes, so it came round too rarely:
    demonstration workers grew to 1.7-1.9 GB each on the VM (21 Nov, 6-object trial, about 400 layouts each) and
    by about 12 MB per layout in the cloud. With a collection after each layout they stay near 300 MB at the same
    speed (cloud, 60 layouts: 298 MB against 1262 MB)."""
    try:
        return fn(item)
    finally:
        gc.collect()


class ResilientPool:
    """multiprocessing.Pool's imap_unordered, except that a worker that dies (killed for memory, a crash in the
    physics) does not hang the job: multiprocessing.Pool waits forever for the task its dead worker held (21 Nov,
    cloud: a training stood still at 499 of 500 demonstrations). Here the workers start again and the items not
    finished are handed out again; an item that was running when workers died twice is left out and logged.
    Exceptions raised by the work itself still stop the job, as before."""

    def __init__(self, workers: int, initializer, initargs, ctx, max_kills: int = 2, guard=None, prog=None,
                 stage: str | None = None):
        self.workers, self.initializer, self.initargs, self.ctx = int(workers), initializer, initargs, ctx
        self.max_kills = max_kills
        self.skipped: list = []
        self.guard, self.prog, self.stage = guard, prog, stage
        self.sizes: list[int] = []

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def imap_unordered(self, fn, items, chunksize: int = 1):
        if self.guard is not None and getattr(self.guard, "enabled", False):
            yield from self._elastic(fn, items)
            return
        from concurrent.futures import ProcessPoolExecutor, as_completed
        from concurrent.futures.process import BrokenProcessPool
        items = list(items)
        todo, kills = list(range(len(items))), {}          # indices into items
        while todo:
            # Items that were running when workers died run alone, one at a time, so that a crash is pinned on the
            # item that causes it and the items that happened to run beside it are not left out with it.
            alone = [k for k in todo if kills.get(k)]
            batch, n = (alone[:1], 1) if alone else (list(todo), self.workers)
            ex = ProcessPoolExecutor(max_workers=n, mp_context=self.ctx, initializer=self.initializer,
                                     initargs=self.initargs)
            futs = [(ex.submit(_then_collect, fn, items[k]), k) for k in batch]
            index = {f: j for j, (f, _) in enumerate(futs)}
            given, broken = set(), False
            try:
                for f in as_completed([f for f, _ in futs]):
                    try:
                        res = f.result()
                    except BrokenProcessPool:
                        broken = True
                        break
                    given.add(index[f])
                    yield res
            finally:
                ex.shutdown(wait=not broken, cancel_futures=True)
            left = []
            if broken:
                for j, (f, k) in enumerate(futs):           # finished before the break but not handed out yet
                    if j in given:
                        continue
                    if f.done() and not f.cancelled() and f.exception() is None:
                        given.add(j)
                        yield f.result()
                    else:
                        left.append(k)
                for k in left[:n]:                          # what was running (handed out in order)
                    kills[k] = kills.get(k, 0) + 1
            gone = [k for k in left if kills.get(k, 0) >= self.max_kills]
            self.skipped += [items[k] for k in gone]
            done = set(batch) - set(left)
            todo = [k for k in todo if k not in done and k not in gone]
            if broken:
                log(f"a worker stopped (out of memory or a crash): {len(todo)} items handed out again"
                    + (f", left out: {[items[k] for k in gone]}" if gone else ""))


    def _elastic(self, fn, items, resize_s: float = 30.0):
        """imap_unordered beside pib (8 Dec 2026): between items the guard decides how many workers run (its
        workers()) and whether to wait (its reason()). Shrinking is at once (fewer items handed out; the pool is
        made again, smaller, when RAM is short); growing waits until the wanted size has held for resize_s. A dead
        worker is handled as in the fixed pool: what was running is handed out again, alone, and left out after
        max_kills."""
        from collections import deque
        from concurrent.futures import FIRST_COMPLETED, ProcessPoolExecutor, wait
        from concurrent.futures.process import BrokenProcessPool
        g = self.guard
        items = list(items)
        todo, kills = deque(range(len(items))), {}
        ex, size, inflight, want_since = None, 0, {}, None
        try:
            while todo or inflight:
                g.tick(self.prog)
                why = g.reason()
                target = 0 if why else g.workers(self.workers, running=size)
                ram_short = getattr(g, "ram_short", lambda: False)()
                if target and target != size:
                    want_since = want_since or time.time()
                else:
                    want_since = None
                remake = ex is None or (target and ((target > size and time.time() - want_since >= resize_s)
                                                    or (target < size and ram_short)))
                if remake and target and not inflight:
                    if ex is not None:
                        ex.shutdown(wait=True)
                    size = target
                    ex = ProcessPoolExecutor(max_workers=size, mp_context=self.ctx, initializer=self.initializer,
                                             initargs=self.initargs)
                    self.sizes.append(size)
                    log(f"{size} worker{'s' if size > 1 else ''} beside pib")
                    want_since = None
                    remake = False
                window = 0 if (remake or ex is None) else min(size, target)
                while todo and len(inflight) < window:
                    alone = next((k for k in todo if kills.get(k)), None)
                    if alone is not None and inflight:
                        break                              # a suspect runs alone
                    k = alone if alone is not None else todo[0]
                    todo.remove(k)
                    inflight[ex.submit(_then_collect, fn, items[k])] = k
                    if alone is not None:
                        break
                if not inflight:
                    if todo and why:
                        g.wait(self.prog, self.stage)      # nothing running: wait for pib, the job shows why
                    elif todo:
                        time.sleep(0.2)
                    continue
                done, _ = wait(list(inflight), timeout=getattr(g, "check_s", 2.0), return_when=FIRST_COMPLETED)
                broken = False
                for f in done:
                    try:
                        res = f.result()
                    except BrokenProcessPool:
                        broken = True
                        continue
                    inflight.pop(f)
                    yield res
                if broken:
                    for f, k in list(inflight.items()):
                        if f.done() and not f.cancelled() and f.exception() is None:
                            yield f.result()
                            continue
                        kills[k] = kills.get(k, 0) + 1
                        if kills[k] >= self.max_kills:
                            self.skipped.append(items[k])
                        else:
                            todo.appendleft(k)
                    inflight.clear()
                    ex.shutdown(wait=False, cancel_futures=True)
                    ex, size = None, 0
                    log(f"a worker stopped (out of memory or a crash): {len(todo)} items handed out again"
                        + (f", left out: {self.skipped}" if self.skipped else ""))
        finally:
            if ex is not None:
                ex.shutdown(wait=False, cancel_futures=True)


def save_json(path: Path, data) -> None:
    write_json(Path(path), data)


def env_servo_mode(default: str = "0") -> str:
    return os.environ.get("PIB_WORST", default)


def dump(obj) -> str:
    return json.dumps(obj, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
