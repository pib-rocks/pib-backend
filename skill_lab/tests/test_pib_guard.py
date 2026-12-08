"""pib first (skill_lab.pibguard, 8 Dec 2026): idle priority, workers sized from what pib leaves free, pauses while
pib is busy, the robot watcher's state, and the elastic worker pool."""

import json
import os
import subprocess
import sys
import time

import pytest

from skill_lab import pibguard
from skill_lab.pipeline import common


def _guard(tmp_path, **cfg):
    base = {"enabled": True, "ram_reserve_gb": 1.0, "pib_cpu_pause_pct": 50, "check_s": 0.05, "worker_mb": 300}
    return pibguard.Guard({**base, **cfg}, data_dir=tmp_path)


def test_jobs_start_at_idle_priority():
    code = ("import os; print(os.sched_getscheduler(0) == getattr(os, 'SCHED_IDLE', -1), "
            "os.getpriority(os.PRIO_PROCESS, 0))")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                         preexec_fn=lambda: pibguard.lower_priority("idle")).stdout.split()
    assert out[1] == "19"
    if hasattr(os, "SCHED_IDLE"):
        assert out[0] == "True"


def test_a_job_lowers_its_own_priority(monkeypatch):
    code = ("import os; from skill_lab.pipeline import common; common.apply_job_priority(); "
            "print(os.getpriority(os.PRIO_PROCESS, 0))")
    env = {**os.environ, "SKILL_LAB_JOB_PRIORITY": "nice", "PYTHONPATH": os.pathsep.join(sys.path)}
    assert subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, env=env).stdout.split()[-1] == "19"
    env["SKILL_LAB_JOB_PRIORITY"] = "normal"
    assert subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, env=env).stdout.split()[-1] == "0"


def test_a_robot_run_and_moving_motors_pause(tmp_path, monkeypatch):
    g = _guard(tmp_path)
    monkeypatch.setattr(g, "pib_cpu_pct", lambda: 10.0)
    monkeypatch.setattr(pibguard, "mem_available", lambda: 4 * 2 ** 30)
    assert g.reason(force=True) is None
    pibguard.set_robot_run(True, "job1", data_dir=tmp_path)
    assert g.reason(force=True) == "a skill runs on pib"
    pibguard.set_robot_run(False, data_dir=tmp_path)
    (tmp_path / pibguard.STATE_FILE).write_text(json.dumps({"t": time.time(), "motors_moving": True}))
    assert g.reason(force=True) == "pib's motors are moving"
    (tmp_path / pibguard.STATE_FILE).write_text(json.dumps({"t": time.time() - 60, "motors_moving": True}))
    assert g.reason(force=True) is None                       # an old state file is not believed
    (tmp_path / pibguard.STATE_FILE).write_text(json.dumps({"t": time.time(), "skill_running": True}))
    assert g.reason(force=True) == "a skill runs on pib"


def test_cpu_and_ram_limits_with_hysteresis(tmp_path, monkeypatch):
    g = _guard(tmp_path, pib_cpu_pause_pct=50, pib_cpu_resume_pct=30)
    cpu = {"v": 60.0}
    monkeypatch.setattr(g, "pib_cpu_pct", lambda: cpu["v"])
    monkeypatch.setattr(pibguard, "mem_available", lambda: 4 * 2 ** 30)
    assert "60 % of the CPU" in g.reason(force=True)
    g.paused = True
    cpu["v"] = 40.0
    assert g.reason(force=True) is not None                   # paused: goes on only under 30 %
    cpu["v"] = 25.0
    assert g.reason(force=True) is None
    g.paused = False
    monkeypatch.setattr(pibguard, "mem_available", lambda: int(0.5 * 2 ** 30))
    assert "RAM free" in g.reason(force=True)


def test_workers_fit_beside_pib(tmp_path, monkeypatch):
    g = _guard(tmp_path)
    g.cores = 4
    monkeypatch.setattr(g, "pib_cpu_pct", lambda: 30.0)       # pib leaves 2.8 cores idle
    monkeypatch.setattr(pibguard, "mem_available", lambda: int(1.0 * 2 ** 30 + 650 * 2 ** 20))
    assert g.workers(3) == 2                                   # RAM above the reserve holds two 300 MB workers
    assert g.workers(3, running=2) == 3                        # two already running count as their own RAM
    monkeypatch.setattr(pibguard, "mem_available", lambda: 8 * 2 ** 30)
    assert g.workers(8) == 3                                   # the cores pib leaves idle
    monkeypatch.setattr(g, "pib_cpu_pct", lambda: 95.0)
    assert g.workers(3) == 1                                   # never fewer than one


def test_wait_shows_the_reason_and_goes_on(tmp_path, monkeypatch):
    g = _guard(tmp_path)
    reasons = iter(["a skill runs on pib", "a skill runs on pib", None])
    monkeypatch.setattr(g, "reason", lambda force=False: next(reasons))
    notes, saved = [], []

    class P:
        def note(self, message, **extra):
            notes.append((message, extra.get("paused")))

        def set_extra(self, **extra):
            pass
    waited = g.wait(P(), "train", before=lambda: saved.append(1))
    assert waited > 0 and saved == [1]
    assert notes[0] == ("paused: pib busy (a skill runs on pib)", "a skill runs on pib")
    assert notes[-1][1] is None and g.summary()["pauses"] == 1


def test_wait_does_nothing_when_pib_is_free(tmp_path, monkeypatch):
    g = _guard(tmp_path)
    monkeypatch.setattr(g, "reason", lambda force=False: None)
    assert g.wait(None, "train", before=lambda: (_ for _ in ()).throw(AssertionError("no checkpoint"))) == 0.0


def test_monitor_sees_runs_and_motion(tmp_path):
    m = pibguard.Monitor(data_dir=tmp_path)
    m.on_status({"data": json.dumps({"state": "running"})})
    assert m.state()["skill_running"]
    m.on_status({"data": json.dumps({"state": "done"})})
    assert not m.state()["skill_running"]
    m.window = 0.05
    m.on_joints({"position": [0.0, 0.1]})
    time.sleep(0.06)
    m.on_joints({"position": [0.0, 0.1005]})                   # still: 0.5 mrad
    assert not m.state()["motors_moving"]
    m.on_joints({"position": [0.0, 0.2]})
    time.sleep(0.06)
    m.on_joints({"position": [0.0, 0.2]})
    assert m.state()["motors_moving"]


def _square(x):
    return x * x


class _FakeGuard:
    """Busy for the first `busy` checks, then `n` workers."""
    enabled = True
    check_s = 0.05

    def __init__(self, busy=2, n=2):
        self.busy, self.n, self.waits, self.calls = busy, n, 0, 0

    def tick(self, prog=None):
        pass

    def reason(self, force=False):
        self.calls += 1
        return "pib busy" if self.calls <= self.busy else None

    def workers(self, maximum, running=0):
        return min(maximum, self.n)

    def ram_short(self):
        return False

    def wait(self, prog=None, stage=None, before=None):
        self.waits += 1
        while self.reason() is not None:
            time.sleep(0.01)
        return 0.01


def test_elastic_pool_waits_for_pib_and_does_every_item():
    g = _FakeGuard(busy=3, n=2)
    p = common.pool(3, None, (), guard=g)
    out = sorted(p.imap_unordered(_square, range(12)))
    assert out == [k * k for k in range(12)] and g.waits >= 1 and p.sizes == [2]


def test_fixed_pool_without_a_guard_is_unchanged():
    p = common.pool(2, None, ())
    assert sorted(p.imap_unordered(_square, range(6))) == [0, 1, 4, 9, 16, 25] and p.sizes == []


def test_progress_note_keeps_the_stage(tmp_path):
    prog = common.Progress(tmp_path, {"data": ("Recording", 0.5), "train": ("Training", 0.5)})
    prog.update("train", 0.4, "val loss 0.1")
    prog.set_extra(thermal={"temp_c": 71.0})
    prog.note("paused: pib busy (a skill runs on pib)", paused="a skill runs on pib")
    doc = json.loads((tmp_path / "progress.json").read_text())
    assert doc["stage"] == "train" and doc["stage_fraction"] == 0.4 and doc["paused"] == "a skill runs on pib"
    assert doc["thermal"] == {"temp_c": 71.0}
