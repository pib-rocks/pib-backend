"""pib first (8 Dec 2026): on pib's Raspberry Pi the Skill Lab is a guest. pib's own software (ROS 2 and the motor
nodes, the camera node, audio and the voice assistant, Flask, rosbridge, Cerebra, the display) comes first, and the
Skill Lab may never make the motors, the camera or the 50 Hz skill runner stutter.

- Priority: the job queue starts recording, tests and training at the lowest CPU priority (SCHED_IDLE where
  allowed, else nice 19) and the idle I/O class (`priority`). Robot runs keep normal priority, like pib's
  containers and ros-skill-runner.
- Workers: a training's pools run as many workers as pib leaves room for, decided again between layouts: the
  smallest of the configured maximum, the cores pib leaves idle and (free RAM - reserve) / worker_mb; never
  fewer than one.
- Pauses: recording, tests and training wait at the next layout or batch while a skill runs on pib, while pib's
  motors move, while pib's own CPU load is above pib_cpu_pause_pct, or while free RAM is below ram_reserve_gb;
  they go on by themselves. The Queue shows "paused: pib busy" and the reason (progress.json "paused").
- Heat: the CPU temperature and the firmware's throttling flags are logged during jobs; a Pi that throttles gets
  a cooling hint in the Queue.

Settings: config/skill_lab.yaml, pib_guard. The robot's state (a skill running, motors moving) comes from
pib_state.json, which the service's Monitor writes from rosbridge (/skill_runner/status, /joint_states), and from
robot_run.json, which the job queue writes while one of the Skill Lab's own robot runs is going.
"""

from __future__ import annotations

import json
import math
import os
import platform
import threading
import time
from collections import deque
from pathlib import Path

from .config import settings
from .store import now_iso, read_json, write_json

STATE_FILE = "pib_state.json"
ROBOT_RUN_FILE = "robot_run.json"


def _cfg() -> dict:
    return settings().get("pib_guard") or {}


def _read(path: str) -> str | None:
    try:
        return Path(path).read_text()
    except OSError:
        return None


# ---- priority (job processes) ---------------------------------------------------------------------------
_IOPRIO_SET = {"x86_64": 251, "aarch64": 30, "armv7l": 314, "armv6l": 314, "i686": 289}


def lower_priority(mode: str | None = None) -> str:
    """This process (and every process and thread it starts afterwards) at the lowest priority: SCHED_IDLE, else
    nice 19; I/O in the idle class. Run in the job's child before exec (subprocess preexec_fn). Returns what took."""
    mode = mode or str(_cfg().get("priority", "idle"))
    if mode == "normal":
        return "normal"
    took = []
    if mode == "idle" and hasattr(os, "SCHED_IDLE"):
        try:
            os.sched_setscheduler(0, os.SCHED_IDLE, os.sched_param(0))
            took.append("SCHED_IDLE")
        except (OSError, AttributeError):
            pass
    try:
        os.setpriority(os.PRIO_PROCESS, 0, 19)
        took.append("nice 19")
    except OSError:
        pass
    nr = _IOPRIO_SET.get(platform.machine())
    if nr:
        try:
            import ctypes
            libc = ctypes.CDLL(None, use_errno=True)
            if libc.syscall(nr, 1, 0, 3 << 13) == 0:     # IOPRIO_WHO_PROCESS, this process, IOPRIO_CLASS_IDLE
                took.append("I/O idle")
        except Exception:
            pass
    return ", ".join(took) or "unchanged"


# ---- what the machine has free -----------------------------------------------------------------------------
def mem_available() -> int | None:
    for line in (_read("/proc/meminfo") or "").splitlines():
        if line.startswith("MemAvailable:"):
            return int(line.split()[1]) * 1024
    return None


def mem_pressure() -> float | None:
    """/proc/pressure/memory "some" avg10, %."""
    for line in (_read("/proc/pressure/memory") or "").splitlines():
        if line.startswith("some"):
            for part in line.split():
                if part.startswith("avg10="):
                    return float(part[6:])
    return None


def _host_ticks() -> tuple[float, float] | None:
    """(busy, total) seconds of all CPUs since boot, from /proc/stat (host-wide also inside a container)."""
    line = (_read("/proc/stat") or "").splitlines()[:1]
    if not line or not line[0].startswith("cpu "):
        return None
    v = [float(x) for x in line[0].split()[1:]]
    hz = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100
    busy = sum(v[i] for i in (0, 1, 2, 5, 6, 7) if i < len(v))
    total = busy + v[3] + (v[4] if len(v) > 4 else 0.0)
    return busy / hz, total / hz


def _cgroup_usage() -> float | None:
    """CPU seconds the Skill Lab's container has used (cgroup v2, then v1)."""
    for line in (_read("/sys/fs/cgroup/cpu.stat") or "").splitlines():
        if line.startswith("usage_usec"):
            return int(line.split()[1]) / 1e6
    v1 = _read("/sys/fs/cgroup/cpuacct/cpuacct.usage")
    return int(v1) / 1e9 if v1 and v1.strip().isdigit() else None


def _session_usage(sid: int | None = None) -> float:
    """CPU seconds used by the processes of this job's session (the job and its workers), without cgroups."""
    sid = os.getsid(0) if sid is None else sid
    hz = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100
    total = 0.0
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        st = _read(f"/proc/{d}/stat")
        if not st:
            continue
        rest = st[st.rfind(")") + 2:].split()
        try:
            if int(rest[3]) == sid:                  # field 6: session id
                total += (int(rest[11]) + int(rest[12])) / hz        # utime, stime
        except (IndexError, ValueError):
            continue
    return total


def own_cpu_mode() -> str:
    mode = str(_cfg().get("own_cpu", "auto"))
    if mode == "auto":
        return "cgroup" if Path("/.dockerenv").exists() and _cgroup_usage() is not None else "session"
    return mode


def _thermal() -> dict:
    t = _read("/sys/class/thermal/thermal_zone0/temp")
    temp = round(int(t) / 1000, 1) if t and t.strip().lstrip("-").isdigit() else None
    flags = None
    f = _read("/sys/devices/platform/soc/soc:firmware/get_throttled")
    if f and f.strip():
        try:
            flags = int(f.strip(), 0)
        except ValueError:
            flags = None
    return {"temp_c": temp, "throttled_flags": flags}


# ---- the guard (inside job processes) ------------------------------------------------------------------------
class Guard:
    """What pib leaves free, and the waiting when it leaves nothing. One per job process."""

    def __init__(self, cfg: dict | None = None, data_dir: Path | None = None):
        cfg = {**_cfg(), **(cfg or {})}
        self.enabled = bool(cfg.get("enabled", True))
        self.reserve = float(cfg.get("ram_reserve_gb", 1.5)) * 2 ** 30
        self.cpu_pause = float(cfg.get("pib_cpu_pause_pct", 50))
        self.cpu_resume = float(cfg.get("pib_cpu_resume_pct", max(5.0, self.cpu_pause - 15)))
        self.check_s = float(cfg.get("check_s", 2.0))
        self.window_s = float(cfg.get("cpu_window_s", 10.0))
        self.worker_mb = float(cfg.get("worker_mb", 300))
        self.state_stale_s = float(cfg.get("state_stale_s", 5.0))
        self.robot = bool(settings().get("training.pause_when_robot_runs", True)) and bool(cfg.get("pause_when_robot_runs", True))
        self.motors = bool(cfg.get("pause_when_motors_move", True))
        self.hint_c = float(cfg.get("hot_c", 80.0))
        self.data_dir = Path(data_dir) if data_dir else settings().data_dir
        self.own_mode = own_cpu_mode()
        self.cores = os.cpu_count() or 1
        self.samples: deque = deque()
        self.paused = False
        self.last_check = 0.0
        self.last_reason: str | None = None
        self.thermal = {"temp_c": None, "max_c": None, "throttled": False, "flags": None}
        self.last_thermal = 0.0
        self.pauses: list[dict] = []
        self._sample()

    # -- readings
    def _own(self) -> float:
        if self.own_mode == "cgroup":
            v = _cgroup_usage()
            if v is not None:
                return v
        return _session_usage()

    def _sample(self) -> None:
        h = _host_ticks()
        if h is None:
            return
        now = time.time()
        self.samples.append((now, h[0], h[1], self._own()))
        while len(self.samples) > 2 and now - self.samples[1][0] >= self.window_s:
            self.samples.popleft()

    def pib_cpu_pct(self) -> float | None:
        """pib's own CPU load: all CPU time on the machine but the Skill Lab's, % of all cores, over the window."""
        self._sample()
        if len(self.samples) < 2:
            return None
        (t0, b0, tot0, o0), (t1, b1, tot1, o1) = self.samples[0], self.samples[-1]
        if tot1 - tot0 <= 0 or t1 - t0 < 0.5:
            return None
        return max(0.0, 100.0 * ((b1 - b0) - (o1 - o0)) / (tot1 - tot0))

    def robot_state(self) -> dict:
        st = read_json(self.data_dir / STATE_FILE) or {}
        fresh = st.get("t") and time.time() - float(st["t"]) < self.state_stale_s
        run = read_json(self.data_dir / ROBOT_RUN_FILE) or {}
        return {"skill_running": bool(run.get("running")) or bool(fresh and st.get("skill_running")),
                "motors_moving": bool(fresh and st.get("motors_moving")), "known": bool(fresh)}

    # -- decisions
    def reason(self, force: bool = False) -> str | None:
        """Why the Skill Lab should wait now (pib is busy), or None. Checked at most every check_s seconds."""
        if not self.enabled:
            return None
        now = time.time()
        if not force and now - self.last_check < self.check_s:
            return self.last_reason
        self.last_check = now
        why = None
        rs = self.robot_state()
        if self.robot and rs["skill_running"]:
            why = "a skill runs on pib"
        elif self.motors and rs["motors_moving"]:
            why = "pib's motors are moving"
        else:
            cpu = self.pib_cpu_pct()
            limit = self.cpu_resume if self.paused else self.cpu_pause
            if cpu is not None and cpu > limit:
                why = f"pib's own software uses {cpu:.0f} % of the CPU (limit {self.cpu_pause:.0f} %)"
            else:
                avail = mem_available()
                if avail is not None and avail < self.reserve:
                    why = (f"{avail / 2**30:.1f} GB RAM free, pib keeps {self.reserve / 2**30:.1f} GB")
        self.last_reason = why
        return why

    def ram_short(self) -> bool:
        """Less free RAM than the reserve and one worker: idle workers' memory should go back to pib."""
        avail = mem_available()
        return avail is not None and avail < self.reserve + self.worker_mb * 2 ** 20

    def workers(self, maximum: int, running: int = 0) -> int:
        """Workers that fit beside pib now: at most `maximum`, the cores pib leaves idle, and what the free RAM
        above the reserve holds at worker_mb each, the `running` workers' own RAM counted as theirs; >= 1."""
        if not self.enabled:
            return max(1, int(maximum))
        n = max(1, int(maximum))
        cpu = self.pib_cpu_pct()
        if cpu is not None:
            n = min(n, max(1, int(math.floor(self.cores * (1 - cpu / 100.0) + 0.25))))
        avail = mem_available()
        if avail is not None:
            n = min(n, max(1, int(running) + int((avail - self.reserve) // (self.worker_mb * 2 ** 20))))
        return max(1, n)

    def tick(self, prog=None) -> None:
        """The temperature and throttling, every 10 s at most; into progress.json's "thermal" and the job log."""
        now = time.time()
        if now - self.last_thermal < 10:
            return
        self.last_thermal = now
        th = _thermal()
        if th["temp_c"] is not None:
            self.thermal["temp_c"] = th["temp_c"]
            self.thermal["max_c"] = max(self.thermal["max_c"] or th["temp_c"], th["temp_c"])
        if th["throttled_flags"] is not None:
            self.thermal["flags"] = hex(th["throttled_flags"])
            if th["throttled_flags"] & 0xF:              # under-voltage, capped, throttled, soft limit: now
                self.thermal["throttled"] = True
        hot = (self.thermal["max_c"] or 0) >= self.hint_c
        self.thermal["hint"] = ("pib's Pi throttles: an Active Cooler (or more air) keeps trainings at full speed"
                                if self.thermal["throttled"] else
                                ("pib's Pi runs hot: an Active Cooler keeps it from throttling" if hot else None))
        if prog is not None and hasattr(prog, "set_extra") and any(v is not None for v in self.thermal.values()):
            prog.set_extra(thermal=dict(self.thermal))

    def wait(self, prog=None, stage: str | None = None, before=None) -> float:
        """Wait here (a layout or batch boundary) while pib is busy; seconds waited. `before` runs once before the
        wait (a checkpoint). The progress shows "paused: pib busy" with the reason until it goes on."""
        self.tick(prog)
        why = self.reason()
        if why is None:
            return 0.0
        if before is not None:
            before()
        t0 = time.time()
        self.paused = True
        from .pipeline import common
        common.log(f"paused: pib busy ({why})")
        last_msg = None
        while why is not None:
            if prog is not None and hasattr(prog, "note") and why != last_msg:
                prog.note(f"paused: pib busy ({why})", paused=why, paused_since=now_iso())
                last_msg = why
            time.sleep(self.check_s)
            self.tick(prog)
            why = self.reason(force=True)
        self.paused = False
        waited = time.time() - t0
        self.pauses.append({"reason": last_msg, "s": round(waited, 1)})
        common.log(f"going on after {waited:.0f} s (pib no longer busy)")
        if prog is not None and hasattr(prog, "note"):
            prog.note("going on: pib is no longer busy", paused=None, paused_since=None)
        return waited

    def summary(self) -> dict:
        return {"pauses": len(self.pauses), "paused_s": round(sum(p["s"] for p in self.pauses), 1),
                "thermal": {k: v for k, v in self.thermal.items() if v is not None}, "own_cpu": self.own_mode}


_GUARD: Guard | None = None


def guard() -> Guard | None:
    """The job process's guard (None when pib_guard.enabled is false)."""
    global _GUARD
    if _GUARD is None and bool(_cfg().get("enabled", True)):
        _GUARD = Guard()
    return _GUARD


# ---- the job queue's flag for its own robot runs ----------------------------------------------------------------
def set_robot_run(running: bool, job_id: str | None = None, data_dir: Path | None = None) -> None:
    path = Path(data_dir or settings().data_dir) / ROBOT_RUN_FILE
    if running:
        write_json(path, {"running": True, "job": job_id, "since": now_iso()})
    else:
        try:
            path.unlink()
        except OSError:
            pass


# ---- the service's watcher (pib's skill runner and motors, through rosbridge) -----------------------------------
class Monitor:
    """Watches /skill_runner/status and /joint_states through rosbridge and writes pib_state.json every second
    (a skill running: a "running" status within the last 2 s; motors moving: an arm or hand joint moved more than
    motion_rad within the last motion_window_s, held for motion_hold_s). Without rosbridge it writes nothing, and
    the guard goes by CPU, RAM and the Skill Lab's own robot runs only."""

    def __init__(self, data_dir: Path | None = None):
        cfg = _cfg()
        self.path = Path(data_dir or settings().data_dir) / STATE_FILE
        self.url = settings().get("runner.rosbridge_url")
        self.status_topic = settings().get("runner.status_topic", "/skill_runner/status")
        self.joints_topic = str(cfg.get("joint_states_topic", "/joint_states"))
        self.motion_rad = float(cfg.get("motion_rad", 0.02))
        self.window = float(cfg.get("motion_window_s", 0.5))
        self.hold = float(cfg.get("motion_hold_s", 2.0))
        self.last_running = 0.0
        self.last_motion = 0.0
        self.positions: deque = deque()
        self.connected = False
        self._stop = threading.Event()

    def on_status(self, msg: dict) -> None:
        try:
            st = json.loads(msg.get("data") or "{}")
        except ValueError:
            return
        if st.get("state") == "running":
            self.last_running = time.time()
        elif st.get("state") in ("done", "failed", "stopped"):
            self.last_running = 0.0

    def on_joints(self, msg: dict) -> None:
        now = time.time()
        pos = msg.get("position") or []
        self.positions.append((now, list(pos)))
        while self.positions and now - self.positions[0][0] > self.window:
            old_t, old = self.positions.popleft()
            if len(old) == len(pos) and pos and max(abs(a - b) for a, b in zip(old, pos)) > self.motion_rad:
                self.last_motion = now

    def state(self) -> dict:
        now = time.time()
        return {"t": now, "updated_at": now_iso(), "connected": self.connected,
                "skill_running": now - self.last_running < 2.0, "motors_moving": now - self.last_motion < self.hold}

    def run(self) -> None:
        from urllib.parse import urlparse
        try:
            import roslibpy
        except ImportError:
            return
        u = urlparse(self.url or "")
        while not self._stop.is_set():
            ros = None
            try:
                ros = roslibpy.Ros(host=u.hostname, port=u.port or 9090)
                ros.run(timeout=5)
                self.connected = True
                roslibpy.Topic(ros, self.status_topic, "std_msgs/String").subscribe(self.on_status)
                roslibpy.Topic(ros, self.joints_topic, "sensor_msgs/JointState", throttle_rate=100).subscribe(self.on_joints)
                while not self._stop.is_set() and ros.is_connected:
                    write_json(self.path, self.state())
                    self._stop.wait(1.0)
            except Exception:
                pass
            finally:
                self.connected = False
                try:
                    if ros is not None:
                        ros.close()
                except Exception:
                    pass
            self._stop.wait(10.0)                     # rosbridge not there (yet): try again later

    def start(self) -> "Monitor":
        threading.Thread(target=self.run, name="pib-monitor", daemon=True).start()
        return self

    def stop(self) -> None:
        self._stop.set()
