"""Time estimates measured on this machine, never from Claude.

Where the seconds per demonstration come from, best first:
  1. this skill's own teacher test (pipeline/teacher_test.py: seconds per layout on one core, the same program
     in the same scene the demonstrations run), times the slowdown of running `workers` demonstrations at once
     (measured by the speed test, else by the trainings on this machine, else estimates.parallel_factor);
  2. the last training in the same scene on this machine (pipeline/train_pipeline.py writes speeds.json);
  3. the speed test (pipeline/benchmark.py: the cube scene, and a described reference scene for scenes
     described in words: a mug carried to a coaster);
  4. the laptop reference numbers in skill_lab.yaml (estimates.reference), scaled by the core count.
Training time: an epoch budget's steps times this machine's seconds per step (the speed test's training
benchmark, or the last training of the same network here), or a recipe's own wall-clock budget (templates before
8 Dec 2026). Before 20 Nov 2026 a described scene borrowed the cube
scene's speed test: the first described-scene training (mug to coaster, 4-core VM, 3 workers) was estimated at
60 min; its demonstrations took a median 4.2 s each against the cube's 1.8 s alone, about 100 min in all (the job
itself ran 5 h 22 min because the laptop slept for 3.6 h in the middle). The median per demonstration ignores such
pauses."""

from __future__ import annotations

import math
import os
import platform
from pathlib import Path

from .config import settings
from .store import now_iso, read_json, write_json

KEEP_TRAININGS = 30


def machine() -> dict:
    vendor = product = ""
    for name, var in (("sys_vendor", "vendor"), ("product_name", "product")):
        try:
            value = Path(f"/sys/class/dmi/id/{name}").read_text().strip()
        except OSError:
            value = ""
        if var == "vendor":
            vendor = value
        else:
            product = value
    cpu = ""
    try:
        info = {}
        for line in Path("/proc/cpuinfo").read_text().splitlines():
            if ":" in line:
                k, v = line.split(":", 1)
                info.setdefault(k.strip().lower(), v.strip())
        model = info.get("model", "")
        cpu = info.get("model name") or (model if not model.isdigit() else "") or info.get("hardware", "")
    except OSError:
        pass
    virtual = any(v in (vendor + product).lower() for v in ("virtualbox", "innotek", "vmware", "qemu", "kvm"))
    return {"cores": os.cpu_count() or 1, "arch": platform.machine(), "cpu": cpu, "vendor": vendor,
            "product": product, "virtual_machine": virtual,
            "label": ("VirtualBox" if "virtualbox" in (vendor + product).lower() or "innotek" in vendor.lower()
                      else ("virtual machine" if virtual else (product or platform.node())))}


def _end_at(total_min: float) -> str:
    """When a job of total_min minutes started now ends (UTC, ISO 8601; the Studio shows it in local time)."""
    from datetime import datetime, timedelta, timezone
    return (datetime.now(timezone.utc) + timedelta(minutes=float(total_min))).isoformat(timespec="minutes")


def benchmark() -> dict | None:
    return read_json(settings().data_dir / settings().get("estimates.benchmark_file", "benchmark.json"))


def _speeds_path() -> Path:
    return settings().data_dir / settings().get("estimates.speeds_file", "speeds.json")


def speeds() -> dict:
    return read_json(_speeds_path()) or {"trainings": []}


def record_training(scene_id: str, skill_id: str, workers: int, s_per_demo: float | None, s_per_test: float | None,
                    teacher_s_per_layout: float | None, data_min: float | None, tests_min: float | None,
                    train_min: float | None, training: dict | None = None) -> dict:
    """What a finished training measured (seconds per demonstration and per test layout with `workers` running
    at once), kept for the next estimates on this machine. Returns the entry (also stored with the skill)."""
    entry = {"measured_at": now_iso(), "scene": scene_id, "skill_id": skill_id, "cores": os.cpu_count() or 1,
             "workers": int(workers), "s_per_demo": s_per_demo, "s_per_test": s_per_test,
             "teacher_s_per_layout": teacher_s_per_layout, "data_min": data_min, "tests_min": tests_min,
             "train_min": train_min}
    if training:                                   # the network's own speed and size, for epoch-budget estimates
        entry["training"] = training
    if s_per_demo and teacher_s_per_layout:
        entry["parallel_factor"] = round(float(s_per_demo) / float(teacher_s_per_layout), 3)
    doc = speeds()
    doc["trainings"] = (doc.get("trainings") or [])[-(KEEP_TRAININGS - 1):] + [entry]
    try:
        write_json(_speeds_path(), doc)
    except OSError:
        pass
    return entry


def _last_training(scene_id: str, cores: int) -> dict | None:
    for t in reversed(speeds().get("trainings") or []):
        if t.get("scene") == scene_id and int(t.get("cores") or 0) == cores and t.get("s_per_demo"):
            return t
    return None


def parallel_factor() -> tuple[float, str]:
    """How much slower one demonstration runs while `workers` of them run at once than alone on one core."""
    cores = os.cpu_count() or 1
    # real trainings first: thousands of demonstrations against the speed test's three (20 Nov, VM: the speed test
    # said 1.40, the right pour's training measured 1.20 and the mug's 1.06)
    got = [float(t["parallel_factor"]) for t in (speeds().get("trainings") or [])
           if t.get("parallel_factor") and int(t.get("cores") or 0) == cores][-5:]
    if got:
        got.sort()
        return got[len(got) // 2], f"the last {len(got)} training{'s' if len(got) > 1 else ''} on this machine"
    bench = benchmark() or {}
    par = bench.get("parallel") or {}
    if par.get("factor") and int(bench.get("cores") or 0) == cores:
        return float(par["factor"]), f"speed test {str(bench.get('measured_at', ''))[:10]}"
    return float(settings().get("estimates.parallel_factor", 1.3)), "assumed until measured"


def _flops(width: int, depth: int, batch: int, dx: int = 112, dy: int = 70) -> float:
    return float(batch) * (dx * width + (depth - 1) * width * width + width * dy)


def samples_per_layout(scene_id: str) -> tuple[float, str]:
    """Training samples (ticks) one recorded layout gives in this scene: the last trainings in the scene on any
    machine (speeds.json), else the configured guess."""
    for t in reversed(speeds().get("trainings") or []):
        tr = t.get("training") or {}
        if t.get("scene") == scene_id and tr.get("train_samples") and tr.get("layouts"):
            n = (float(tr["train_samples"]) + float(tr.get("val_samples") or 0)) / float(tr["layouts"])
            return n, f"the last training in this scene ({n:.0f} samples a layout)"
    ref = settings().get("estimates.samples_per_layout") or {}
    n = float(ref.get(scene_id) or ref.get("default") or 1000)
    return n, f"about {n:.0f} samples a layout (assumed until a training in this scene has run)"


def seconds_per_step(width: int, depth: int, batch: int) -> tuple[float, str, str]:
    """Seconds per training step of this network on this machine: a training here with the same network, the
    speed test's training benchmark (scaled by the arithmetic if it timed another network), else a reference."""
    from .pipeline.benchmark import network_key
    key, cores = network_key(width, depth, batch), os.cpu_count() or 1
    for t in reversed(speeds().get("trainings") or []):
        tr = t.get("training") or {}
        if int(t.get("cores") or 0) == cores and tr.get("s_per_step") and \
                network_key(tr.get("width") or 0, tr.get("depth") or 0, tr.get("batch") or 0) == key:
            return float(tr["s_per_step"]), f"measured: the last training of this network here ({str(t.get('measured_at', ''))[:10]})", "measured"
    bench = benchmark() or {}
    nets = ((bench.get("training") or {}).get("networks") or {}) if int(bench.get("cores") or 0) == cores else {}
    if key in nets:
        return float(nets[key]), f"speed test {str(bench.get('measured_at', ''))[:10]}", "speed test"
    if nets:
        k0, v0 = next(iter(nets.items()))
        w0, rest = k0.split("x")
        d0, b0 = rest.split("_b")
        v = float(v0) * _flops(width, depth, batch) / _flops(int(w0), int(d0), int(b0))
        return v, f"speed test {str(bench.get('measured_at', ''))[:10]}, scaled from {k0}", "speed test"
    ref = settings().get("estimates.reference_s_per_step") or {}
    if key in ref:
        return float(ref[key]), "reference (the 4-core VM, 22 Nov), rough until the speed test has run", "rough"
    v = float(ref.get("1024x3_b2048", 0.25)) * _flops(width, depth, batch) / _flops(1024, 3, 2048)
    return v, "reference, scaled; rough until the speed test has run", "rough"


def training_minutes(scene_id: str, recipe: dict, layouts: int, minutes=None, epochs=None) -> dict:
    """Minutes of training: an epoch budget's steps times this machine's seconds per step (8 Dec 2026), capped by
    training.minutes if set; or the recipe's own wall-clock budget (templates before 8 Dec)."""
    tr = recipe["training"]
    minutes = tr.get("minutes") if minutes is None else minutes
    epochs = tr.get("epochs") if epochs is None else epochs
    if not epochs:
        return {"minutes": float(minutes) + 1.0, "epochs": None, "basis": "the recipe's training time", "quality": "budget"}
    net = recipe["network"]
    spl, sbasis = samples_per_layout(scene_id)          # per recorded layout: the unusable ones count as none
    samples = spl * layouts
    sps, basis, quality = seconds_per_step(int(net["width"]), int(net["depth"]), int(tr["batch"]))
    m = float(epochs) * math.ceil(samples / int(tr["batch"])) * sps / 60 + 1.0
    capped = bool(minutes) and m > float(minutes) + 1.0
    if capped:
        m = float(minutes) + 1.0
    return {"minutes": m, "epochs": float(epochs), "basis": f"{sps * 1000:.0f} ms a step ({basis}); {sbasis}",
            "quality": quality, "samples": int(samples), "capped": capped}


def estimate(scene_id: str, recipe: dict, test_layouts: int | None = None, skill: dict | None = None) -> dict:
    s = settings()
    from . import catalogue
    generic = catalogue.is_generic(scene_id)
    workers = s.workers()
    cores = os.cpu_count() or 1
    test_ratio = float(s.get("estimates.test_ratio", 1.4))
    factor, fbasis = parallel_factor()
    teacher = ((skill or {}).get("results") or {}).get("teacher_test") or {}
    t_skill = teacher.get("s_per_layout") if int(teacher.get("cores") or cores) == cores else None
    last = _last_training(scene_id, cores)
    bench = benchmark()
    bench_scene = ((bench or {}).get("scenes") or {}).get("generic" if generic else scene_id)
    if t_skill:
        s_one = float(t_skill)
        s_demo, s_test = s_one * factor, s_one * factor * test_ratio
        basis = (f"measured: this skill's teacher test, {s_one:.1f} s per layout on one core, x {factor:.2f} "
                 f"with {workers} at once ({fbasis})")
        quality = "measured"
    elif last:
        s_demo = float(last["s_per_demo"])
        s_test = float(last.get("s_per_test") or s_demo * test_ratio)
        s_one = float(last.get("teacher_s_per_layout") or s_demo / factor)
        basis = f"measured: the last training in this scene on this machine ({str(last.get('measured_at', ''))[:10]})"
        quality = "measured"
    elif bench_scene:
        s_one = float(bench_scene["s_per_demo"])
        s_demo = s_one * factor
        s_test = float(bench_scene.get("s_per_test", s_one * test_ratio)) * factor
        what = "described reference scene" if generic else "this scene"
        basis = (f"measured: speed test on this machine ({str(bench.get('measured_at', ''))[:10]}, {what}) "
                 f"x {factor:.2f} with {workers} at once ({fbasis}); this skill's teacher test will measure it")
        quality = "speed test"
    else:
        refs = s.get("estimates.reference") or {}
        ref = refs.get(scene_id) or (refs.get("generic") if generic else None) or {}
        ref_cores = float(s.get("estimates.reference_cores", 8))
        per_core_min = float(ref.get("demos_per_core_min", 4.0))
        s_demo = 60.0 / per_core_min * 1.1
        s_test = float(ref.get("test_s_per_layout_core", s_demo * 1.3)) * 1.1
        s_one = float(ref.get("teacher_test_s_per_layout", s_demo))
        basis = (f"laptop reference ({int(ref_cores)} cores), scaled to {cores} cores; rough until the speed "
                 f"test or this skill's teacher test has run")
        quality = "rough"
    n_test = int(test_layouts or s.get("twin.test_layouts", 5))
    layouts = int(recipe["data"]["layouts"])
    data_min = layouts * s_demo / workers / 60 * 1.05
    tinfo = training_minutes(scene_id, recipe, layouts)
    train_min = tinfo["minutes"]
    tests_min = int(recipe["tests"]["layouts"]) * s_test / workers / 60 * 1.05
    teacher_min = n_test * s_one / 60
    # training in steps: the estimate is the whole way (every step); early_total_min if the first quick test passes
    steps = recipe.get("steps") or {}
    sizes = [int(x) for x in steps.get("layouts") or []]
    early = None
    if len(sizes) >= 2:
        smins = steps.get("minutes") or [recipe["training"].get("minutes")] * len(sizes)
        seps = steps.get("epochs") or [recipe["training"].get("epochs")] * len(sizes)
        mins = [training_minutes(scene_id, recipe, n, minutes=m, epochs=e)["minutes"] - 1.0
                for n, m, e in zip(sizes, smins, seps)]
        quick_min = int(steps.get("quick_tests") or 30) * s_test / workers / 60 * 1.05
        layouts = sizes[-1]
        data_min = layouts * s_demo / workers / 60 * 1.05
        early = sizes[0] * s_demo / workers / 60 * 1.05 + mins[0] + 1.0 + quick_min + tests_min + 0.5
        train_min = sum(m + 1.0 for m in mins)
        tests_min = tests_min + quick_min * (len(sizes) - 1)
    # correction rounds (described scenes): per layout the network's part (up to the grasp, about 40 % of a test
    # layout) and the teacher's whole program again; then the training and the tests once more
    # (counted into the data, training and tests minutes the Studio shows, and given apart as corrections_min)
    corr = recipe.get("corrections") or {}
    rounds = int(corr.get("rounds") or 0) if generic else 0
    c_data = rounds * int(corr.get("layouts") or 0) * (s_demo + 0.4 * s_test) / workers / 60 * 1.05
    corr_min = c_data + rounds * (train_min + tests_min)
    data_min, train_min, tests_min = data_min + c_data, train_min * (1 + rounds), tests_min * (1 + rounds)
    total = data_min + train_min + tests_min + 0.5
    out = {"teacher_test_min": round(teacher_min, 1), "data_min": round(data_min, 1), "training_min": round(train_min, 1),
           "tests_min": round(tests_min, 1), "total_min": round(total, 1), "layouts": layouts,
           "test_layouts": int(recipe["tests"]["layouts"]), "workers": workers, "basis": basis, "quality": quality,
           "s_per_demo": round(s_demo, 2), "parallel_factor": round(factor, 3),
           "training_epochs": tinfo["epochs"], "training_basis": tinfo["basis"], "training_quality": tinfo["quality"],
           "end_at": _end_at(total)}
    if tinfo.get("capped"):
        out["training_capped"] = True
    if rounds:
        out.update(corrections_min=round(corr_min, 1), correction_rounds=rounds, correction_layouts=int(corr.get("layouts") or 0))
    if early is not None:
        out.update(early_total_min=round(early + corr_min, 1), steps=sizes)
    return out
