"""Speed test: how long one demonstration takes on this machine, alone on one core and with `workers` at once,
and (8 Dec 2026) how long one training step of the templates' networks takes.

Three parts: the cube scene's reference program (alone), a described reference scene (alone: a 7 cm mug carried
to a coaster, as the first described-scene training), and the described one again with `workers` demonstrations
running at once (the slowdown factor every estimate multiplies by). Scenes described in words used to borrow the
cube's number: the mug-to-coaster training was estimated at 60 min and needed about 100 (a median 4.2 s per
demonstration with 3 workers on the 4-core VM, against the cube's 1.8 s alone; 20 Nov 2026)."""

from __future__ import annotations

import time
from pathlib import Path

from ..config import settings
from ..store import now_iso, write_json
from . import common

REFERENCE_PROGRAM = {
    "skill": "benchmark_red_to_pad", "scene": "cube_table", "target": {"object": "cube_red", "place": "pad_red"},
    "steps": [{"block": "look"}, {"block": "pick", "object": "cube_red"}, {"block": "carry", "to": "pad_red"},
              {"block": "place", "to": "pad_red"}, {"block": "release"}, {"block": "retreat"}, {"block": "ready"}],
    "success": {"test": "on_place", "object": "cube_red", "place": "pad_red"}}

REFERENCE_SCENE = {
    "label": "Speed test mug and coaster",
    "description": "The speed test's described scene: a white mug in front of pib's right arm and a blue coaster.",
    "objects": [{"id": "mug", "label": "white mug", "shape": "cup", "size_cm": [7, 12], "mass_g": 120, "colour": "white"}],
    "places": [{"id": "coaster", "label": "blue coaster", "kind": "coaster", "colour": "blue"}]}

REFERENCE_DESCRIBED = {
    "skill": "benchmark_mug_to_coaster", "scene": None, "target": {"object": "mug", "place": "coaster"},
    "steps": [{"block": "look"}, {"block": "pick", "object": "mug", "grasp": "auto"}, {"block": "carry", "to": "coaster"},
              {"block": "place", "to": "coaster"}, {"block": "release"}, {"block": "retreat"}, {"block": "ready"}],
    "success": {"test": "on_place", "object": "mug", "place": "coaster"}}

_W: dict = {}


def described_program() -> dict:
    from .. import scene_spec
    reg = scene_spec.register(REFERENCE_SCENE, source="speed_test")
    return {**REFERENCE_DESCRIBED, "scene": reg["id"]}


def _timed(program: dict, seed: int) -> float:
    from .. import interpreter
    t0 = time.time()
    interpreter.run_program(program, seed, record=False).pop("_twin", None)
    return time.time() - t0


def _par_init(servo_mode: str, program: dict) -> None:
    from .. import twinenv
    twinenv.prepare(servo_mode)
    _W["program"] = program


def _par_one(seed: int) -> float:
    return _timed(_W["program"], seed)


def _median(xs: list[float]) -> float:
    xs = sorted(xs)
    return xs[len(xs) // 2]


# Networks the training benchmark times (width, depth, batch): the 2.29 M-parameter network of the dice, cube and
# six-object templates, and the coarse templates' smaller one; 8 frames of 14 inputs, 10 commands of 7.
TRAIN_NETWORKS = ((1024, 3, 2048), (512, 3, 1024))


def network_key(width: int, depth: int, batch: int) -> str:
    return f"{int(width)}x{int(depth)}_b{int(batch)}"


def training_benchmark(threads: int, batches: int = 300, warmup: int = 10) -> dict:
    """Seconds per training step on this machine (8 Dec 2026), for the epoch budgets' estimates: synthetic data
    through the windowed loader's batch building, the templates' networks, AdamW and the smooth-L1 loss, as in
    train_pipeline.train. `threads` torch threads; the job runs at the Skill Lab's priority."""
    import numpy as np
    import torch
    import torch.nn as nn
    from .train_pipeline import Windowed
    torch.set_num_threads(int(threads))
    rng = np.random.default_rng(0)
    ticks, fo, fa, H, S, K = 200_000, 14, 7, 8, 5, 10
    F = rng.normal(size=(ticks, fo)).astype(np.float32)
    A = rng.normal(size=(ticks, fa)).astype(np.float32)
    seg_len = 600
    start = (np.arange(ticks) // seg_len * seg_len).astype(np.int32)
    end = np.minimum(start + seg_len - 1, ticks - 1).astype(np.int32)
    W = Windowed(F, A, start, end, np.arange(ticks, dtype=np.int32), None, H, S, K, [[0, 6, 0]], True)
    out = {"threads": int(threads), "batches": int(batches), "networks": {}}
    for width, depth, B in TRAIN_NETWORKS:
        torch.manual_seed(0)
        layers, d_in = [], W.dx
        for _ in range(depth):
            layers += [nn.Linear(d_in, width), nn.LayerNorm(width), nn.GELU(approximate="tanh")]
            d_in = width
        layers.append(nn.Linear(d_in, W.dy))
        net = nn.Sequential(*layers)
        opt = torch.optim.AdamW(net.parameters(), lr=1e-3, weight_decay=1e-4)
        lossf = nn.SmoothL1Loss(beta=0.2)
        t0 = None
        for k in range(warmup + batches):
            if k == warmup:
                t0 = time.time()
            X, Y = W.gather(rng.integers(0, ticks, B))
            loss = lossf(net(torch.from_numpy(X)), torch.from_numpy(Y))
            opt.zero_grad(set_to_none=True)
            loss.backward()
            opt.step()
        out["networks"][network_key(width, depth, B)] = round((time.time() - t0) / batches, 5)
    return out


def run(job_dir: Path, spec: dict) -> dict:
    from .. import twinenv
    s = settings()
    servo_mode = s.get("twin.servo_mode", "0")
    twinenv.prepare(servo_mode)
    from .. import estimates
    n = int(spec.get("layouts") or 4)
    n_desc = int(spec.get("described_layouts") or 3)
    workers = int(spec.get("workers") or s.workers())
    prog = common.Progress(job_dir, {"bench": ("Cube scene, one core", 0.20), "described": ("Described scene, one core", 0.30),
                                     "parallel": (f"Described scene, {workers} at once", 0.30),
                                     "training": ("Training speed (a few hundred batches)", 0.20)})
    times = []
    for k in range(n):
        prog.update("bench", k / n, f"demonstration {k + 1} of {n}")
        times.append(_timed(REFERENCE_PROGRAM, 900000 + k))
    s_demo = _median(times)
    desc = described_program()
    d_times = []
    for k in range(n_desc):
        prog.update("described", k / n_desc, f"mug to coaster {k + 1} of {n_desc}")
        d_times.append(_timed(desc, 910000 + k))
    s_desc = _median(d_times)
    prog.update("parallel", 0.0, f"{workers} demonstrations at once")
    with common.pool(workers, _par_init, (servo_mode, desc)) as p:
        par = list(p.imap_unordered(_par_one, [920000 + k for k in range(workers)], chunksize=1))
    factor = max(1.0, _median(par) / max(1e-6, s_desc))
    out = {"measured_at": now_iso(), "cores": estimates.machine()["cores"], "machine": estimates.machine(),
           "scenes": {"cube_table": {"s_per_demo": round(s_demo, 2), "s_per_test": round(s_demo * 1.4, 2),
                                     "runs": [round(t, 2) for t in times]},
                      "generic": {"s_per_demo": round(s_desc, 2), "s_per_test": round(s_desc * 1.4, 2),
                                  "runs": [round(t, 2) for t in d_times], "scene": desc["scene"],
                                  "program": "mug to coaster (speed test)"}},
           "parallel": {"workers": workers, "factor": round(factor, 3), "runs": [round(t, 2) for t in par]}}
    threads = int(spec.get("threads") or s.torch_threads())
    batches = int(spec.get("train_batches") or s.get("estimates.train_benchmark_batches", 300))
    prog.update("training", 0.0, f"{batches} training batches per network, {threads} threads")
    out["training"] = training_benchmark(threads, batches)
    write_json(s.data_dir / s.get("estimates.benchmark_file", "benchmark.json"), out)
    tsec = out["training"]["networks"]
    prog.update("training", 1.0, f"cube {s_demo:.1f} s, described {s_desc:.1f} s per demonstration on one core; "
                                 f"x{factor:.2f} with {workers} at once; training "
                                 + ", ".join(f"{k} {v * 1000:.0f} ms a step" for k, v in tsec.items()))
    return {"ok": True, **out}


def main():
    args = common.parse("Speed test for time estimates")
    out = run(Path(args.job), common.job_spec(Path(args.job)))
    common.save_json(Path(args.job) / "result.json", out)


if __name__ == "__main__":
    main()
