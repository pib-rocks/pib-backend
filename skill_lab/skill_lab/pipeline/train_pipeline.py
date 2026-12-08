"""Studio step 4 ("Start training"): demonstrations -> network -> ONNX export -> tests on new layouts.

The recipe is the skill's train.json (a copy of a template in config/train_templates); the teacher is
the skill's checked teacher.json run by the interpreter. The math is tools/train_big.py's, unchanged:
input = 8 frames of the cube_cam observation 0.1 s apart (newest first), target = the teacher's next
10 commands (arm relative to the joints as read, hand absolute), MLP of Linear -> LayerNorm -> GELU,
AdamW, smooth-L1 loss, cosine learning rate over a wall-clock budget, validation held out by seed.
"""

from __future__ import annotations

import glob
import json
import math
import os
import time
from pathlib import Path

import numpy as np

from ..config import settings
from ..store import SkillStore, now_iso, read_json, write_json
from . import common

STAGES = {"data": ("Recording demonstrations", 0.55), "train": ("Training the network", 0.33),
          "export": ("Exporting to ONNX", 0.02), "test": ("Testing on new layouts", 0.10)}

_W: dict = {}
_GUARD = None                                      # pib first: the job's pibguard.Guard (run() sets it)


# ---- demonstrations ---------------------------------------------------------------------------------
def _worker_init(servo_mode: str, program: dict, recipe: dict, out_dir: str):
    from .. import twinenv
    twinenv.prepare(servo_mode)
    _W.update(program=program, recipe=recipe, out=out_dir)


def _demo(seed: int) -> dict:
    from pibsim import sort_cam as SC

    from .. import interpreter
    from ..scenes import place_xy_for_network
    from .. import legacy_scenes
    program, recipe, out = _W["program"], _W["recipe"], _W["out"]
    t0 = time.time()
    d = recipe["data"]
    try:
        tw = interpreter.build_twin(program["scene"], seed, record=False, vary=d.get("vary"))
    except Exception as e:             # a layout that cannot be built is one lost layout, not a lost training
        from ..scene_spec import SceneError
        if not isinstance(e, SceneError):
            raise
        meta = {"seed": seed, "passed": False, "keep": False, "n": 0, "dart": False,
                "reason": f"layout not built: {e}"[:200], "wall_s": round(time.time() - t0, 2), "seg_ticks": [],
                "grips": [], "close_ticks": []}
        with open(os.path.join(out, f"meta_{os.getpid()}.jsonl"), "a") as fh:
            fh.write(json.dumps(meta) + "\n")
        return meta
    legacy = legacy_scenes.for_scene(program["scene"])
    period = max(1, round(1.0 / d["dart_fraction"])) if d.get("dart_fraction", 0) > 0 else 0
    dart = bool(period and seed % period == 1 % period)
    if dart:
        lo, hi = d.get("dart_sd_rad", [0.003, 0.008])
        sd, decay = float(tw.rng.uniform(lo, hi)), float(d.get("dart_decay", 0.9))
        if legacy is not None:
            legacy.dart(tw, sd, decay)
        else:
            state = np.zeros(6)

            def ou():
                state[:] = decay * state + tw.rng.normal(0, sd, 6)
                return state.copy()
            tw.sim.action_noise = ou
    target = program["target"]
    rec = {"on": False, "obs": [], "act": [], "seg": [], "place_xy": None, "k": 0, "oid": target["object"], "grips": {}}
    if legacy is not None:                 # an existing training: its own network input, recorded from its own teacher
        return _demo_legacy(seed, tw, legacy, program, d, dart, rec, t0)
    generic = tw.scene is not None
    if generic:                    # a described scene: the objects_cam frame of the current segment's object and place
        from .. import objects_cam as OC
        program = interpreter.order_for_layout(program, tw)      # an "anywhere" layout: its own order of the parts
        segs = OC.program_segments(program)
        starts = {sg["start_step"]: k for k, sg in enumerate(segs)}

        def frame():
            return OC.observe(tw, rec["oid"], rec["place_xy"])
    else:
        colour = target["object"].split("_", 1)[1]

        def frame():
            return SC.observe_cam(tw.sim, tw.cam, colour, rec["place_xy"])
    inner = tw.sim._tick

    close = {}                     # segment -> its first tick with the hand closing (the corrections' takeover window)

    def tick(q_arm, hand):
        if rec["on"]:
            if hand > 0.05 and rec["k"] not in close:
                close[rec["k"]] = sum(1 for k in rec["seg"] if k == rec["k"])
            rec["obs"].append(frame())
            rec["act"].append(np.concatenate([q_arm, [hand]]).astype(np.float32))
            rec["seg"].append(rec["k"])
        inner(q_arm, hand)
    tw.sim._tick = tick

    def before_step(i, step, twin):
        if generic:
            k = starts.get(i)
            if k is not None and (k != rec["k"] or not rec["on"]):
                if rec["on"]:
                    rec["grips"][rec["k"]] = twin.sim.grip
                sg = segs[k]
                rec.update(k=k, oid=sg["object"], place_xy=OC.segment_place_xy(twin, sg))
                twin.cam.watch = sg["object"]
            if not rec["on"] and step["block"] != "look":
                if rec["place_xy"] is None:          # recording starts before the first object's step
                    sg = segs[0]
                    rec.update(k=0, oid=sg["object"], place_xy=OC.segment_place_xy(twin, sg))
                    twin.cam.watch = sg["object"]
                rec["on"] = True
            return
        if not rec["on"] and step["block"] != "look":
            rec["place_xy"] = place_xy_for_network(twin, target.get("place"))
            twin.cam.watch = target["object"]
            rec["on"] = True

    res = interpreter.run_program(program, seed, record=False, tw=tw, before_step=before_step)
    res.pop("_twin", None)
    rec["grips"][rec["k"]] = tw.sim.grip
    n = len(rec["obs"])
    keep = n >= int(d.get("min_ticks", 20)) and (res["passed"] or not d.get("keep_only_successes", True))
    if n:
        tmp = os.path.join(out, f"tmp_{seed}.npz")
        np.savez_compressed(tmp, obs=np.array(rec["obs"], np.float32), act=np.array(rec["act"], np.float32),
                            seg=np.array(rec["seg"], np.int16))
        os.replace(tmp, os.path.join(out, f"ep_{seed}.npz"))
    seg_ticks = np.bincount(np.array(rec["seg"], int)).tolist() if n else []
    meta = {"seed": seed, "passed": bool(res["passed"]), "keep": bool(keep), "n": n, "dart": dart,
            "reason": res["reason"][:200], "wall_s": round(time.time() - t0, 2), "seg_ticks": seg_ticks,
            "grips": [rec["grips"].get(k) for k in range(len(seg_ticks))],
            "close_ticks": [close.get(k) for k in range(len(seg_ticks))]}
    if tw.info.get("size_scale"):
        meta["size_scale"] = tw.info["size_scale"]
    with open(os.path.join(out, f"meta_{os.getpid()}.jsonl"), "a") as fh:
        fh.write(json.dumps(meta) + "\n")
    return meta


# ---- correction rounds (recipe "corrections"): the teacher takes over from where the network got to -------------
def _corr_init(servo_mode: str, program: dict, recipe: dict, out_dir: str, policy_json: str, close_s: list):
    _worker_init(servo_mode, program, recipe, out_dir)
    from ..onnx_policy import OnnxPolicy
    _W.update(policy=OnnxPolicy.from_policy_json(Path(policy_json)), pspec=read_json(Path(policy_json)), close_s=close_s)


def _correction(seed: int) -> dict:
    """One correction demonstration in a described scene: the network runs the layout as in its tests until a
    random moment before the hand would close (a share of the teacher's median time to the grasp in that segment),
    then the teacher finishes the program from that segment's first step. Both parts are recorded; the network's
    frames only as history (teach 0), the teacher's as training samples (teach 1): what to do from the states the
    network itself gets into (DAgger with the teacher taking over)."""
    from .. import blocks_generic as BG
    from .. import catalogue, interpreter
    from .. import objects_cam as OC
    program, recipe, out = _W["program"], _W["recipe"], _W["out"]
    policy, pspec = _W["policy"], _W["pspec"]
    d, c = recipe["data"], recipe["corrections"]
    t0 = time.time()
    tw = interpreter.build_twin(program["scene"], seed, record=False, vary=d.get("vary"))

    def finish(meta):
        meta.update(seed=seed, kind="correction", wall_s=round(time.time() - t0, 2))
        with open(os.path.join(out, f"meta_{os.getpid()}.jsonl"), "a") as fh:
            fh.write(json.dumps(meta) + "\n")
        return meta
    if tw.scene is None:
        return finish({"passed": False, "keep": False, "n": 0, "reason": "corrections run in described scenes only"})
    program = interpreter.order_for_layout(program, tw)          # an "anywhere" layout: its own order of the parts
    segs = OC.program_segments(program)
    psegs = pspec.get("segments") or [dict(sg, seconds=float(pspec.get("call_seconds") or 9.0), grip="pinch")
                                      for sg in segs]
    by_obj = {ps.get("object"): ps for ps in psegs}
    if len(by_obj) == len(psegs) == len(segs) and all(sg["object"] in by_obj for sg in segs):
        psegs = [by_obj[sg["object"]] for sg in segs]           # the network's segments in that order too
    crng = np.random.default_rng([int(seed), 2611])
    k_take = int(crng.integers(len(segs)))
    lo, hi = c.get("takeover", [0.1, 0.7])
    close_s = (_W.get("close_s") or [None] * len(segs))
    base = close_s[k_take] if k_take < len(close_s) and close_s[k_take] else 0.4 * float(psegs[k_take].get("seconds") or 9.0)
    t_take = float(crng.uniform(lo, hi)) * float(base)
    ek = float(pspec.get("ensemble_k", 0.05))
    tw.ctx["camera_centre"] = getattr(policy, "camera_centre", BG.CAMERA_CENTRE)
    sc = catalogue.scene(program["scene"])
    handled = interpreter.handled_objects(program)
    others = [o for o, sp in (sc.get("objects") or {}).items() if o not in handled and not sp.get("fixed")]
    start = {o: tw.object_pos(o).copy() for o in others}
    rec = {"on": False, "teach": False, "obs": [], "act": [], "seg": [], "tch": [], "k": 0,
           "oid": segs[0]["object"], "place_xy": None, "grips": {}}
    inner = tw.sim._tick

    def tick(q_arm, hand):
        if rec["on"]:
            rec["obs"].append(OC.observe(tw, rec["oid"], rec["place_xy"]))
            rec["act"].append(np.concatenate([q_arm, [hand]]).astype(np.float32))
            rec["seg"].append(rec["k"])
            rec["tch"].append(rec["teach"])
        inner(q_arm, hand)
    tw.sim._tick = tick
    took, stopped = None, False
    for k in range(k_take + 1):                      # the network, as in its tests, up to the takeover
        sg, ps = segs[k], psegs[min(k, len(psegs) - 1)]
        if k == 0 or sg.get("look_before"):
            rec["on"] = False
            BG.look(tw, {"frames": 5})
        grip = OC.grip_for(tw, sg["object"], ps.get("grip"))
        if tw.sim.hand_state < 0.05 and grip:
            tw.sim.grip = grip
        if rec["on"]:
            rec["grips"][rec["k"]] = tw.sim.grip
        rec.update(k=k, oid=sg["object"], place_xy=OC.segment_place_xy(tw, sg), on=True)
        tw.cam.watch = sg["object"]
        secs = float(ps.get("seconds") or 9.0)
        if k < k_take:
            OC.run_policy(tw, policy, sg["object"], rec["place_xy"], secs, ek, label=f"learned policy: {sg['object']}")
            continue
        n_max = int(round(min(secs, t_take) / tw.sim.dt_ctrl))
        took = OC.run_policy(tw, policy, sg["object"], rec["place_xy"], n_max * tw.sim.dt_ctrl, ek,
                             label=f"learned policy: {sg['object']}", stop=lambda t, a: a[6] > 0.05)
        stopped = took < n_max                       # the network was about to close the hand
    held = tw.sim.hand_state > 0.05
    if held:                                         # the network had started to close the hand: open it again
        rec["teach"] = True
        tw.sim.hand_to(0.0, 0.4, label="teacher: open")
    rec["teach"] = True
    tw.sim.events.append((tw.sim.t, "teacher takes over"))
    starts = {sg["start_step"]: k for k, sg in enumerate(segs)}

    first = segs[k_take]["start_step"]
    tw.ctx["resume"] = True                          # its reach goes on from the network's final approach, if it is on one

    def before_step(i, step, twin):
        if i > first:
            twin.ctx.pop("resume", None)
        k = starts.get(i)
        if k is not None and k != rec["k"]:
            rec["grips"][rec["k"]] = twin.sim.grip
            sg = segs[k]
            rec.update(k=k, oid=sg["object"], place_xy=OC.segment_place_xy(twin, sg))
            twin.cam.watch = sg["object"]

    res = interpreter.run_program(program, seed, record=False, tw=tw, before_step=before_step, start_step=first)
    resumed = next((st["info"].get("resumed") for st in res.get("steps", []) if st["info"].get("resumed")), None)
    res.pop("_twin", None)
    rec["grips"][rec["k"]] = tw.sim.grip
    moved = {o: float(np.linalg.norm(tw.object_pos(o)[:2] - p[:2])) * 100 for o, p in start.items()}
    others_ok = all(v < float(sc.get("others_must_stay_cm") or 1e9) for v in moved.values())
    n, n_teach = len(rec["obs"]), int(sum(rec["tch"]))
    keep = bool(res["passed"] and others_ok and n_teach >= int(d.get("min_ticks", 20)))
    if n:
        tmp = os.path.join(out, f"tmp_{seed}.npz")
        np.savez_compressed(tmp, obs=np.array(rec["obs"], np.float32), act=np.array(rec["act"], np.float32),
                            seg=np.array(rec["seg"], np.int16), teach=np.array(rec["tch"], bool))
        os.replace(tmp, os.path.join(out, f"ep_{seed}.npz"))
    seg_ticks = np.bincount(np.array(rec["seg"], int)).tolist() if n else []
    return finish({"passed": bool(res["passed"] and others_ok), "keep": keep, "n": n, "n_teach": n_teach,
                   "segment": k_take, "takeover_s": round((took or 0) * tw.sim.dt_ctrl, 2),
                   "at_grasp": bool(stopped), "hand_was_closing": bool(held), "resumed": resumed,
                   "reason": (res["reason"] or ("" if others_ok else
                                                f"another object moved {max(moved.values()):.1f} cm"))[:200],
                   "seg_ticks": seg_ticks, "grips": [rec["grips"].get(k) for k in range(len(seg_ticks))],
                   **({"size_scale": tw.info["size_scale"]} if tw.info.get("size_scale") else {})})


def close_seconds(data_dirs) -> list:
    """Per segment: the teacher's median time from the segment's start to closing the hand (kept demonstrations)."""
    got: dict[int, list] = {}
    for dd in data_dirs:
        for fn in glob.glob(str(Path(dd) / "meta_*.jsonl")):
            for line in open(fn):
                try:
                    m = json.loads(line)
                except Exception:
                    continue
                if not m.get("keep") or m.get("kind") == "correction":
                    continue
                for k, t in enumerate(m.get("close_ticks") or []):
                    if t:
                        got.setdefault(k, []).append(int(t))
    return [round(float(np.median(got[k])) / 50.0, 2) if got.get(k) else None for k in range(max(got) + 1)] if got else []


def record_corrections(prog: common.Progress, stage: str, program: dict, recipe: dict, data_dirs: list, out_dir: Path,
                       servo_mode: str, workers: int, policy_json: Path, round_no: int) -> dict:
    """One correction round: recipe corrections.layouts new layouts, the network of `policy_json` first."""
    out_dir.mkdir(parents=True, exist_ok=True)
    c = recipe["corrections"]
    n = int(c.get("layouts", 250))
    seed0 = int(c.get("seed0", 3000000)) + 100000 * (round_no - 1)
    seeds = list(range(seed0, seed0 + n))
    close_s = close_seconds(data_dirs)
    metas, t0 = [], time.time()
    common.log(f"correction round {round_no}: {n} layouts, takeover window {close_s} s, {workers} workers")
    with common.pool(workers, _corr_init, (servo_mode, program, recipe, str(out_dir), str(policy_json), close_s),
                     method="spawn", guard=_GUARD, prog=prog, stage=stage) as p:
        for k, meta in enumerate(p.imap_unordered(_correction, seeds, chunksize=1)):
            metas.append(meta)
            if k % 5 == 0 or k == n - 1:
                good = sum(m["keep"] for m in metas)
                prog.update(stage, (k + 1) / n, f"{k + 1} of {n} layouts, the teacher took over: {good} usable")
    walls = sorted(float(m.get("wall_s") or 0.0) for m in metas)
    return {"round": round_no, "layouts": n, "usable": sum(m["keep"] for m in metas),
            "at_grasp": sum(1 for m in metas if m.get("at_grasp")),
            "resumed_on_the_way": sum(1 for m in metas if m.get("resumed")),
            "s_per_layout": round(walls[len(walls) // 2], 2) if walls else None,
            "wall_min": round((time.time() - t0) / 60, 1), "close_s": close_s}


def _demo_legacy(seed, tw, legacy, program, d, dart, rec, t0) -> dict:
    from .. import interpreter
    rec["k"] = -1 if program["scene"] == "jenga_tower" else 0         # Jenga: one segment per push
    tw.ctx["rec"] = rec
    legacy.record(tw, rec)

    def before_step(i, step, twin):
        if not rec["on"] and step["block"] != "look":
            rec["on"] = True

    res = interpreter.run_program(program, seed, record=False, tw=tw, before_step=before_step)
    res.pop("_twin", None)
    out = _W["out"]
    n = len(rec["obs"])
    keep = n >= int(d.get("min_ticks", 20)) and (res["passed"] or not d.get("keep_only_successes", True))
    if n:
        tmp = os.path.join(out, f"tmp_{seed}.npz")
        np.savez_compressed(tmp, obs=np.array(rec["obs"], np.float32), act=np.array(rec["act"], np.float32),
                            seg=np.array(rec["seg"], np.int16))
        os.replace(tmp, os.path.join(out, f"ep_{seed}.npz"))
    seg_ticks = np.bincount(np.array(rec["seg"], int)).tolist() if n else []
    meta = {"seed": seed, "passed": bool(res["passed"]), "keep": bool(keep), "n": n, "dart": dart,
            "reason": res["reason"][:200], "wall_s": round(time.time() - t0, 2), "seg_ticks": seg_ticks, "grips": []}
    with open(os.path.join(out, f"meta_{os.getpid()}.jsonl"), "a") as fh:
        fh.write(json.dumps(meta) + "\n")
    return meta


def record_demos(job_dir: Path, prog: common.Progress, program: dict, recipe: dict, data_dir: Path,
                 servo_mode: str, workers: int) -> dict:
    data_dir.mkdir(parents=True, exist_ok=True)
    done = set()
    for fn in glob.glob(str(data_dir / "meta_*.jsonl")):
        for line in open(fn):
            try:
                done.add(json.loads(line)["seed"])
            except Exception:
                pass
    d = recipe["data"]
    seeds = [s for s in range(d["seed0"], d["seed0"] + d["layouts"]) if s not in done]
    total = d["layouts"]
    metas = []
    t0 = time.time()
    common.log(f"demonstrations: {len(done)} already there, {len(seeds)} to go, {workers} workers")
    with common.pool(workers, _worker_init, (servo_mode, program, recipe, str(data_dir)), guard=_GUARD, prog=prog,
                     stage="data") as p:
        for k, meta in enumerate(p.imap_unordered(_demo, seeds, chunksize=1)):
            metas.append(meta)
            if k % 5 == 0 or k == len(seeds) - 1:
                good = sum(m["keep"] for m in metas)
                rate = (k + 1) / max(1e-6, time.time() - t0)
                prog.update("data", (len(done) + k + 1) / total,
                            f"{len(done) + k + 1} of {total} layouts, {good} usable demonstrations",
                            demos_per_min=round(rate * 60, 1))
    walls = sorted(float(m.get("wall_s") or 0.0) for m in metas)
    return {"layouts": total, "new": len(seeds), "usable_new": sum(m["keep"] for m in metas),
            # what one demonstration took with `workers` of them running at once (for the next estimates)
            "s_per_demo": round(walls[len(walls) // 2], 2) if walls else None,
            "wall_min": round((time.time() - t0) / 60, 1), "workers": workers}


def _dirs(data_dir) -> list[Path]:
    return [Path(x) for x in (data_dir if isinstance(data_dir, (list, tuple)) else [data_dir])]


def _metas(data_dir):
    return [fn for dd in _dirs(data_dir) for fn in glob.glob(str(dd / "meta_*.jsonl"))]


def segment_stats(data_dir) -> dict:
    """Per segment of a described-scene program: the longest kept demonstration part (ticks) and the grip
    (data_dir: one folder or a list, e.g. the demonstrations and this training's correction rounds)."""
    longest: dict[int, int] = {}
    grips: dict[int, dict] = {}
    for fn in _metas(data_dir):
        for line in open(fn):
            try:
                m = json.loads(line)
            except Exception:
                continue
            if not m.get("keep"):
                continue
            for k, n in enumerate(m.get("seg_ticks") or []):
                longest[k] = max(longest.get(k, 0), int(n))
                g = (m.get("grips") or [None] * (k + 1))[k] if k < len(m.get("grips") or []) else None
                if g:
                    grips.setdefault(k, {}).setdefault(g, 0)
                    grips[k][g] += 1
    return {"ticks": [longest[k] for k in sorted(longest)],
            "grips": [max(grips[k], key=grips[k].get) if grips.get(k) else None for k in sorted(longest)]}


# ---- training -----------------------------------------------------------------------------------------
def _episode_xy(fn: Path, H: int, S: int, K: int, rel) -> tuple[np.ndarray, np.ndarray] | None:
    """One demonstration's samples: inputs (H frames, S ticks apart, newest first) and targets (the next K commands,
    arm parts relative to the joints as read); None when a correction demonstration has no teacher ticks."""
    z = np.load(fn)
    obs, act = z["obs"].astype(np.float32), z["act"].astype(np.float32)
    T = len(obs)
    t = np.arange(T)
    seg = z["seg"].astype(int) if "seg" in z.files and len(z["seg"]) == T else np.zeros(T, int)
    change = np.r_[True, seg[1:] != seg[:-1]]
    start = np.maximum.accumulate(np.where(change, t, 0))                   # first tick of each tick's segment
    end = (np.r_[np.flatnonzero(change)[1:], T] - 1)[np.cumsum(change) - 1]   # last tick of it
    hidx = np.maximum(t[:, None] - S * np.arange(H)[None, :], start[:, None])
    X = obs[hidx].reshape(T, H * obs.shape[1])
    cidx = np.minimum(t[:, None] + np.arange(K)[None, :], end[:, None])
    Y = act[cidx].copy()
    for a0, a1, o0 in rel:
        Y[:, :, a0:a1] -= obs[:, None, o0:o0 + (a1 - a0)]
    Y = Y.reshape(T, K * act.shape[1])
    if "teach" in z.files and len(z["teach"]) == T:
        use = z["teach"].astype(bool)
        if not use.any():
            return None
        X, Y = X[use], Y[use]
    return X, Y


def _episode_len(fn: Path) -> int:
    """How many samples _episode_xy gives for this demonstration, without building them."""
    z = np.load(fn)
    T = len(z["obs"])
    if "teach" in z.files and len(z["teach"]) == T:
        return int(z["teach"].astype(bool).sum())
    return T


def _episodes(data_dir, recipe: dict):
    """The usable demonstrations in the order their samples are stacked (seed, then folder), each with its sample
    count and whether it is in the validation split (by seed); `both`: validation is the training data (tiny sets)."""
    tr = recipe["training"]
    keep = {}
    for dd in _dirs(data_dir):
        for fn in glob.glob(str(dd / "meta_*.jsonl")):
            for line in open(fn):
                try:
                    m = json.loads(line)
                except Exception:
                    continue
                keep[(str(dd), m["seed"])] = m["keep"]
    eps = []                                       # (file, samples, validation?) in the order samples are stacked
    for (dd, seed), ok in sorted(keep.items(), key=lambda kv: (kv[0][1], kv[0][0])):
        fn = Path(dd) / f"ep_{seed}.npz"
        if not ok or not fn.exists():
            continue
        n = _episode_len(fn)
        if n:
            eps.append([fn, n, seed % int(tr.get("val_every_seed_mod", 20)) == int(tr.get("val_seed_rest", 7))])
    if not eps:
        raise RuntimeError("no usable demonstrations: the teacher passed none of the layouts")
    both = False
    if all(v for _, _, v in eps):                  # every usable demonstration fell in the validation split
        both = True
    elif not any(v for _, _, v in eps):            # tiny data sets: hold out the last demonstration
        if len(eps) > 1:
            eps[-1][2] = True
        else:
            both = True
    return eps, keep, both


def _dinfo(eps, keep) -> dict:
    return {"episodes": sum(keep.values()), "max_ticks": int(max(n for _, n, _ in eps)),
            "corrections": sum(1 for (dd, _), ok in keep.items() if ok and "corrections_" in dd)}


def _room_error(n_samples: int, need: int, room: int) -> RuntimeError:
    return RuntimeError(
        f"not enough memory for this training: its {n_samples} samples need about "
        f"{need / 2**30:.1f} GB and the Skill Lab has {room / 2**30:.1f} GB free. Use a recipe with fewer layouts "
        f"or give the machine more memory (SKILL_LAB_MEM_LIMIT).")


def load_dataset(data_dir, recipe: dict):
    """Inputs (H frames, S ticks apart, newest first) and targets (the next K commands, arm parts relative to the
    joints as read) per tick. A program's segments (one object each, or one Jenga push) are separate network
    calls: the history does not reach back before a segment's start and the targets stop at its end. A
    correction demonstration's network part (teach 0) is history only: samples are the teacher's ticks.
    The arrays are sized first and filled one demonstration at a time: stacking per-demonstration copies needed
    twice the data at once (21 Nov: 6000 layouts across six objects, about 2 GB of samples on a 7.4 GB VM).
    The "stored" loader (training.loader): every sample is kept whole, so each frame is stored H times and each
    command K times; load_windowed keeps each tick once."""
    net = recipe["network"]
    H, S, K = int(net["history_frames"]), int(net["history_stride_ticks"]), int(net["chunk"])
    rel = recipe.get("relative") or [[0, 6, 0]]
    eps, keep, both = _episodes(data_dir, recipe)
    first = _episode_xy(eps[0][0], H, S, K, rel)
    dx, dy = first[0].shape[1], first[1].shape[1]
    n_va = sum(n for _, n, v in eps if v)
    n_tr = n_va if both else sum(n for _, n, v in eps if not v)
    need = (n_tr + (0 if both else n_va)) * (dx + dy) * 4
    room = common.memory_room()
    if need * 1.15 + (300 << 20) > room:          # samples, normalising in blocks, the network and its batches
        raise _room_error(n_tr + (0 if both else n_va), need, room)
    Xtr, Ytr = np.empty((n_tr, dx), np.float32), np.empty((n_tr, dy), np.float32)
    Xva, Yva = (Xtr, Ytr) if both else (np.empty((n_va, dx), np.float32), np.empty((n_va, dy), np.float32))
    i_tr = i_va = 0
    for k, (fn, n, v) in enumerate(eps):
        X, Y = first if k == 0 else _episode_xy(fn, H, S, K, rel)
        if v or both:
            Xva[i_va:i_va + n], Yva[i_va:i_va + n] = X, Y
            i_va += n
        else:
            Xtr[i_tr:i_tr + n], Ytr[i_tr:i_tr + n] = X, Y
            i_tr += n
    return Xtr, Ytr, Xva, Yva, _dinfo(eps, keep)


class Windowed:
    """The "windowed" loader's data (8 Dec 2026, for pib's Raspberry Pi): each demonstration is stored once, its
    frames (ticks x frame size) and its commands (ticks x command size), with every tick's segment start and end,
    and a flat index of the samples (the ticks that are samples: all, or a correction's teacher ticks). A batch's
    inputs and targets are built when the batch is drawn, by _episode_xy's rules: the same history (H frames, S
    ticks apart, newest first, the segment's first frame repeated before its start), the same targets (the next K
    commands, cut at the segment's end, arm parts relative to the joints as read). The stored loader kept each
    frame about H times and each command about K times (dice recipe: ~2.1 M samples x 182 floats, 1.5-2 GB)."""

    def __init__(self, F, A, start, end, idx_tr, idx_va, H: int, S: int, K: int, rel, same: bool):
        self.F, self.A, self.start, self.end = F, A, start, end
        self.idx_tr, self.idx_va = idx_tr, (idx_tr if same else idx_va)
        self.H, self.S, self.K, self.rel, self.same = H, S, K, rel, same
        self._h = S * np.arange(H, dtype=np.int64)
        self._k = np.arange(K, dtype=np.int64)
        self.dx, self.dy = H * F.shape[1], K * A.shape[1]

    def gather(self, idx, split: str = "train") -> tuple[np.ndarray, np.ndarray]:
        """Inputs and targets (float32, not normalised) of the samples at positions `idx` of a split's index."""
        t = np.asarray((self.idx_tr if split == "train" else self.idx_va)[np.asarray(idx)], dtype=np.int64)
        hidx = np.maximum(t[:, None] - self._h[None, :], np.asarray(self.start[t], np.int64)[:, None])
        X = np.asarray(self.F[hidx.ravel()]).reshape(len(t), self.dx)
        cidx = np.minimum(t[:, None] + self._k[None, :], np.asarray(self.end[t], np.int64)[:, None])
        Y = np.asarray(self.A[cidx.ravel()]).reshape(len(t), self.K, self.A.shape[1])
        if self.rel:
            now = np.asarray(self.F[t])
            for a0, a1, o0 in self.rel:
                Y[:, :, a0:a1] -= now[:, None, o0:o0 + (a1 - a0)]
        return X, Y.reshape(len(t), self.dy)

    def n(self, split: str = "train") -> int:
        return len(self.idx_tr if split == "train" else self.idx_va)

    def mean_std(self, rows: int = 65536):
        """Column means and standard deviations of the training inputs and targets in one streaming pass, in the
        same blocks and the same float64 arithmetic as _mean_std over the stored arrays (so the same numbers)."""
        acc = []
        for d in (self.dx, self.dy):
            acc.append([0, np.zeros(d), np.zeros(d)])
        for i in range(0, self.n("train"), rows):
            blocks = list(self.gather(np.arange(i, min(i + rows, self.n("train")))))
            for a in acc:
                c = blocks.pop(0).astype(np.float64)   # one float64 block at a time
                nb, mb = len(c), c.mean(0)
                c -= mb                                # (c - mb) ** 2, in place
                np.square(c, out=c)
                m2b = c.sum(0)
                del c
                d = mb - a[1]
                tot = a[0] + nb
                a[1] = a[1] + d * nb / tot
                a[2] = a[2] + m2b + d * d * a[0] * nb / tot
                a[0] = tot
        return [(m.astype(np.float32), np.sqrt(m2 / max(n, 1)).astype(np.float32)) for n, m, m2 in acc]

    def nbytes(self) -> int:
        return int(sum(np.asarray(a).nbytes for a in (self.F, self.A, self.start, self.end, self.idx_tr))
                   + (0 if self.same else np.asarray(self.idx_va).nbytes))


def windowed_bytes(ticks: int, samples: int, frame: int, command: int, val_rows: int, dx: int, dy: int) -> int:
    """What the windowed loader holds: frames and commands per tick (float32), segment start and end per tick and
    the sample index (int32), and the fixed validation batch (up to 60000 samples, built once)."""
    return ticks * (frame + command) * 4 + ticks * 8 + samples * 4 + val_rows * (dx + dy) * 4


def load_windowed(data_dir, recipe: dict, mmap_dir: Path | None = None) -> tuple[Windowed, dict]:
    """The windowed loader: the same demonstrations, the same order and the same validation split as
    load_dataset, each tick stored once (see Windowed). With `mmap_dir` the per-tick arrays are written there and
    read back memory-mapped, so that they sit on disk (an SSD on pib) rather than in RAM."""
    net = recipe["network"]
    H, S, K = int(net["history_frames"]), int(net["history_stride_ticks"]), int(net["chunk"])
    rel = recipe.get("relative") or [[0, 6, 0]]
    eps, keep, both = _episodes(data_dir, recipe)
    lens, fo, fa = [], None, None
    for fn, n, v in eps:
        z = np.load(fn)
        lens.append(len(z["obs"]))
        if fo is None:
            fo, fa = z["obs"].shape[1], z["act"].shape[1]
    ticks = int(sum(lens))
    n_va = sum(n for _, n, v in eps if v)
    n_tr = n_va if both else sum(n for _, n, v in eps if not v)
    need = windowed_bytes(ticks, n_tr + (0 if both else n_va), fo, fa, min(60000, n_va), H * fo, K * fa)
    room = common.memory_room()
    if mmap_dir is None and need * 1.15 + (300 << 20) > room:
        raise _room_error(n_tr + (0 if both else n_va), need, room)
    if ticks >= 2 ** 31:
        raise RuntimeError(f"{ticks} ticks: more than the windowed loader's 32-bit index holds")
    F, A = np.empty((ticks, fo), np.float32), np.empty((ticks, fa), np.float32)
    start, end = np.empty(ticks, np.int32), np.empty(ticks, np.int32)
    idx_tr = np.empty(n_tr if not both else n_va, np.int32)
    idx_va = idx_tr if both else np.empty(n_va, np.int32)
    base = i_tr = i_va = 0
    for (fn, n, v), T in zip(eps, lens):
        z = np.load(fn)
        F[base:base + T] = z["obs"].astype(np.float32)
        A[base:base + T] = z["act"].astype(np.float32)
        t = np.arange(T)
        seg = z["seg"].astype(int) if "seg" in z.files and len(z["seg"]) == T else np.zeros(T, int)
        change = np.r_[True, seg[1:] != seg[:-1]]
        start[base:base + T] = base + np.maximum.accumulate(np.where(change, t, 0))
        end[base:base + T] = base + (np.r_[np.flatnonzero(change)[1:], T] - 1)[np.cumsum(change) - 1]
        use = (z["teach"].astype(bool) if "teach" in z.files and len(z["teach"]) == T else np.ones(T, bool))
        samples = base + np.flatnonzero(use)
        if v or both:
            idx_va[i_va:i_va + len(samples)] = samples
            i_va += len(samples)
        else:
            idx_tr[i_tr:i_tr + len(samples)] = samples
            i_tr += len(samples)
        base += T
    if mmap_dir is not None:
        mmap_dir = Path(mmap_dir)
        mmap_dir.mkdir(parents=True, exist_ok=True)
        arrays = {"frames": F, "commands": A, "start": start, "end": end}
        for name, a in arrays.items():
            np.save(mmap_dir / f"{name}.npy", a)
        del arrays, F, A, start, end
        F, A, start, end = (np.load(mmap_dir / f"{name}.npy", mmap_mode="r")
                            for name in ("frames", "commands", "start", "end"))
    w = Windowed(F, A, start, end, idx_tr, idx_va, H, S, K, rel, both)
    return w, {**_dinfo(eps, keep), "ticks": ticks, "loader": "windowed", "data_bytes": w.nbytes(),
               "mmap": mmap_dir is not None}


def _job_dir(prog) -> Path | None:
    """The job folder behind a Progress, or behind a _Rename of one."""
    while prog is not None and not hasattr(prog, "job_dir"):
        prog = getattr(prog, "prog", None)
    return Path(prog.job_dir) if prog is not None else None


def _mean_std(a: np.ndarray, rows: int = 65536) -> tuple[np.ndarray, np.ndarray]:
    """Column means and standard deviations (as numpy's mean(0) and std(0)) in blocks of rows, in float64:
    numpy's std(0) made a temporary copy of the whole array."""
    n, mean, m2 = 0, np.zeros(a.shape[1]), np.zeros(a.shape[1])
    for i in range(0, len(a), rows):
        c = a[i:i + rows].astype(np.float64)
        nb, mb = len(c), c.mean(0)
        m2b = ((c - mb) ** 2).sum(0)
        d = mb - mean
        tot = n + nb
        mean = mean + d * nb / tot
        m2 = m2 + m2b + d * d * n * nb / tot
        n = tot
    return mean.astype(np.float32), np.sqrt(m2 / max(n, 1)).astype(np.float32)


def train(prog: common.Progress, data_dir: Path, recipe: dict, out_npz: Path, threads: int, guard=None,
          _stop_after: int | None = None) -> dict:
    import torch
    import torch.nn as nn

    import sys
    from ..config import SERVICE_DIR
    sys.path.insert(0, str(SERVICE_DIR))
    from pibsim.policy_big import BigPolicy

    torch.set_num_threads(threads)
    torch.manual_seed(0)
    net_cfg, tr = recipe["network"], recipe["training"]
    loader = str(tr.get("loader") or "stored")
    if loader == "windowed":                       # each tick once; a batch's samples are built when it is drawn
        jd = _job_dir(prog)
        W, dinfo = load_windowed(data_dir, recipe, mmap_dir=(jd / f"windowed_{out_npz.stem}") if tr.get("loader_mmap") and jd else None)
        (x_mu, x_sd), (y_mu, y_sd) = W.mean_std()
        n_tr, n_va, d_x, d_y = W.n("train"), W.n("val"), W.dx, W.dy
    elif loader == "stored":
        Xtr, Ytr, Xva, Yva, dinfo = load_dataset(data_dir, recipe)
        x_mu, x_sd = _mean_std(Xtr)
        y_mu, y_sd = _mean_std(Ytr)
        n_tr, n_va, d_x, d_y = len(Xtr), len(Xva), Xtr.shape[1], Ytr.shape[1]
        dinfo = {**dinfo, "loader": "stored", "data_bytes": int(Xtr.nbytes + Ytr.nbytes + (0 if Xva is Xtr else Xva.nbytes + Yva.nbytes))}
    else:
        raise ValueError(f"training.loader {loader!r}: \"stored\" or \"windowed\"")
    x_sd, y_sd = x_sd + np.float32(1e-4), y_sd + np.float32(1e-4)
    x_sd[x_sd < 1e-3] = 1.0
    if loader == "stored":
        same = Xva is Xtr                          # tiny data sets: validation is the training data
        for A, mu, sd in ((Xtr, x_mu, x_sd), (Ytr, y_mu, y_sd)) + (() if same else ((Xva, x_mu, x_sd), (Yva, y_mu, y_sd))):
            for i in range(0, len(A), 65536):      # normalised in place: no second copy of the data
                A[i:i + 65536] -= mu
                A[i:i + 65536] /= sd
        Xt, Yt = torch.from_numpy(Xtr), torch.from_numpy(Ytr)
        Xv, Yv = torch.from_numpy(Xva), torch.from_numpy(Yva)

        def batch(idx):
            return Xt[idx], Yt[idx]
    else:
        def batch(idx, split="train"):
            X, Y = W.gather(np.asarray(idx), split)
            X -= x_mu                              # the stored loader's arithmetic, per batch: the same numbers
            X /= x_sd
            Y -= y_mu
            Y /= y_sd
            return torch.from_numpy(X), torch.from_numpy(Y)
    width, depth = int(net_cfg["width"]), int(net_cfg["depth"])
    layers, d_in = [], d_x
    for _ in range(depth):
        layers += [nn.Linear(d_in, width), nn.LayerNorm(width), nn.GELU(approximate="tanh")]
        d_in = width
    layers.append(nn.Linear(d_in, d_y))
    net = nn.Sequential(*layers)
    n_params = sum(p.numel() for p in net.parameters())
    base_lr, B, warm = float(tr["lr"]), int(tr["batch"]), 300
    opt = torch.optim.AdamW(net.parameters(), lr=base_lr, weight_decay=float(tr.get("weight_decay", 1e-4)))
    lossf = nn.SmoothL1Loss(beta=0.2)
    # The budget: training.epochs (8 Dec 2026: the same network on any machine; training.minutes, if set, is only an
    # upper cap) or, in the templates written before, training.minutes of wall-clock time.
    epochs = float(tr["epochs"]) if tr.get("epochs") else None
    per_epoch = max(1, math.ceil(n_tr / B))
    total = max(1, math.ceil(epochs * n_tr / B)) if epochs else None
    budget = 60 * float(tr["minutes"]) if tr.get("minutes") else None
    if not epochs and not budget:
        raise ValueError("training needs training.epochs or training.minutes")
    vsel = torch.randperm(n_va)[:60000]
    act_dim = d_y // int(net_cfg["chunk"])
    if loader == "stored":
        Xvs, Yvs = Xv[vsel], Yv[vsel]
    else:                                          # the validation batch, built once
        Xvs, Yvs = batch(vsel.numpy(), "val")

    def val():
        net.eval()
        with torch.no_grad():
            pv = net(Xvs)
            vl = float(lossf(pv, Yvs))
            first = (pv[:, :6] - Yvs[:, :6]) * torch.from_numpy(y_sd[:6])
            deg = float(first.abs().mean()) * 180 / math.pi
        net.train()
        return vl, deg

    what = (f"{epochs:g} epochs ({total} steps)" + (f", at most {tr['minutes']} min" if budget else "")) if epochs \
        else f"budget {tr['minutes']} min"
    common.log(f"training {depth} x {width} ({n_params / 1e6:.2f} M parameters) on {n_tr} samples "
               f"({dinfo['episodes']} demonstrations, {loader} loader, {dinfo['data_bytes'] / 2**20:.0f} MB), "
               f"{what}, {threads} threads")
    # Checkpoints (epoch budgets): after every epoch and before a pause, so that a training stopped by a pause,
    # a crash or a reboot goes on from there when it is started again, to the same network.
    ckpt = _checkpoint_path(out_npz, recipe, dinfo, (x_mu, x_sd, y_mu, y_sd), n_tr, n_va) if epochs else None
    step, curve, last, active, resumed = 0, [], -1e9, 0.0, None
    if ckpt is not None and ckpt.exists():
        try:
            st = torch.load(ckpt, weights_only=False)
            net.load_state_dict(st["net"])
            opt.load_state_dict(st["opt"])
            torch.set_rng_state(st["rng"])
            step, curve, active, last = int(st["step"]), list(st["curve"]), float(st["active_s"]), float(st["last"])
            resumed = step
            common.log(f"training goes on from its checkpoint: step {step} of {total} ({step / per_epoch:.1f} epochs)")
        except Exception as exc:                   # a broken checkpoint: start again
            common.log(f"checkpoint not usable ({exc}): training from the start")
            step, curve, last, active, resumed = 0, [], -1e9, 0.0, None

    def save_checkpoint(active_s: float):
        tmp = ckpt.with_suffix(".tmp")
        torch.save({"step": step, "net": net.state_dict(), "opt": opt.state_dict(), "rng": torch.get_rng_state(),
                    "curve": curve, "active_s": active_s, "last": last}, tmp)
        os.replace(tmp, ckpt)

    run_t0 = time.time()
    step0, el0 = step, active                      # where this run started (after a resume: the checkpoint)
    loss = torch.tensor(0.0)
    paused_s = 0.0
    while True:
        el = active + (time.time() - run_t0)       # seconds of training, pauses left out
        if guard is not None:                      # pib first: wait here (a batch boundary) while pib is busy
            el_now = el
            waited = guard.wait(prog, "train", before=(lambda: save_checkpoint(el_now)) if ckpt is not None else None)
            if waited:
                run_t0 += waited
                paused_s += waited
        if epochs:
            if step >= total or (budget and el > budget):
                break
            frac = step / total
        else:
            if el > budget:
                break
            frac = el / budget
        lr = base_lr * min(1.0, (step + 1) / warm) * 0.5 * (1 + math.cos(math.pi * min(1.0, frac)))
        for gq in opt.param_groups:
            gq["lr"] = lr
        idx = torch.randint(0, n_tr, (B,))
        xb, yb = batch(idx)
        loss = lossf(net(xb), yb)
        opt.zero_grad(set_to_none=True)
        loss.backward()
        opt.step()
        step += 1
        if epochs:
            due = step % max(1, total // 60) == 0 or step == 50
            mark = step
        else:
            due = el - last > max(10.0, budget / 60) or step == 50
            mark = el
        if due:
            vl, vdeg = val()
            curve.append({"t": round(el), "step": step, "train": round(float(loss), 5), "val": round(vl, 5),
                          "val_first_mae_deg": round(vdeg, 3)})
            msg = f"val loss {vl:.4f}, first-command error {vdeg:.2f} deg"
            if epochs:
                msg = f"epoch {step / per_epoch:.1f} of {epochs:g}: " + msg
            # Time left from training time only (pauses left out): the steps still to go at this run's own speed,
            # so a pause or a resume from a checkpoint does not throw it off; a minutes cap can only shorten it.
            el_now = active + (time.time() - run_t0)
            if epochs:
                left = (total - step) * (el_now - el0) / max(1, step - step0)
                if budget:
                    left = min(left, max(0.0, budget - el_now))
            else:
                left = max(0.0, budget - el_now)
            prog.update("train", step / total if epochs else el / budget, msg, eta_s=left, curve=curve[-40:])
            last = mark
        if ckpt is not None and step % per_epoch == 0 and step < total:
            save_checkpoint(el)
        if _stop_after is not None and step >= _stop_after:
            raise RuntimeError(f"stopped after {step} steps (test)")
    active = el
    vl, vdeg = val()
    curve.append({"t": round(active), "step": step, "val": round(vl, 5), "val_first_mae_deg": round(vdeg, 3)})
    lin = [m for m in net if isinstance(m, nn.Linear)]
    lns = [m for m in net if isinstance(m, nn.LayerNorm)]
    info = {"data": dinfo, "train_samples": int(n_tr), "val_samples": int(n_va), "params": int(n_params),
            "width": width, "depth": depth, "steps": step, "batch": B, "epochs": round(step * B / n_tr, 2),
            "loader": loader, "minutes": tr.get("minutes"), "epochs_target": epochs, "steps_target": total,
            "train_s": round(active, 1), "paused_s": round(paused_s, 1), "resumed_from_step": resumed,
            "s_per_step": round(active / max(1, step - (resumed or 0)), 5) if resumed is None else None,
            "curve": curve, "val_loss": round(vl, 5), "val_first_mae_deg": round(vdeg, 3)}
    BigPolicy.save(str(out_npz), [m.weight.detach().numpy().T.copy() for m in lin], [m.bias.detach().numpy().copy() for m in lin],
                   [m.weight.detach().numpy().copy() for m in lns], [m.bias.detach().numpy().copy() for m in lns],
                   x_mu, x_sd, y_mu, y_sd, int(net_cfg["chunk"]), act_dim, int(net_cfg["history_frames"]),
                   int(net_cfg["history_stride_ticks"]), info)
    prog.update("train", 1.0, f"val loss {vl:.4f} after {step} steps", eta_s=0.0, curve=curve[-40:])
    if ckpt is not None:
        ckpt.unlink(missing_ok=True)
    return info


def _checkpoint_path(out_npz: Path, recipe: dict, dinfo: dict, stats, n_tr: int, n_va: int) -> Path:
    """One checkpoint per training: same recipe (but the minutes cap), same data (the samples' statistics, sizes
    and demonstrations), same network; kept beside the skill's networks until that training has finished."""
    import hashlib
    h = hashlib.sha1()
    tr = {k: v for k, v in recipe["training"].items() if k not in ("minutes", "loader_mmap")}
    h.update(json.dumps({"network": recipe["network"], "training": tr, "relative": recipe.get("relative"),
                         "n": [n_tr, n_va], "episodes": dinfo.get("episodes"),
                         "corrections": dinfo.get("corrections")}, sort_keys=True, default=str).encode())
    for a in stats:
        h.update(np.ascontiguousarray(a).tobytes())
    d = Path(out_npz).parent / "checkpoints"
    d.mkdir(parents=True, exist_ok=True)
    return d / f"train_{h.hexdigest()[:16]}.pt"


# ---- tests --------------------------------------------------------------------------------------------
def _test_init(servo_mode: str, program: dict, policy_json: str, call_seconds, ensemble_k: float):
    from .. import twinenv
    twinenv.prepare(servo_mode)
    from ..onnx_policy import OnnxPolicy
    from ..store import read_json as _rj
    _W.update(program=program, policy=OnnxPolicy.from_policy_json(Path(policy_json)), call=call_seconds, ek=ensemble_k,
              pspec=_rj(Path(policy_json)))


def _test(seed: int) -> dict:
    from .. import interpreter, legacy_scenes, twin_adapters
    tw = interpreter.build_twin(_W["program"]["scene"], seed, record=False)
    if legacy_scenes.for_scene(_W["program"]["scene"]) is not None:
        res = twin_adapters.legacy(tw, _W["policy"], _W["program"], call_seconds=_W["call"], ensemble_k=_W["ek"])
    elif tw.scene is not None:
        res = twin_adapters.objects_cam_segments(tw, _W["policy"], _W["program"], segments=_W["pspec"].get("segments"),
                                                 ensemble_k=_W["ek"])
    else:
        res = twin_adapters.cube_cam_single(tw, _W["policy"], _W["program"], call_seconds=_W["call"], ensemble_k=_W["ek"])
    out = {"seed": seed, "passed": bool(res["passed"]), "reason": res.get("reason", "")[:200]}
    if tw.info.get("variant"):                       # a scene across objects: which object this layout had
        out["object"] = "; ".join(tw.info["variant"].values())
    return out


def wilson(k: int, n: int, z: float = 1.96):
    if n == 0:
        return (0.0, 0.0)
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return (max(0.0, c - h), min(1.0, c + h))


def stages_for(recipe: dict) -> dict:
    """Progress stages; training in steps adds a quick test after each step but the last (and the full tests
    after an early stop); a correction round adds its layouts, a second training and the tests again."""
    rounds = int((recipe.get("corrections") or {}).get("rounds") or 0)
    steps = recipe.get("steps") or {}
    sizes = [int(x) for x in steps.get("layouts") or []]
    if not rounds and len(sizes) < 2:
        return dict(STAGES)
    st = dict(STAGES)
    if len(sizes) >= 2:
        mins = list(steps.get("minutes") or steps.get("epochs")
                    or [recipe["training"].get("minutes") or recipe["training"].get("epochs") or 1] * len(sizes))
        total_n, total_m = float(sizes[-1]), float(sum(mins))
        st = {}
        for k, n in enumerate(sizes):
            sfx = "" if k == 0 else f"_s{k}"
            new = n - (sizes[k - 1] if k else 0)
            st["data" + sfx] = (f"Recording demonstrations (step {k + 1} of {len(sizes)}: {n} layouts)", 0.55 * new / total_n)
            st["train" + sfx] = (f"Training the network (step {k + 1} of {len(sizes)})", 0.33 * float(mins[k]) / total_m)
            st["export" + sfx] = ("Exporting to ONNX", 0.01)
            st["test" + sfx] = ("Testing on new layouts" if k == len(sizes) - 1 else
                                f"Quick test after step {k + 1}: stop here if it passes", 0.04)
        st["test_final"] = ("Testing on new layouts", 0.06)
    for r in range(1, rounds + 1):
        st[f"corr{r}"] = (f"Correction round {r}: the teacher takes over from the network", 0.25)
        st[f"train{r}"] = (f"Training again with round {r}'s corrections", 0.33)
        st[f"export{r}"] = ("Exporting to ONNX", 0.02)
        st[f"test{r}"] = ("Testing on the same new layouts", 0.10)
    return st


def _test_policy(prog, stage: str, folder: Path, program: dict, recipe: dict, pj: Path, call_seconds: float,
                 servo_mode: str, workers: int, n_layouts: int, stamp: str) -> dict:
    """The network of `pj` on the first n_layouts test layouts (the same seeds for every network of a training)."""
    tcfg = recipe["tests"]
    seeds = list(range(int(tcfg["seed0"]), int(tcfg["seed0"]) + int(n_layouts)))
    rows = []
    t_tests = time.time()
    with common.pool(workers, _test_init, (servo_mode, program, str(pj), call_seconds, float(tcfg.get("ensemble_k", 0.05))),
                     method="spawn", guard=_GUARD, prog=prog, stage=stage) as p:
        for k, r in enumerate(p.imap_unordered(_test, seeds, chunksize=1)):
            rows.append(r)
            ok = sum(x["passed"] for x in rows)
            prog.update(stage, (k + 1) / len(seeds), f"{ok} of {k + 1} new layouts passed")
    ok = sum(r["passed"] for r in rows)
    lo, hi = wilson(ok, len(rows))
    tests = {"created_at": now_iso(), "policy": pj.name, "servo_mode": servo_mode, "layouts": len(rows), "passed": ok,
             "rate": round(ok / max(1, len(rows)), 3), "ci95": [round(lo, 3), round(hi, 3)], "rows": sorted(rows, key=lambda r: r["seed"])}
    if any(r.get("object") for r in rows):           # per object in a scene across objects
        by: dict = {}
        for r in rows:
            b = by.setdefault(r.get("object") or "?", [0, 0])
            b[0] += int(r["passed"])
            b[1] += 1
        tests["by_object"] = {k: {"passed": v[0], "layouts": v[1]} for k, v in sorted(by.items())}
    tf = folder / f"tests_{stamp}.json"
    write_json(tf, tests)
    return {"tests": tests, "tf": tf, "ok": ok, "rows": rows, "tests_min": (time.time() - t_tests) / 60}


def _export_and_test(prog, stage_sfx: str, folder: Path, data_dirs, recipe: dict, program: dict, npz: Path,
                     info: dict, stamp: str, servo_mode: str, workers: int, store, skill_id: str,
                     test_layouts: int | None = None) -> dict:
    """ONNX export, policy.json (one call per segment in described scenes) and the tests on new layouts (all the
    recipe's, or the first test_layouts of them: a quick test between training steps)."""
    from .. import catalogue, onnx_policy, policy_spec, twinenv
    prog.update("export" + stage_sfx, 0.1, "exporting")
    twinenv.prepare(servo_mode)
    onnx_path = folder / f"policy_{stamp}.onnx"
    check = onnx_policy.export(npz, onnx_path)
    call_seconds = math.ceil(info["data"]["max_ticks"] / 50.0) + 1.0
    sc = catalogue.scene(program["scene"])
    observation = sc.get("observation") or recipe.get("observation", "cube_cam")
    segments, grip = None, "pinch"
    if program["scene"] == "jenga_tower":       # one network call per push
        st = segment_stats(data_dirs)
        call_seconds = (math.ceil(max(st["ticks"]) / 50.0) + 1.0) if st["ticks"] else call_seconds
        grip = "point"
    elif sc.get("legacy"):
        grip = None if program["scene"] == "hand_over_cube" else "power"
    if sc.get("kind") == "generic":           # one call per segment of the program, as long as its longest demonstration
        from .. import objects_cam
        st = segment_stats(data_dirs)
        segs = objects_cam.program_segments(program)
        segments = [{"object": sg["object"], "place": sg["place"], "push": sg["push"], "look_before": sg["look_before"],
                     "seconds": (math.ceil(st["ticks"][k] / 50.0) + 1.0) if k < len(st["ticks"]) else call_seconds,
                     "grip": (st["grips"][k] if k < len(st["grips"]) else None) or "pinch"} for k, sg in enumerate(segs)]
        call_seconds = round(sum(sg["seconds"] for sg in segments), 1)
        grip = segments[0]["grip"]
    pspec = policy_spec.build(onnx_path, observation, check, check,
                              {"npz": npz.name, "trained": now_iso(), "recipe": recipe["template"],
                               "train_info": {k: info[k] for k in ("params", "width", "depth", "minutes", "epochs", "val_loss", "val_first_mae_deg", "data")}},
                              call_seconds=call_seconds, ensemble_k=float(recipe["tests"].get("ensemble_k", 0.05)), grip=grip)
    if segments:
        pspec["segments"] = segments
        from .. import blocks_generic as BG
        pspec["camera_centre"] = BG.CAMERA_CENTRE      # its demonstrations saw the camera through this rule
    if recipe["data"].get("vary"):
        pspec["varied_objects"] = recipe["data"]["vary"]
    pj = folder / f"policy_{stamp}.json"
    write_json(pj, pspec)
    if not stage_sfx:                                 # the first network is the skill's until a round beats it
        store.update(skill_id, status="testing", files={"policy": pj.name, "onnx": onnx_path.name},
                     note=f"exported, check max diff {check['max_abs_diff']:.1e}")
    else:
        store.update(skill_id, status="testing", note=f"exported {pj.name}, check max diff {check['max_abs_diff']:.1e}")
    prog.update("export" + stage_sfx, 1.0, "exported")
    t = _test_policy(prog, "test" + stage_sfx, folder, program, recipe, pj, call_seconds, servo_mode, workers,
                     int(test_layouts or recipe["tests"]["layouts"]), stamp)
    return {"pj": pj, "onnx": onnx_path, "info": info, "call_seconds": call_seconds, **t}


def run(job_dir: Path, spec: dict) -> dict:
    s = settings()
    store = SkillStore()
    skill_id = spec["skill_id"]
    folder = store.folder(skill_id)
    program = store.load_file(skill_id, "teacher")
    recipe = store.load_file(skill_id, "train")
    if not recipe:                                   # no train.json: a new training from the template
        recipe = s.train_template(spec.get("template") or s.get("training.default_template"))
        recipe.setdefault("training", {}).setdefault("loader", s.get("training.loader", "windowed"))
    servo_mode = str(spec.get("servo_mode") or s.get("twin.servo_mode", "0"))
    workers = int(spec.get("workers") or s.workers())
    prog = common.Progress(job_dir, stages_for(recipe))
    data_dir = folder / "data"
    stamp = time.strftime("%Y%m%d-%H%M%S")
    from .. import catalogue as _cat
    _obs = _cat.observations().get(_cat.scene(program["scene"]).get("observation") or "", {})
    recipe = {**recipe, "relative": _obs.get("relative") or [[0, 6, 0]],
              "observation": _cat.scene(program["scene"]).get("observation") or recipe.get("observation")}
    store.update(skill_id, status="generating_data", note=f"training started ({recipe['template']})")
    threads = int(spec.get("threads") or s.torch_threads())
    global _GUARD
    from .. import pibguard
    _GUARD = pibguard.guard()                      # pib first: workers, pauses and heat (None when switched off)
    if _GUARD is not None:
        common.log(f"pib first: at most {workers} workers, RAM reserve {_GUARD.reserve / 2**30:.1f} GB, pause above "
                   f"{_GUARD.cpu_pause:.0f} % of pib's own CPU; priority {os.getpriority(os.PRIO_PROCESS, 0)} (nice), "
                   f"own CPU by {_GUARD.own_mode}")
    steps = recipe.get("steps") or {}
    sizes = [int(x) for x in steps.get("layouts") or []]
    if len(sizes) < 2:                               # one go: as before
        dstats = record_demos(job_dir, prog, program, recipe, data_dir, servo_mode, workers)
        store.update(skill_id, status="training", note=f"{dstats['usable_new']} new usable demonstrations")
        npz = folder / f"policy_{stamp}.npz"
        info = train(prog, data_dir, recipe, npz, threads, guard=_GUARD)
        best = _export_and_test(prog, "", folder, [data_dir], recipe, program, npz, info, stamp, servo_mode, workers,
                                store, skill_id)
        steps_out = []
    else:                                            # in steps: stop at the first step whose quick test passes
        best, dstats, steps_out = _train_in_steps(job_dir, prog, folder, data_dir, recipe, program, stamp, servo_mode,
                                                  workers, threads, store, skill_id)
    first = best
    rounds_out = []
    corr = recipe.get("corrections") or {}
    dirs = [data_dir]
    for r in range(1, int(corr.get("rounds") or 0) + 1):
        if _cat.scene(program["scene"]).get("kind") != "generic":
            common.log("correction rounds run in described scenes only: skipped")
            break
        cdir = data_dir / f"corrections_{stamp}_r{r}"
        store.update(skill_id, status="generating_data", note=f"correction round {r}: the teacher takes over from the network")
        cst = record_corrections(prog, f"corr{r}", program, recipe, dirs, cdir, servo_mode, workers, best["pj"], r)
        dirs = dirs + [cdir]
        store.update(skill_id, status="training", note=f"round {r}: {cst['usable']} correction demonstrations")
        stamp_r = f"{stamp}-r{r}"
        npz_r = folder / f"policy_{stamp_r}.npz"
        info_r = train(_Rename(prog, f"train{r}"), dirs, recipe, npz_r, threads, guard=_GUARD)
        res = _export_and_test(prog, str(r), folder, dirs, recipe, program, npz_r, info_r, stamp_r, servo_mode, workers,
                               store, skill_id)
        rounds_out.append({**cst, "tests": {k: res["tests"][k] for k in ("layouts", "passed", "rate", "ci95", "policy")},
                           "kept": res["ok"] >= best["ok"]})
        common.log(f"round {r}: tests {res['ok']}/{len(res['rows'])} (before {best['ok']}/{len(best['rows'])})")
        if res["ok"] >= best["ok"]:                  # the network the Library runs: the best, ties to the newer
            best = res
    tests, info = best["tests"], best["info"]
    from .. import estimates
    teacher_s = ((store.get(skill_id).get("results") or {}).get("teacher_test") or {}).get("s_per_layout")
    speed = estimates.record_training(
        scene_id=program["scene"], skill_id=skill_id, workers=workers, s_per_demo=dstats.get("s_per_demo"),
        s_per_test=round(first["tests_min"] * 60 * workers / max(1, len(first["rows"])), 2) if first["rows"] else None,
        teacher_s_per_layout=teacher_s, data_min=dstats.get("wall_min") if dstats.get("new") else None,
        tests_min=round(first["tests_min"], 1),
        train_min=round(float(first["info"].get("train_s") or 60 * float(recipe["training"].get("minutes") or 0)) / 60, 1),
        training={k: first["info"].get(k) for k in ("s_per_step", "batch", "width", "depth", "train_samples", "val_samples",
                                                     "epochs", "loader")} | {"layouts": dstats.get("layouts"),
                                                                             "usable": (first["info"].get("data") or {}).get("episodes"),
                                                                             "threads": threads})
    results = {"tests": {k: tests[k] for k in ("layouts", "passed", "rate", "ci95", "policy", "by_object") if k in tests},
               "training": {k: info[k] for k in ("params", "epochs", "val_loss", "val_first_mae_deg")},
               "data": dstats, "speed": speed}
    if rounds_out:
        results["corrections"] = {"before": {k: first["tests"][k] for k in ("layouts", "passed", "rate", "ci95", "policy")},
                                  "rounds": rounds_out}
    if steps_out:
        results["steps"] = steps_out
    if _GUARD is not None:
        results["pib_first"] = _GUARD.summary()
    ok, n = best["ok"], len(best["rows"])
    note = f"tests {ok}/{n}" + (f" (before the corrections {first['ok']}/{len(first['rows'])})" if rounds_out else "")
    if steps_out:
        note += f"; stopped after step {len(steps_out)} of {len(sizes)} ({steps_out[-1]['layouts']} layouts)"
    store.update(skill_id, status="done", files={"policy": best["pj"].name, "onnx": best["onnx"].name, "tests": best["tf"].name},
                 results=results, note=note, available="ready")
    return {"ok": True, "tests": {k: tests[k] for k in ("layouts", "passed", "rate", "ci95", "by_object") if k in tests},
            "policy": best["pj"].name,
            **({"corrections": rounds_out} if rounds_out else {}), **({"steps": steps_out} if steps_out else {})}


def _train_in_steps(job_dir, prog, folder, data_dir, recipe, program, stamp, servo_mode, workers, threads, store,
                    skill_id):
    """recipe steps {"layouts": [500, 1500, 3000], "minutes": [8, 16, 24], "quick_tests": 30, "pass_rate": 0.9}:
    record up to each step's layouts (the demonstrations so far are kept), train with that step's minutes, and
    after every step but the last test on the first quick_tests test layouts; at pass_rate or better stop there
    and run the full tests with that network. The last step always runs the full tests."""
    st = recipe["steps"]
    sizes = [int(x) for x in st["layouts"]]
    mins = list(st.get("minutes") or [recipe["training"].get("minutes")] * len(sizes))
    epochs = list(st.get("epochs") or [recipe["training"].get("epochs")] * len(sizes))
    quick, target = int(st.get("quick_tests") or 30), float(st.get("pass_rate", 0.9))
    steps_out, dfirst, res = [], None, None
    for k, n in enumerate(sizes):
        sfx = "" if k == 0 else f"_s{k}"
        last = k == len(sizes) - 1
        rk = {**recipe, "data": {**recipe["data"], "layouts": n},
              "training": {**recipe["training"], "minutes": mins[k], "epochs": epochs[k]}}
        store.update(skill_id, status="generating_data", note=f"step {k + 1} of {len(sizes)}: up to {n} layouts")
        dst = record_demos(job_dir, _Rename(prog, {"data": "data" + sfx}), program, rk, data_dir, servo_mode, workers)
        dfirst = dfirst or dst
        store.update(skill_id, status="training", note=f"step {k + 1}: {dst['usable_new']} new usable demonstrations")
        stamp_k = stamp if k == 0 else f"{stamp}-s{k + 1}"
        npz = folder / f"policy_{stamp_k}.npz"
        info = train(_Rename(prog, {"train": "train" + sfx}), data_dir, rk, npz, threads, guard=_GUARD)
        res = _export_and_test(prog, sfx, folder, [data_dir], rk, program, npz, info, stamp_k, servo_mode, workers,
                               store, skill_id, test_layouts=None if last else quick)
        rate = res["ok"] / max(1, len(res["rows"]))
        steps_out.append({"step": k + 1, "layouts": n, "minutes": mins[k], "epochs": epochs[k], "usable": info["data"]["episodes"],
                          "test_layouts": len(res["rows"]), "passed": res["ok"], "rate": round(rate, 3)})
        common.log(f"step {k + 1}/{len(sizes)}: {n} layouts, tests {res['ok']}/{len(res['rows'])}")
        if last:
            break
        if rate >= target:
            if quick < int(recipe["tests"]["layouts"]):     # the full tests for the network it stops with
                full = _test_policy(prog, "test_final", folder, program, rk, res["pj"], res["call_seconds"], servo_mode,
                                    workers, int(recipe["tests"]["layouts"]), f"{stamp_k}-full")
                res = {**res, **full}
            steps_out[-1]["stopped_here"] = True
            break
    dstats = {**dfirst, "layouts": steps_out[-1]["layouts"],
              "usable_total": steps_out[-1]["usable"], "steps": len(steps_out)}
    return res, dstats, steps_out


class _Rename:
    """A Progress seen under other stage names: train() reports to "train", record_demos() to "data" (a str: the
    new name for "train"; a dict: old -> new)."""

    def __init__(self, prog, stage):
        self.prog = prog
        self.map = stage if isinstance(stage, dict) else {"train": stage}

    def update(self, stage: str, frac: float, message: str = "", **extra) -> None:
        self.prog.update(self.map.get(stage, stage), frac, message, **extra)

    def note(self, message: str, **extra) -> None:
        self.prog.note(message, **extra)

    def set_extra(self, **extra) -> None:
        self.prog.set_extra(**extra)


def main():
    args = common.parse("Train a Studio skill")
    spec = common.job_spec(Path(args.job))
    out = run(Path(args.job), spec)
    common.save_json(Path(args.job) / "result.json", out)


if __name__ == "__main__":
    main()
