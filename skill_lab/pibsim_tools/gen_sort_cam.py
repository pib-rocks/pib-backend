"""Demonstrations for camera-based cube sorting on pib advanced (runs on Linux and on Windows via the job runner).

Per layout: new cube layout, friction and mass; pib advanced's Feetech servos with the measured flaw ranges and
gravity sag (pibsim.realism); a new OAK-D Lite setup (pibsim.oak: noise, holes, calibration and mounting errors,
latency). The camera-based planner decides which cube to move next; the privileged scripted teacher (true cube pose)
does the pick-and-place; DART noise on half of the layouts. Every tick of every call is recorded with what the
student will see (camera estimate, joints as read) and the command the teacher sent.

usage: gen_sort_cam.py OUT_DIR SEED0 N_LAYOUTS WORKERS [MINUTES]
Resumable: layouts already listed in OUT_DIR/meta_*.jsonl are skipped. Stops starting new layouts after MINUTES."""
import os
import sys

for v in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
    os.environ.setdefault(v, "1")
import glob
import json
import time
from multiprocessing import Pool

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


_SCENE = {}


def make_sim(fr, mass):
    """One scene file per worker (written once: no file churn in a synced folder), friction and mass set per layout."""
    from pibsim import sort as S
    from pibsim.robot import Pib
    if "path" not in _SCENE:
        for k in range(5):
            try:
                _SCENE["path"] = S.build_sort_scene(name=f"scene_scam_{os.getpid()}.xml")
                break
            except OSError:
                time.sleep(1 + k)
    sim = Pib(_SCENE["path"])
    m = sim.m
    for c in S.ORDER:
        g, b = m.geom(f"cube_{c}").id, m.body(f"cube_{c}").id
        m.geom_friction[g, 0] = fr
        m.body_mass[b] = mass
        m.body_inertia[b] = mass * S.EDGE ** 2 / 6
    import mujoco
    mujoco.mj_setConst(m, sim.d)          # constraint regularisation depends on the masses
    return sim


def layout(args):
    out, seed, t_stop = args
    if time.time() > t_stop:
        return None
    from pibsim import realism as R
    from pibsim import sort as S
    from pibsim import sort_cam as SC
    t0 = time.time()
    rng = np.random.default_rng(seed)
    lay = S.sample_layout(rng)
    fr, mass = float(rng.uniform(0.7, 1.3)), float(rng.uniform(0.035, 0.09))
    sim = make_sim(fr, mass)
    sim.record = False
    R.apply_measured(sim, rng)
    S.reset_sort(sim, lay)
    cam = SC.attach_camera(sim, rng)
    sim.hold(0.2)
    dart = seed % 2 == 1
    if dart:
        sd = float(rng.uniform(0.003, 0.008))
        st = np.zeros(6)

        def ou():
            st[:] = 0.9 * st + rng.normal(0, sd, 6)
            return st.copy()
        sim.action_noise = ou
    cur = {"obs": [], "act": [], "goal": None}
    inner = sim._tick

    def tick(q_arm, hand):
        if cur["goal"] is not None:
            c, pad = cur["goal"]
            cur["obs"].append(SC.observe_cam(sim, cam, c, pad))
            cur["act"].append(np.concatenate([q_arm, [hand]]).astype(np.float32))
        inner(q_arm, hand)
    sim._tick = tick
    subs = []

    def skill(s, c, pad):
        cur["goal"], cur["obs"], cur["act"] = (c, pad), [], []
        before = {o: S.cube_pos(s, o) for o in S.ORDER if o != c}
        info = S.pick_place_cube(s, c, pad)
        cur["goal"] = None
        moved = max(float(np.linalg.norm(S.cube_pos(s, o)[:2] - p[:2])) for o, p in before.items())
        ok = S.on_pad(s, c, pad) and moved < 0.02
        k = len(subs)
        meta = dict(seed=seed, sub=k, cube=c, success=bool(ok), on_pad=bool(S.on_pad(s, c, pad)), others_moved_m=round(moved, 4),
                    dropped=bool(info.get("dropped", False)), dart=dart, n=len(cur["obs"]))
        tmp = os.path.join(out, f"tmp_{seed}_{k}.npz")
        np.savez_compressed(tmp, obs=np.array(cur["obs"], np.float32), act=np.array(cur["act"], np.float32))
        os.replace(tmp, os.path.join(out, f"cam_{seed}_{k}.npz"))
        subs.append(meta)
    res = SC.sort_cubes_cam(sim, cam, skill, max_calls=5)
    rec = dict(seed=seed, friction=fr, mass=mass, dart=dart, **res, subs=subs, wall_s=round(time.time() - t0, 1),
               cam={k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in cam.p.items()})
    with open(os.path.join(out, f"meta_{os.getpid()}.jsonl"), "a") as f:
        f.write(json.dumps(rec) + "\n")
    return rec


if __name__ == "__main__":
    out, seed0, n, workers = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
    minutes = float(sys.argv[5]) if len(sys.argv) > 5 else 1e6
    os.makedirs(out, exist_ok=True)
    done = set()
    for fn in glob.glob(os.path.join(out, "meta_*.jsonl")):
        for line in open(fn):
            try:
                done.add(json.loads(line)["seed"])
            except Exception:
                pass
    t_stop = time.time() + 60 * minutes
    jobs = [(out, s, t_stop) for s in range(seed0, seed0 + n) if s not in done]
    print(f"{len(done)} layouts already there, {len(jobs)} to go, {workers} workers, stop after {minutes:.0f} min", flush=True)
    t0, recs = time.time(), []
    with Pool(workers) as p:
        for r in p.imap_unordered(layout, jobs, chunksize=1):
            if r is None:
                continue
            recs.append(r)
            if len(recs) % 20 == 0:
                subs = [m for e in recs for m in e["subs"]]
                print(f"{len(recs)} layouts in {time.time() - t0:.0f}s ({len(recs) / (time.time() - t0):.2f}/s): "
                      f"sorted {sum(e['sorted'] == 3 for e in recs)}/{len(recs)}, good demos "
                      f"{sum(m['success'] for m in subs)}/{len(subs)}", flush=True)
    subs = [m for e in recs for m in e["subs"]]
    print(f"done: {len(recs)} layouts, sorted {sum(e['sorted'] == 3 for e in recs)}, good demos "
          f"{sum(m['success'] for m in subs)}/{len(subs)}, {time.time() - t0:.0f}s", flush=True)
