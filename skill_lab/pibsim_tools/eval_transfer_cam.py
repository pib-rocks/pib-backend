"""Test of the two-hand cube transfer on pib advanced (measured Feetech flaws and sag on both arms, simulated OAK-D Lite).

Every method gets the same new setups (seeds TEST0 + i, never used for training): cube position and angle, friction,
mass, both arms' servo flaws, camera setup. Stages as in ACT (Zhao et al. 2023): lifted by the right hand; transferred
= at the end the cube is held by the left hand only, at least 6 cm above the table.
  student     the learned network: camera estimate of the cube, both arms' joints as read, 0.7 s of history
  teacher     the scripted transfer with privileged information (true cube pose, true hand positions, grasp check)
  camteacher  the same script without it: pick where the camera says, assume the cube sits at the nominal pinch
              centre, aim and correct the left hand with the joint readings only, no regrasp
  camteacher_f  camteacher plus the finger servos' readings: re-grasps when they say the left hand missed
usage: eval_transfer_cam.py OUT.jsonl METHODS N [TEST0] [WORKERS] [POLICY] [MINUTES] [I0] [KEY=VALUE ...]   (resumable;
KEY=VALUE arguments set options such as TRANSFER_S=15 or TR_YAW_SPREAD=0.785: the job runner passes no environment)"""
import os
import sys

for _a in [a for a in sys.argv[1:] if "=" in a and a.split("=", 1)[0].isupper()]:
    os.environ[_a.split("=", 1)[0]] = _a.split("=", 1)[1]
    sys.argv.remove(_a)

for v in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
    os.environ.setdefault(v, "1")
import json
import math
import time
from multiprocessing import Pool

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
_POL = {}


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 0.0)
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return (max(0.0, c - h), min(1.0, c + h))


def one(args):
    method, i, test0, policy_path = args
    from gen_transfer_cam import setup
    from pibsim import transfer as T
    from pibsim import transfer_cam as TC
    from pibsim.sort_cam import centre_estimate
    t0 = time.time()
    seed = test0 + i
    rng, sim, bi, cam, info = setup(seed)
    if method == "teacher":
        res = T.teacher(sim, bi)
    elif method in ("camteacher", "camteacher_f"):
        est, _, valid = cam.estimate("cube_red")
        cen = centre_estimate(cam, est) if valid else None
        if cen is None:
            res = T.outcome(sim, False)
        else:
            res = T.teacher(sim, bi, cen=cen, inhand="nominal", left_target="fk",
                            regrasp="fingers" if method == "camteacher_f" else "none")
    elif method == "student":
        if "student" not in _POL:
            from pibsim.policy_big import BigPolicy
            _POL["student"] = BigPolicy(policy_path)
        res = TC.run_policy(sim, bi, cam, _POL["student"], duration=float(os.environ.get("TRANSFER_S", T.TRANSFER_S)))
    else:
        raise ValueError(method)
    sim.on_tick, cam.sim, bi.sim, sim.cam = None, None, None, None     # break reference cycles (memory)
    import gc
    gc.collect()
    dbg = getattr(sim, "_dbg", {}) if method != "student" else {}
    return dict(method=method, i=i, seed=seed, **res, **info, retry=bool(dbg.get("retry", False)), wall_s=round(time.time() - t0, 1))


def summarise(path):
    rows = {}
    for line in open(path):
        r = json.loads(line)
        rows[(r["method"], r["i"])] = r
    out = {}
    for m in sorted({k[0] for k in rows}):
        rr = [r for (mm, _), r in rows.items() if mm == m]
        n = len(rr)
        lifted, held = sum(r["lifted"] for r in rr), sum(r["held_left"] for r in rr)
        out[m] = dict(n=n, lifted=lifted, lifted_rate=round(lifted / n, 3), lifted_ci95=[round(v, 3) for v in wilson(lifted, n)],
                      transferred=held, rate=round(held / n, 3), ci95=[round(v, 3) for v in wilson(held, n)],
                      dropped_on_table=sum(r["on_table"] for r in rr))
    return out


if __name__ == "__main__":
    out, methods, n = sys.argv[1], sys.argv[2].split(","), int(sys.argv[3])
    test0 = int(sys.argv[4]) if len(sys.argv) > 4 else 300000
    workers = int(sys.argv[5]) if len(sys.argv) > 5 else 2
    policy_path = sys.argv[6] if len(sys.argv) > 6 else ""
    minutes = float(sys.argv[7]) if len(sys.argv) > 7 else 1e6
    i0 = int(sys.argv[8]) if len(sys.argv) > 8 else 0
    done = set()
    if os.path.exists(out):
        for line in open(out):
            r = json.loads(line)
            done.add((r["method"], r["i"]))
    jobs = [(m, i, test0, policy_path) for i in range(i0, n) for m in methods if (m, i) not in done]
    print(f"{len(done)} done, {len(jobs)} to go", flush=True)
    t_stop, t0 = time.time() + 60 * minutes, time.time()
    with Pool(workers, maxtasksperchild=40) as p:      # fresh workers now and then: bounded memory
        for k, r in enumerate(p.imap_unordered(one, jobs, chunksize=1)):
            with open(out, "a") as f:
                f.write(json.dumps(r) + "\n")
            if (k + 1) % 10 == 0:
                print(f"{k + 1}/{len(jobs)} {time.time() - t0:.0f}s", json.dumps(summarise(out)), flush=True)
            if time.time() > t_stop:
                p.terminate()
                break
    s = summarise(out)
    json.dump(s, open(out.replace(".jsonl", "_summary.json"), "w"), indent=1)
    print(json.dumps(s, indent=1), flush=True)
