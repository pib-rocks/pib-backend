"""Test of camera-based cube sorting on pib advanced (measured Feetech flaws + sag, simulated OAK-D Lite).

Every method sees the same test layouts (seeds TEST0 + i, never used for training): same cube layout, friction, mass,
servo flaws and camera setup; the camera-based planner decides which cube to move next in every case.
  teacher     scripted pick-and-place given the TRUE cube pose (privileged reference, the demonstrator)
  camteacher  the same scripted motions planned on camera estimates only (no learning)
  oldpolicy   the earlier learned skill (policy/sort_mlp.npz, trained on true positions, no servo flaws) fed camera
              estimates
  student     the new network (camera estimates, joints as read, 0.7 s of history)
Success = all three cubes on their pads (true poses). 95 % intervals: Wilson.

usage: eval_sort_cam.py OUT.jsonl METHODS N [TEST0] [WORKERS] [POLICY] [MINUTES] [I0] [KEY=VALUE ...]
Resumable: (method, i) pairs already in OUT.jsonl are skipped."""
import os
import sys

for _a in [a for a in sys.argv[1:] if "=" in a and a.split("=", 1)[0].isupper()]:   # KEY=VALUE options (job runner)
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
CUBE_S = float(os.environ.get("CUBE_S", "9.0"))
ENS_K = float(os.environ.get("ENS_K", "0.05"))       # temporal-ensembling weight of the student (ACT: 0.01)
_POL = {}


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 0.0)
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return (max(0.0, c - h), min(1.0, c + h))


def run_old_policy_cam(sim, cam, pol, c, pad, duration=CUBE_S, ensemble_k=0.05):
    from pibsim import sort_cam as SC
    from pibsim.policy import K
    n = int(round(duration / sim.dt_ctrl))
    preds = []
    for t in range(n):
        o = SC.observe_cam(sim, cam, c, pad)
        obs = np.concatenate([o[:7], o[7:10], o[12:14]]).astype(np.float32)     # the old 12-d layout
        chunk = pol.predict(obs)
        chunk[:, :6] += obs[:6]
        preds.append((t, chunk))
        preds = [(t0, ch) for (t0, ch) in preds if t - t0 < K]
        acts = np.array([ch[t - t0] for t0, ch in preds])
        ws = np.exp(-ensemble_k * np.array([t - t0 for t0, _ in preds]))
        a = np.average(acts, axis=0, weights=ws)
        sim._tick(np.clip(a[:6], sim.ik.lo, sim.ik.hi), float(np.clip(a[6], 0.0, 1.0)))


def one(args):
    method, i, test0, policy_path = args
    from gen_sort_cam import make_sim
    from pibsim import realism as R
    from pibsim import sort as S
    from pibsim import sort_cam as SC
    t0 = time.time()
    seed = test0 + i
    rng = np.random.default_rng(seed)
    lay = S.sample_layout(rng)
    fr, mass = float(rng.uniform(0.7, 1.3)), float(rng.uniform(0.035, 0.09))
    sim = make_sim(fr, mass)
    sim.record = False
    R.apply_measured(sim, rng)
    S.reset_sort(sim, lay)
    cam = SC.attach_camera(sim, rng)
    sim.hold(0.2)
    if method == "teacher":
        skill = lambda s, c, p: S.pick_place_cube(s, c, p)
    elif method == "camteacher":
        skill = lambda s, c, p: SC.pick_place_cam(s, cam, c, p)
    elif method == "oldpolicy":
        if "old" not in _POL:
            from pibsim.policy import MLPPolicy
            _POL["old"] = MLPPolicy(os.path.join(ROOT, "policy", "sort_mlp.npz"))
        skill = lambda s, c, p: run_old_policy_cam(s, cam, _POL["old"], c, p)
    elif method == "student":
        if "student" not in _POL:
            from pibsim.policy_big import BigPolicy
            _POL["student"] = BigPolicy(policy_path)
        skill = lambda s, c, p: SC.run_cam_policy(s, cam, _POL["student"], c, p, duration=CUBE_S, ensemble_k=ENS_K)
    else:
        raise ValueError(method)
    res = SC.sort_cubes_cam(sim, cam, skill, max_calls=5)
    return dict(method=method, i=i, seed=seed, **res, on_pad={c: S.on_pad(sim, c) for c in S.ORDER},
                friction=round(fr, 3), mass=round(mass, 4), wall_s=round(time.time() - t0, 1))


def summarise(path):
    rows = [json.loads(l) for l in open(path)]
    out = {}
    for m in sorted({r["method"] for r in rows}):
        rr = [r for r in rows if r["method"] == m]
        k = sum(r["sorted"] == 3 for r in rr)
        cubes = sum(r["sorted"] for r in rr)
        lo, hi = wilson(k, len(rr))
        clo, chi = wilson(cubes, 3 * len(rr))
        out[m] = dict(n=len(rr), fully_sorted=k, rate=round(k / len(rr), 3), ci95=[round(lo, 3), round(hi, 3)],
                      cubes_on_pad=cubes, cube_rate=round(cubes / (3 * len(rr)), 3), cube_ci95=[round(clo, 3), round(chi, 3)],
                      mean_calls=round(float(np.mean([r["calls"] for r in rr])), 2),
                      planner_wrong=sum(r["believed_sorted"] != r["sorted"] for r in rr))
    return out


if __name__ == "__main__":
    out, methods, n = sys.argv[1], sys.argv[2].split(","), int(sys.argv[3])
    test0 = int(sys.argv[4]) if len(sys.argv) > 4 else 200000
    workers = int(sys.argv[5]) if len(sys.argv) > 5 else 2
    policy_path = sys.argv[6] if len(sys.argv) > 6 else ""
    minutes = float(sys.argv[7]) if len(sys.argv) > 7 else 1e6
    i0 = int(sys.argv[8]) if len(sys.argv) > 8 else 0
    done = set()
    if os.path.exists(out):
        for l in open(out):
            r = json.loads(l)
            done.add((r["method"], r["i"]))
    jobs = [(m, i, test0, policy_path) for i in range(i0, n) for m in methods if (m, i) not in done]
    print(f"{len(done)} done, {len(jobs)} to go", flush=True)
    t_stop = time.time() + 60 * minutes
    t0 = time.time()
    with Pool(workers) as p:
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
