"""Demonstrations for the two-hand cube transfer on pib advanced (Linux, or Windows through the job runner).

Per episode: new cube position and angle, friction and mass; both arms with the measured Feetech flaw ranges and
gravity sag (drawn independently per arm); a new OAK-D Lite setup. The privileged scripted teacher (pibsim.transfer)
picks with the right hand, hands over and the left hand takes the cube; DART noise on both arms in half the episodes.
Every tick is recorded with what the network will see (camera estimate, both arms' joints as read) and the commands
the teacher sent to both arms and hands.

usage: gen_transfer_cam.py OUT_DIR SEED0 N WORKERS [MINUTES]     (resumable: episodes in OUT_DIR/meta_*.jsonl skip)"""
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


def scene_path():
    from pibsim import transfer as T
    if "path" not in _SCENE:
        for k in range(5):
            try:
                _SCENE["path"] = T.build_transfer_scene(name=f"scene_trgen_{os.getpid()}.xml")
                break
            except OSError:
                time.sleep(1 + k)
    return _SCENE["path"]


def setup(seed):
    """Everything drawn for one episode, in a fixed order (the test uses the same function)."""
    from pibsim import realism as R
    from pibsim import transfer as T
    from pibsim import transfer_cam as TC
    rng = np.random.default_rng(seed)
    cube = T.sample_cube(rng)
    fr, mass = float(rng.uniform(0.7, 1.3)), float(rng.uniform(0.035, 0.09))
    sim, bi = T.make_sim(scene_path(), fr, mass)
    R.apply_measured(sim, rng)
    bi.apply_measured_left(rng)
    T.reset_transfer(sim, bi, cube)
    cam = TC.attach_camera(sim, rng)
    TC.look(cam)
    sim.finger_off = np.radians(np.random.default_rng(seed + 7_000_000).normal(0, 0.3, len(TC.FINGER_JOINTS)))
    return rng, sim, bi, cam, dict(cube=[round(v, 4) for v in cube], friction=round(fr, 3), mass=round(mass, 4))


def episode(args):
    out, seed, t_stop = args
    if time.monotonic() > t_stop:
        return None
    from pibsim import transfer as T
    from pibsim import transfer_cam as TC
    t0 = time.time()
    rng, sim, bi, cam, info = setup(seed)
    dart = seed % 2 == 1
    if dart:
        sd = float(rng.uniform(0.003, 0.008))
        st_r, st_l = np.zeros(6), np.zeros(6)

        def ou_r():
            st_r[:] = 0.9 * st_r + rng.normal(0, sd, 6)
            return st_r.copy()

        def ou_l():
            st_l[:] = 0.9 * st_l + rng.normal(0, sd, 6)
            return st_l.copy()
        sim.action_noise, bi.action_noise_l = ou_r, ou_l
    obs, act = [], []
    inner = bi.tick

    def tick(q_r, h_r, q_l, h_l):
        obs.append(TC.observe(sim, bi, cam))
        act.append(np.concatenate([q_r, [h_r], q_l, [h_l]]).astype(np.float32))
        inner(q_r, h_r, q_l, h_l)
    bi.tick = tick
    res = T.teacher(sim, bi)
    tmp = os.path.join(out, f"tmp_{seed}.npz")
    np.savez_compressed(tmp, obs=np.array(obs, np.float32), act=np.array(act, np.float32))
    os.replace(tmp, os.path.join(out, f"tr_{seed}.npz"))
    rec = dict(seed=seed, dart=dart, n=len(obs), **res, **info, wall_s=round(time.time() - t0, 1),
               dbg=getattr(sim, "_dbg", {}), cam={k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in cam.p.items()})
    with open(os.path.join(out, f"meta_{os.getpid()}.jsonl"), "a") as f:
        f.write(json.dumps(rec) + "\n")
    sim.on_tick, cam.sim, bi.sim, sim.cam, bi.tick = None, None, None, None, None    # break reference cycles
    import gc
    gc.collect()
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
    t_stop = time.monotonic() + 60 * minutes   # immune to clock changes
    jobs = [(out, s, t_stop) for s in range(seed0, seed0 + n) if s not in done]
    print(f"{len(done)} episodes already there, {len(jobs)} to go, {workers} workers, stop after {minutes:.0f} min", flush=True)
    t0, recs = time.time(), []
    with Pool(workers, maxtasksperchild=40) as p:      # fresh workers now and then: bounded memory
        for r in p.imap_unordered(episode, jobs, chunksize=1):
            if r is None:
                continue
            recs.append(r)
            if len(recs) % 25 == 0:
                print(f"{len(recs)} episodes in {time.time() - t0:.0f}s ({len(recs) / (time.time() - t0):.2f}/s): "
                      f"lifted {sum(e['lifted'] for e in recs)}, transferred {sum(e['held_left'] for e in recs)}", flush=True)
    print(f"done: {len(recs)} episodes, lifted {sum(e['lifted'] for e in recs)}, transferred "
          f"{sum(e['held_left'] for e in recs)}, {time.time() - t0:.0f}s", flush=True)
