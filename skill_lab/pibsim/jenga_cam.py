"""Jenga through the simulated OAK-D Lite, the push felt through the arm servos' load readings, with pib advanced at
its worst-case servo flaws.

What changes against the original Jenga skill (pibsim.jenga): the tower stands anywhere in a 2 x 2 cm area, so the
robot has to see it; the network never gets the simulator's block positions, finger contact force or block
displacement, only the head camera's estimate of the tower's top block (where the tower is), the push target that
follows from it and the known block geometry, the camera's estimate of the marker on the back of the right hand, the
joints as read and the six arm servos' load readings (pibsim.realism.servo_load: pushing on a block that carries load
shows up there; pib has no force sensor in the wrist, Fazeli et al. 2019 used one). The privileged teacher pushes as
before (true block, finger force, tower motion) with the arm at its worst-case flaws.

Observation per tick (26): arm joints as read (6), hand command (1), tower estimate (3), its age (1), valid (1), push
target from it (3: the block's near end face), hand marker estimate (3), age (1), valid (1), arm servo loads (6)."""
import math

import numpy as np

from . import jenga as J
from .oak import OakDLite

OBS_JENGA = 26
ACT_JENGA = 7
HIST_N, HIST_STRIDE = 8, 5
TOWER_SPREAD = 0.01                       # tower centre within +-1 cm of the reach-scanned spot
REF = "blk_11_0"                          # the top level's block nearest the robot: in view, says where the tower is
HEAD_TURN, HEAD_TILT = math.radians(20.0), math.radians(15.0)   # the tower (levels 4-11) at 0.45-0.55 m, in view
PUSH_S = 9.5                              # time budget per push (the original Jenga policy's)


def attach_camera(sim, rng, params=None):
    cam = OakDLite(sim, rng, params, targets=[REF, "marker_r"], turn=HEAD_TURN, tilt=HEAD_TILT)
    cam.aim_head()
    prev = sim.on_tick

    def on_tick():
        cam.step()
        if prev is not None:
            prev()
    sim.on_tick = on_tick
    sim.cam = cam
    cam.watch = [REF, "marker_r"]
    return cam


def tower_from_ref(est, cam=None, levels=J.LEVELS):
    """Tower axis from the camera's estimate of the top level's near block: the camera sees that block's long side,
    which faces the robot 1.5 block widths (6 cm) in front of the tower's axis along the (known) push direction."""
    from .scene import TABLE_Z
    e = np.asarray(est, float) + 1.5 * J.BW * J.push_dir()
    return np.array([e[0], e[1], TABLE_Z + levels * J.BH])


def face_target(tower_est, k, b, levels=J.LEVELS):
    """Near end face centre of block (k, b) from the tower estimate and the nominal geometry (tower yaw known)."""
    from .scene import TABLE_Z
    f, l = J.push_dir(), J.lat_dir()
    off = (b - 1) * (J.BW + J.GAP)
    c = np.array([tower_est[0], tower_est[1], 0.0]) + off * l
    c[2] = TABLE_Z + (k + 0.5) * J.BH
    return c - f * (J.BL / 2)


def observe(sim, cam, k, b):
    from .realism import q_read_noisy, servo_load
    e, a, v = cam.estimate(REF)
    tw = tower_from_ref(e, cam) if v else np.zeros(3)
    tgt = face_target(tw, k, b) if v else np.zeros(3)
    em, am, vm = cam.estimate("marker_r")
    return np.concatenate([q_read_noisy(sim), [sim.hand_state], tw, [a, v], tgt, em, [am, vm],
                           servo_load(sim)]).astype(np.float32)


def stack_history(seq, t, n=HIST_N, stride=HIST_STRIDE):
    return np.concatenate([seq[max(0, t - k * stride)] for k in range(n)])


def run_push(sim, tower, cam, policy, k, b, duration=PUSH_S, ensemble_k=0.05):
    """Learned push of block (k, b): approach, gentle push, pull back, from the camera and the servo loads only."""
    n = f"blk_{k}_{b}"
    tower.active = n
    sim.jenga_force = sim.jenga_peak = 0.0
    K_ = policy.K
    cmd = policy.x_mu.size == policy.hist_n * (OBS_JENGA + 6)   # trained with ACT_REL=cmd (train_skill.py)
    seq, preds = [], []
    for t in range(int(round(duration / sim.dt_ctrl))):
        o = observe(sim, cam, k, b)
        seq.append(np.concatenate([o, sim.q_arm]).astype(np.float32) if cmd else o)
        x = stack_history(seq, t, policy.hist_n, policy.hist_stride)
        chunk = policy.predict(x)
        chunk[:, 0:6] += (np.asarray(sim.q_arm, np.float32) if cmd else seq[-1][0:6])
        preds.append((t, chunk))
        preds = [(t0, ch) for (t0, ch) in preds if t - t0 < K_]
        acts = np.array([ch[t - t0] for t0, ch in preds])
        ws = np.exp(-ensemble_k * np.array([t - t0 for t0, _ in preds]))
        a = np.average(acts, axis=0, weights=ws)
        sim._tick(np.clip(a[0:6], sim.ik.lo, sim.ik.hi), 1.0)
        sim.jenga_force = tower.finger_force(n)                 # bookkeeping only (not an input)
        sim.jenga_peak = max(sim.jenga_peak, sim.jenga_force)
    if tower.removed(n):
        tower.out.add(n)
        return "removed"
    return "stuck" if sim.jenga_peak > J.F_STUCK and tower.disp_along(n) < 0.03 else "pushed"
