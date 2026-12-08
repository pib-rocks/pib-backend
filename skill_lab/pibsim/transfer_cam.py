"""The two-hand transfer through the simulated OAK-D Lite (pibsim.oak): what the learned network sees and how it runs.

Observation per tick: right arm joints as read (6), right hand command (1), left arm joints as read (6), left hand
command (1), the camera's estimate of the cube centre (3, pushed back half an edge along the ray), the estimate's age
in seconds (1), valid flag (1); then (worst-case run) the camera's estimate of the right-hand marker (3 + age +
valid); then (round 2 only) 8 finger servo readings. The network gets 8 of these, 0.1 s apart, and outputs the next 10 commands for
both arms and hands (arm targets relative to the joints as read)."""
import numpy as np

from . import transfer as T
from .oak import OakDLite
from .sort_cam import centre_estimate

OBS_BASE = 19
MARKERS = ["marker_r"]          # camera marker on the back of the right hand (pibsim.scene). The left hand's marker
                                # faces away from the head camera at the hand-over (never measured in a test run)
OBS_MARK = 5 * len(MARKERS)                     # per marker: estimate xyz, age, valid
FINGER_JOINTS = ["j1", "j1_1", "revolute_1", "j1_2", "j1_5", "j1_6", "revolute_1_1", "j1_7"]   # index, middle, thumb
OBS_TR = OBS_BASE + OBS_MARK + len(FINGER_JOINTS)   # opposition, thumb stretch of the right then the left hand
ACT_TR = 14
# per-frame layouts of the networks trained so far: 19 base (round 1, control), 27 base + fingers (round 2),
# 24 base + right-hand marker (worst case), 32 everything
LAYOUTS = {OBS_BASE: (False, False), OBS_BASE + len(FINGER_JOINTS): (False, True), OBS_BASE + OBS_MARK: (True, False),
           OBS_TR: (True, True)}


def has_markers(sim):
    names = [sim.m.body(i).name for i in range(sim.m.nbody)]
    return all(n in names for n in MARKERS)
HIST_N, HIST_STRIDE = 8, 5


def attach_camera(sim, rng, params=None):
    marks = MARKERS if has_markers(sim) else []
    cam = OakDLite(sim, rng, params, targets=["cube_red"] + marks, turn=T.HEAD_TURN, tilt=T.HEAD_TILT)
    cam.aim_head()
    prev = sim.on_tick

    def on_tick():
        cam.step()
        if prev is not None:
            prev()
    sim.on_tick = on_tick
    sim.cam = cam
    cam.watch = ["cube_red"] + marks
    return cam


def look(cam, frames=5):
    """Snapshot of the cube before the skill starts (arms at rest, out of the way)."""
    est = cam.look(["cube_red"], frames)["cube_red"]
    return None if est is None else centre_estimate(cam, est)


def finger_read(sim):
    """Finger joints as pib advanced's hand servos (STS3215, 12-bit encoders) report them: a finger that closed all the
    way met nothing. Per-unit calibration offsets (0.3 deg) are drawn once per setup from a separate generator."""
    if not hasattr(sim, "finger_off"):
        sim.finger_off = np.zeros(len(FINGER_JOINTS))
    q = np.array([sim.d.qpos[sim.qadr[n]] for n in FINGER_JOINTS]) - sim.finger_off
    step = np.radians(360 / 4096)
    return np.round(q / step) * step


def observe(sim, bi, cam, fingers=True, markers=True):
    from .realism import q_read_noisy
    est, age, valid = cam.estimate("cube_red")
    if valid:
        est = centre_estimate(cam, est)
    parts = [q_read_noisy(sim), [sim.hand_state], bi.q_read_left(), [bi.hand_l], est, [age, valid]]
    if markers:
        for mk in MARKERS:                       # where the camera sees the hands (raw surface estimate)
            e, a, v = cam.estimate(mk)
            parts += [e, [a, v]]
    if fingers:
        parts.append(finger_read(sim))
    return np.concatenate(parts).astype(np.float32)


def stack_history(seq, t, n=HIST_N, stride=HIST_STRIDE):
    return np.concatenate([seq[max(0, t - k * stride)] for k in range(n)])


def run_policy(sim, bi, cam, policy, duration=T.TRANSFER_S, ensemble_k=0.05, on_obs=None):
    """The learned transfer: history in, chunk of K commands for both arms and hands out, temporal ensembling."""
    K = policy.K
    size = policy.x_mu.size // policy.hist_n
    cmd = size not in LAYOUTS and (size - 12) in LAYOUTS     # trained with ACT_REL=cmd: + both arms' previous commands
    markers, fingers = LAYOUTS[size - 12 if cmd else size]   # which inputs this network was trained with
    n = int(round(duration / sim.dt_ctrl))
    seq, preds = [], []
    z0, zmax = T.cube_pos(sim)[2], T.cube_pos(sim)[2]
    for t in range(n):
        o = observe(sim, bi, cam, fingers, markers)
        seq.append(np.concatenate([o, sim.q_arm, bi.q_l]).astype(np.float32) if cmd else o)
        x = stack_history(seq, t, policy.hist_n, policy.hist_stride)
        chunk = policy.predict(x)
        if cmd:
            chunk[:, 0:6] += np.asarray(sim.q_arm, np.float32)
            chunk[:, 7:13] += np.asarray(bi.q_l, np.float32)
        else:
            chunk[:, 0:6] += seq[-1][0:6]
            chunk[:, 7:13] += seq[-1][7:13]
        preds.append((t, chunk))
        preds = [(t0, ch) for (t0, ch) in preds if t - t0 < K]
        acts = np.array([ch[t - t0] for t0, ch in preds])
        ws = np.exp(-ensemble_k * np.array([t - t0 for t0, _ in preds]))
        a = np.average(acts, axis=0, weights=ws)
        bi.tick(np.clip(a[0:6], sim.ik.lo, sim.ik.hi), float(np.clip(a[6], 0, 1)),
                np.clip(a[7:13], sim.ikl.lo, sim.ikl.hi), float(np.clip(a[13], 0, 1)))
        zmax = max(zmax, T.cube_pos(sim)[2])
        if on_obs is not None:
            on_obs(t)
    return T.outcome(sim, zmax > z0 + 0.03)
