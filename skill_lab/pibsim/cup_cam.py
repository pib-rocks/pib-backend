"""Cup to coaster through the simulated OAK-D Lite, with pib advanced at its worst-case servo flaws.

What changes against the original cup skill (pibsim.skills): the coaster moves (10 x 10 cm area), so the robot has to
see it; the network never gets the simulator's cup or coaster position, only the head camera's estimates (pibsim.oak:
spatial-location results, 160 ms late, 10 fps) of the cup, the coaster and the marker on the back of the right hand;
and the scripted teacher corrects the hand before it closes and before it lets go (worst-case offsets put the hand
1-3 cm off): the privileged teacher from the true grasp site, the camera-only script from the camera's view of the
hand marker. Gravity feed-forward (CAD masses, the known worst-case stiffness) for both scripts.

Observation per tick (25): arm joints as read (6), hand command (1), cup estimate (3, the axis: pushed back one
nominal radius from the visible wall), its age (1), valid (1), coaster estimate (3, snapshot before the skill), and
for each of the right hand's two markers (back of the hand; palm side seen in the side grasp) estimate (3), age (1),
valid (1). The network gets 8 of these, 0.1 s apart, and outputs the next
10 commands (arm targets relative to the joints as read, hand absolute)."""
import math
import os

import numpy as np

from . import skills as K
from .oak import OakDLite
from .robot import yaw_normal
from .scene import TABLE_Z, build_scene

OBS_CUP = 25
MARKERS = ["marker_r", "marker_rs"]     # back of the right hand, and the palm side the camera sees in the side grasp
ACT_CUP = 7
HIST_N, HIST_STRIDE = 8, 5
CUP_R_NOMINAL = 0.033
COASTER_REGION = (np.array([-0.25, -0.40]), np.array([-0.17, -0.32]))   # reachable with the cup in hand (y >= -0.42)
MIN_CUP_COASTER = 0.10                 # the coaster is drawn again while it lies closer than this to the cup
RADII = [0.028, 0.033, 0.038]
HEAD_TURN, HEAD_TILT = math.radians(25.0), math.radians(40.0)
PICK_NEAR = float(os.environ.get("CUP_PICK_NEAR", "0.015"))   # second correction this far before the grasp (0: off)
CUP_S = 18.0                      # policy time budget (the teacher takes up to ~16 s with its corrections)


def build_cup_scene(name, r=0.033, mass=0.08, friction=1.2, visual=False):
    """The cup scene with the coaster as a (static) body, so the camera can target it and its spot can change."""
    import os
    path = build_scene(name=name, cup=True, place_marker=None, cup_r=r, cup_mass=mass, cup_friction=friction, visual=visual)
    xml = open(path).read()
    coaster = (f'    <body name="coaster" pos="-0.20 -0.39 {TABLE_Z + 0.001}"><geom name="coaster" type="cylinder" '
               f'size="0.045 0.001" material="coaster" contype="0" conaffinity="0"/></body>\n')
    xml = xml.replace("  </worldbody>", coaster + "  </worldbody>", 1)
    open(path, "w").write(xml)
    return path


def sample_coaster(rng, cup_xy):
    while True:
        xy = rng.uniform(*COASTER_REGION)
        if np.linalg.norm(xy - np.asarray(cup_xy)) >= MIN_CUP_COASTER:
            return xy


def set_coaster(sim, xy):
    import mujoco
    b = sim.m.body("coaster").id
    sim.m.body_pos[b][:2] = xy
    mujoco.mj_forward(sim.m, sim.d)


def coaster_pos(sim):
    return sim.d.xpos[sim.m.body("coaster").id].copy()


def attach_camera(sim, rng, params=None):
    cam = OakDLite(sim, rng, params, targets=["cup", "coaster"] + MARKERS, turn=HEAD_TURN, tilt=HEAD_TILT)
    cam.aim_head()
    prev = sim.on_tick

    def on_tick():
        cam.step()
        if prev is not None:
            prev()
    sim.on_tick = on_tick
    sim.cam = cam
    cam.watch = ["cup"] + MARKERS
    return cam


def cup_axis_estimate(cam, est):
    """The camera measures the cup's visible wall; the axis is one radius further along the (horizontal) ray."""
    pb, _ = cam.believed
    ray = np.asarray(est, float) - pb
    ray[2] = 0.0
    n = np.linalg.norm(ray)
    return np.asarray(est, float) + (CUP_R_NOMINAL * ray / n if n > 1e-6 else 0.0)


def look(cam, frames=5):
    """Snapshot with the arm at rest: cup axis and coaster centre (None if not seen)."""
    got = cam.look(["cup", "coaster"], frames)
    cup = None if got["cup"] is None else cup_axis_estimate(cam, got["cup"])
    return cup, got["coaster"]


def observe(sim, cam, coaster_est):
    from .realism import q_read_noisy
    e, a, v = cam.estimate("cup")
    if v:
        e = cup_axis_estimate(cam, e)
    co = np.zeros(3) if coaster_est is None else np.asarray(coaster_est, float)
    parts = [q_read_noisy(sim), [sim.hand_state], e, [a, v], co]
    for mk in MARKERS:
        em, am, vm = cam.estimate(mk)
        parts += [em, [am, vm]]
    return np.concatenate(parts).astype(np.float32)


def stack_history(seq, t, n=HIST_N, stride=HIST_STRIDE):
    return np.concatenate([seq[max(0, t - k * stride)] for k in range(n)])


# ---------------------------------------------------------------------------------------------------------- teacher
def _correct(sim, target, site_now, n=4, settle=0.2, tol=0.003, corr0=None):
    """Move the grasp site onto target: measure where it really is (site_now), add the remaining error to the
    commanded target, repeat (each step adds up until the servos' deadband is crossed). corr0: the correction
    already in the command (the arm is at target + corr0)."""
    corr = np.zeros(3) if corr0 is None else np.array(corr0, float)
    for _ in range(n):
        sim.hold(settle)
        now = site_now(sim)
        if now is None:
            break
        e = target - now
        if np.linalg.norm(e) < tol:
            break
        corr = corr + e
        sim.move_to(target + corr, 0.25)
    return corr


def _correct_cup(sim, coaster_xy, hand_target, n=4, settle=0.3, tol=0.003):
    """Camera-only script: move the hand until the camera's estimate of the cup axis is over the coaster estimate
    (both from the same camera, so its calibration errors largely cancel)."""
    cam = sim.cam
    corr = np.zeros(3)
    for _ in range(n):
        sim.hold(settle)
        e_cup, age, valid = cam.estimate("cup")
        if not valid or age > 0.3:
            break
        e = np.zeros(3)
        e[:2] = np.asarray(coaster_xy[:2], float) - cup_axis_estimate(cam, e_cup)[:2]
        if np.linalg.norm(e) < tol:
            break
        corr = corr + e
        sim.move_to(hand_target + corr, 0.25)
    return corr


def teacher(sim, cup_xy, place_xy, site_now, speed=1.0, corrections=4, privileged=True):
    """skills.pick_and_place with corrections at the pre-grasp stand-off and above the coaster. cup_xy / place_xy:
    true positions (privileged teacher) or camera estimates (camera-only script); site_now: where the grasp site is
    (true, or from the hand marker)."""
    t = lambda x: x / speed
    cup = np.array([cup_xy[0], cup_xy[1], K.GRASP_Z])
    up = np.array([0.0, 0.0, K.LIFT])
    th_p, ok1 = K.pick_yaw(sim, [cup, cup + up])
    n_p = yaw_normal(th_p)
    sim.move_to(cup - K.APPROACH * n_p + up, t(1.0), yaw=th_p, label="reach")
    sim.move_to(cup - K.APPROACH * n_p, t(0.6))
    corr = _correct(sim, cup - K.APPROACH * n_p, site_now, corrections) if corrections else np.zeros(3)
    if corrections and PICK_NEAR > 0:
        # worst-case servos: the 6.5 cm move in ends 1-2 cm short and low, and the closing fingers then tip a small
        # cup (16 development runs, 2.8 cm cups: 10 of 16 tipped at the grasp); correct again 1.5 cm before the
        # grasp and once more at the grasp (small moves fall into the 0.9 deg deadband), then close
        near = cup - PICK_NEAR * n_p
        sim.move_to(near + corr, t(0.6), label="approach")
        corr = _correct(sim, near, site_now, corrections, corr0=corr)
        sim.move_to(cup + corr, t(0.4))
        corr = _correct(sim, cup, site_now, corrections, corr0=corr)   # the last 1.5 cm ends ~1 cm short as well
        sim.hold(t(0.1))
    else:
        sim.move_to(cup + corr, t(0.8), label="approach")
    sim.hand_to(1.0, t(0.85), label="grasp")
    sim.move_to(cup + corr + up, t(0.8), label="lift")
    # place the cup, not the hand: the cup's offset from the grasp site (rotated to the place yaw), as in skills
    site = sim.m.site("grasp_right").id
    off = sim.cup_pos()[:2] - sim.d.site_xpos[site][:2] if privileged else np.zeros(2)   # script: assume centred
    place = np.array([place_xy[0], place_xy[1], K.GRASP_Z + 0.004])
    th_d, ok2 = K.pick_yaw(sim, [place, place + up])
    for _ in range(2):
        c, s_ = np.cos(th_d - th_p), np.sin(th_d - th_p)
        off_d = np.array([c * off[0] - s_ * off[1], s_ * off[0] + c * off[1]])
        place = np.array([place_xy[0] - off_d[0], place_xy[1] - off_d[1], K.GRASP_Z + 0.004])
        th_d, ok2 = K.pick_yaw(sim, [place, place + up])
    n_d = yaw_normal(th_d)
    sim.move_to(place + up, t(1.2), yaw=th_d, label="carry")
    pre = np.array([0.0, 0.0, 0.015])                 # correct just above the coaster, then set down
    sim.move_to(place + pre, t(0.6))
    if privileged:
        corr2 = _correct(sim, place + pre, site_now, corrections) if corrections else np.zeros(3)
    else:                                             # the script lines up the cup it sees with the coaster it saw
        corr2 = _correct_cup(sim, place_xy, place + pre, corrections) if corrections else np.zeros(3)
    sim.move_to(place + corr2, t(0.4), label="place")
    sim.hand_to(0.0, t(0.5), label="release")
    sim.move_to(place + corr2 - K.APPROACH * n_d, t(0.6), label="retreat")
    sim.move_to(K.READY_POS, t(1.0), yaw=0.0, label="ready")
    return dict(ik_ok=bool(ok1 and ok2), corr_pick_mm=round(float(np.linalg.norm(corr)) * 1000, 1),
                corr_place_mm=round(float(np.linalg.norm(corr2)) * 1000, 1))


def outcome(sim):
    """skills.outcome against the coaster's actual spot."""
    return K.outcome(sim, coaster_pos(sim)[:2])


# ---------------------------------------------------------------------------------------------------------- student
def run_policy(sim, cam, policy, coaster_est, duration=CUP_S, ensemble_k=0.05):
    K_ = policy.K
    n = int(round(duration / sim.dt_ctrl))
    cmd = policy.x_mu.size == policy.hist_n * (OBS_CUP + 6)     # trained with ACT_REL=cmd (train_skill.py)
    seq, preds = [], []
    for t in range(n):
        o = observe(sim, cam, coaster_est)
        seq.append(np.concatenate([o, sim.q_arm]).astype(np.float32) if cmd else o)
        x = stack_history(seq, t, policy.hist_n, policy.hist_stride)
        chunk = policy.predict(x)
        chunk[:, 0:6] += (np.asarray(sim.q_arm, np.float32) if cmd else seq[-1][0:6])
        preds.append((t, chunk))
        preds = [(t0, ch) for (t0, ch) in preds if t - t0 < K_]
        acts = np.array([ch[t - t0] for t0, ch in preds])
        ws = np.exp(-ensemble_k * np.array([t - t0 for t0, _ in preds]))
        a = np.average(acts, axis=0, weights=ws)
        sim._tick(np.clip(a[0:6], sim.ik.lo, sim.ik.hi), float(np.clip(a[6], 0, 1)))
    return outcome(sim)
