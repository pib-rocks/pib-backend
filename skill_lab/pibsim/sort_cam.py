"""Cube sorting through the simulated OAK-D Lite (pibsim.oak).

The planner and the learned skill only see what the camera reports: a 3-D point per cube from the spatial location
calculator, turned into a cube-centre estimate with the known cube size (the point lies on the visible surface, so it
is pushed back along the viewing ray by half an edge). The pads are a fixed, known layout on the table (a fixture).
The scripted teacher used to record demonstrations is privileged (it reads the simulator); the student never is.
"""
import math

import numpy as np

from . import sort as S
from .oak import OakDLite

OBS_CAM = 14          # q_read(6) hand(1) target cube estimate xyz(3) estimate age s(1) valid(1) target pad xy(2)
HIST_N, HIST_STRIDE = 8, 5       # policy input: 8 frames, 0.1 s apart (0.7 s of history)
CENTRE_PUSH = 0.5     # push the surface point back along the ray by this many cube edges


def attach_camera(sim, rng, params=None):
    cam = OakDLite(sim, rng, params, targets=[f"cube_{c}" for c in S.ORDER])
    cam.aim_head()
    prev = sim.on_tick

    def on_tick():
        cam.step()
        if prev is not None:
            prev()
    sim.on_tick = on_tick
    sim.cam = cam
    return cam


def centre_estimate(cam, est):
    pb, _ = cam.believed
    ray = np.asarray(est, float) - pb
    return est + ray / max(1e-9, np.linalg.norm(ray)) * S.EDGE * CENTRE_PUSH


def observe_cam(sim, cam, c, pad):
    est, age, valid = cam.estimate(f"cube_{c}")
    if valid:
        est = centre_estimate(cam, est)
    from .realism import q_read_noisy
    return np.concatenate([q_read_noisy(sim), [sim.hand_state], est, [age, valid], np.asarray(pad, float)]).astype(np.float32)


def stack_history(seq, t, n=HIST_N, stride=HIST_STRIDE):
    """Policy input at tick t of a call: frames t, t-5, ..., t-35 (the first frame repeated before the call start)."""
    idx = [max(0, t - k * stride) for k in range(n)]
    return np.concatenate([seq[i] for i in idx])


def to_ready_blind(sim, lift=0.08):
    """Arm back to the ready pose (out of the camera's view) without privileged information: lift straight up, open
    the hand, joint-space move to the ready pose."""
    from .pour import ik_near
    from .skills import Q_READY_R
    if np.abs(np.asarray(sim.q_arm) - Q_READY_R).max() < 0.03 and sim.hand_state < 0.05:
        return
    p, _ = sim.ik.fk(sim.q_arm, sim.d.qpos.copy())
    q_up, _ = ik_near(sim, p + np.array([0.0, 0.0, lift]), (), sim.q_arm, tries=4)
    sim.events.append((sim.t, "back to ready"))
    h0 = sim.hand_state
    for q_goal, T, h1 in ((q_up, 0.6, h0), (q_up, 0.4, 0.0), (Q_READY_R, 1.4, 0.0)):
        q0 = np.array(sim.q_arm, float)
        n = max(1, int(round(T / sim.dt_ctrl)))
        hs = sim.hand_state
        for i in range(1, n + 1):
            u = i / n
            u = u * u * (3 - 2 * u)
            sim._tick(q0 + u * (np.asarray(q_goal) - q0), hs + (h1 - hs) * i / n)


def look_cubes(sim, cam, frames=5):
    to_ready_blind(sim)
    raw = cam.look([f"cube_{c}" for c in S.ORDER], frames)
    return {c: (None if raw[f"cube_{c}"] is None else centre_estimate(cam, raw[f"cube_{c}"])) for c in S.ORDER}


def on_pad_est(est, c):
    px, py = S.PADS[c]
    return bool(abs(est[0] - px) < S.PAD_HALF and abs(est[1] - py) < S.PAD_HALF and est[2] < S.TABLE_Z + S.EDGE)


def sort_cubes_cam(sim, cam, skill, max_calls=6):
    """Camera-based planner: look (arm out of view), call the skill on the first cube (pads filled from the robot
    outward) that the camera does not see on its pad, repeat. A cube the camera cannot find is skipped."""
    calls, believed = 0, {}
    while True:
        est = look_cubes(sim, cam)
        believed = {c: (est[c] is not None and on_pad_est(est[c], c)) for c in S.ORDER}
        todo = [c for c in S.PAD_ORDER if est[c] is not None and not believed[c]]
        if not todo or calls >= max_calls:
            break
        c = todo[0]
        cam.watch = f"cube_{c}"
        skill(sim, c, S.PADS[c])
        cam.watch = None
        calls += 1
    return {"sorted": sum(S.on_pad(sim, c) for c in S.ORDER), "calls": calls,
            "believed_sorted": int(sum(believed.values()))}


def pick_place_cam(sim, cam, c, pad=None, speed=1.0):
    """The scripted teacher run on camera estimates only (baseline): same motion plan as sort.pick_place_cube, with
    the cube centre from the camera and the cube assumed to sit in the hand where it was grasped (no re-measuring,
    no drop check: both need the simulator's true cube pose)."""
    from .pour import ik_near, play_keyframes
    from .skills import Q_READY_R
    t = lambda x: x / speed
    pad = S.PADS[c] if pad is None else pad
    up, hi = np.array([0.0, 0.0, S.LIFT]), np.array([0.0, 0.0, S.HIGH])
    est, _, valid = cam.estimate(f"cube_{c}")
    if not valid:
        return {"skipped": True}
    cen = centre_estimate(cam, est)
    yaw, _ = S.top_yaw(sim, lambda y: [S.grasp_point(cen, y), S.grasp_point(cen, y) + hi])
    ax = S.tilt_axes(yaw, S.TOP)
    g = S.grasp_point(cen, yaw)
    q_g, _ = ik_near(sim, g, ax, sim.q_arm, tries=8)
    q_up, _ = ik_near(sim, g + up, ax, q_g, tries=1)
    q_hi, _ = ik_near(sim, g + hi, ax, q_up, tries=1)
    play_keyframes(sim, [sim.q_arm, q_hi], [t(1.2)], label="reach")
    sim.yaw = yaw
    play_keyframes(sim, [sim.q_arm, q_up, q_g], [t(0.5), t(0.7)], label="approach")
    sim.hand_to(1.0, t(0.85), label="grasp")
    play_keyframes(sim, [sim.q_arm, q_up, q_hi], [t(0.4), t(0.5)], label="lift")
    off = cen - g                                  # cube centre relative to the grasp site, as planned
    dst = np.array([pad[0], pad[1], S.TABLE_Z + S.EDGE / 2 + 0.006])

    def site_for(y):
        cth, sth = math.cos(y - yaw), math.sin(y - yaw)
        od = np.array([cth * off[0] - sth * off[1], sth * off[0] + cth * off[1], off[2]])
        gp = dst - od
        gp[2] = max(gp[2], S.grasp_point(dst, y)[2] - 0.004)
        return gp

    yaw_p, _ = S.top_yaw(sim, lambda y: [site_for(y), site_for(y) + hi], q_ref=q_hi)
    axp = S.tilt_axes(yaw_p, S.TOP)
    gp = site_for(yaw_p)
    q_phi, _ = ik_near(sim, gp + hi, axp, q_hi, tries=8)
    play_keyframes(sim, [sim.q_arm, q_phi], [t(1.2)], label="carry")
    sim.yaw = yaw_p
    q_pup, _ = ik_near(sim, gp + up, axp, q_phi, tries=1)
    q_pg, _ = ik_near(sim, gp, axp, q_pup, tries=1)
    play_keyframes(sim, [sim.q_arm, q_pup, q_pg], [t(0.4), t(0.6)], label="place")
    sim.hand_to(0.0, t(0.5), label="release")
    play_keyframes(sim, [sim.q_arm, q_pup, q_phi], [t(0.3), t(0.4)], label="retreat")
    play_keyframes(sim, [sim.q_arm, Q_READY_R], [t(1.0)], label="ready")
    sim.yaw = 0.0
    return {"skipped": False}


def run_cam_policy(sim, cam, policy, c, pad, duration=9.0, ensemble_k=0.05, label="learned policy"):
    """Learned pick-and-place from camera estimates: history of observations in, chunk of K actions out (arm targets
    relative to the arm as read, hand command), temporal ensembling over the overlapping chunks."""
    K = policy.K
    n = int(round(duration / sim.dt_ctrl))
    seq, preds = [], []
    sim.events.append((sim.t, label))
    for t in range(n):
        seq.append(observe_cam(sim, cam, c, pad))
        x = stack_history(seq, t, policy.hist_n, policy.hist_stride)
        chunk = policy.predict(x)
        chunk[:, :6] += seq[-1][:6]
        preds.append((t, chunk))
        preds = [(t0, ch) for (t0, ch) in preds if t - t0 < K]
        acts = np.array([ch[t - t0] for t0, ch in preds])
        ws = np.exp(-ensemble_k * np.array([t - t0 for t0, _ in preds]))
        a = np.average(acts, axis=0, weights=ws)
        sim._tick(np.clip(a[:6], sim.ik.lo, sim.ik.hi), float(np.clip(a[6], 0.0, 1.0)))
