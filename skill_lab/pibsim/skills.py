"""Scripted skills (the 'expert' that generates demonstrations): side-grasp pick-and-place of a cup,
plus a wave. Every waypoint is solved with IK; the palm yaw is chosen per cup position so the whole
table patch in front of the right shoulder is reachable."""
import json
import os

import numpy as np

from .robot import LEFT_ARM_MOTORS, RIGHT_ARM_MOTORS, Pib, grasp_axes, yaw_normal
from .scene import TABLE_Z

GRASP_Z = TABLE_Z + 0.075      # grasp height on the 14 cm cup (pinky clears the table, thumb on the wall)
LIFT = 0.08
APPROACH = 0.065               # pre-grasp stand-off along the palm normal
PLACE_XY = np.array([-0.22, -0.37])   # coaster
CUP_REGION = (np.array([-0.44, -0.36]), np.array([-0.30, -0.24]))  # x, y ranges (min, max) for cups
YAWS = np.radians([0, 7.5, -7.5, 15, -15, 22.5, -22.5, 30, -30])

# ready pose: right hand above the table, left arm mirrored through the hardware motor mapping
Q_READY_R = np.array([0.737, 0.148, 0.838, -0.405, -1.472, -0.123])  # hand right-back of the cup area
Q_READY_L = np.array([0.041, -0.426, -1.571, 0.416, 1.571, -0.45])
READY_POS = np.array([-0.46, -0.25, TABLE_Z + 0.135])


def left_rest(sim=None):
    return Q_READY_L


def pick_yaw(sim, points):
    """Smallest palm yaw at which IK reaches all points with the side-grasp orientation."""
    for th in YAWS:
        ok_all = True
        for p in points:
            q, ok, ep, er = sim.ik.solve(np.asarray(p, float), grasp_axes(yaw_normal(th)), restarts=4, iters=150,
                                         qbase=sim.d.qpos.copy())
            if not ok:
                ok_all = False
                break
        if ok_all:
            return th, True
    return 0.0, False


def reset(sim, cup_xy, cup_yaw=0.0, settle=0.4):
    import mujoco
    mujoco.mj_resetData(sim.m, sim.d)
    sim.set_cup(cup_xy, cup_yaw)
    sim.teleport(Q_READY_R, 0.0, Q_READY_L)
    sim.yaw = 0.0
    sim.hold(settle)


def pick_and_place(sim, cup_xy, place_xy=PLACE_XY, speed=1.0):
    t = lambda x: x / speed
    cup = np.array([cup_xy[0], cup_xy[1], GRASP_Z])
    place = np.array([place_xy[0], place_xy[1], GRASP_Z + 0.004])
    up = np.array([0.0, 0.0, LIFT])
    th_p, ok1 = pick_yaw(sim, [cup, cup + up])
    n_p = yaw_normal(th_p)
    e = [sim.move_to(cup - APPROACH * n_p + up, t(1.0), yaw=th_p, label="reach")]
    e.append(sim.move_to(cup - APPROACH * n_p, t(0.6)))
    e.append(sim.move_to(cup, t(0.8), label="approach"))
    # close over 0.85 s with no stationary hold afterwards: a hold makes "hand closed at the cup" mean
    # "don't move" in the demonstrations, and a cloned policy then freezes there (seen in eval v1)
    sim.hand_to(1.0, t(0.85), label="grasp")
    e.append(sim.move_to(cup + up, t(0.8), label="lift"))
    # place the cup, not the hand: the thumb shifts the cup in the hand by up to 2 cm, so take the cup's offset
    # from the grasp site (rotated with the palm yaw at the coaster) out of the place target
    site = sim.m.site("grasp_right").id
    off = sim.cup_pos()[:2] - sim.d.site_xpos[site][:2]
    th_d, ok2 = pick_yaw(sim, [place, place + up])
    for _ in range(2):
        c, s_ = np.cos(th_d - th_p), np.sin(th_d - th_p)
        off_d = np.array([c * off[0] - s_ * off[1], s_ * off[0] + c * off[1]])
        place = np.array([place_xy[0] - off_d[0], place_xy[1] - off_d[1], GRASP_Z + 0.004])
        th_d, ok2 = pick_yaw(sim, [place, place + up])
    n_d = yaw_normal(th_d)
    e.append(sim.move_to(place + up, t(1.2), yaw=th_d, label="carry"))
    e.append(sim.move_to(place, t(0.8), label="place"))
    sim.hand_to(0.0, t(0.5), label="release")
    e.append(sim.move_to(place - APPROACH * n_d, t(0.6), label="retreat"))
    e.append(sim.move_to(READY_POS, t(1.0), yaw=0.0, label="ready"))
    return {"ik_worst": max(e), "yaw_pick_deg": float(np.degrees(th_p)), "yaw_place_deg": float(np.degrees(th_d)),
            "ik_ok": bool(ok1 and ok2)}


def outcome(sim, place_xy=PLACE_XY):
    cb = sim.m.body("cup").id
    p = sim.d.xpos[cb]
    upright = sim.d.xmat[cb].reshape(3, 3)[2, 2]
    err = float(np.linalg.norm(p[:2] - np.asarray(place_xy)))
    half_h = sim.m.geom_size[sim.m.geom("cup_col").id][1]
    on_table = abs(p[2] - (TABLE_Z + half_h)) < 0.01
    return {"place_err_m": err, "upright": float(upright), "success": bool(err < 0.03 and upright > 0.97 and on_table)}


def wave(sim, cycles=3):
    """Wave hello with the left hand (motor-space keyframes)."""
    up_pose = np.array([1.2, -0.9, -1.2, 0.6, 1.2, 0.0])
    for k in range(cycles):
        sim.set_arm_ctrl(up_pose + np.array([0, 0, 0, 0.35, 0, 0]), "left")
        sim.hold(0.45)
        sim.set_arm_ctrl(up_pose - np.array([0, 0, 0, 0.35, 0, 0]), "left")
        sim.hold(0.45)
