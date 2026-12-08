"""Teacher draft: put one Isento stacking mug on top of an identical one (pib advanced, right arm, side power grip).

Request (13 Nov, photos of the mug): "placing it on top of the same exact cup"; demonstration only, no training yet.
Mug (pibsim/drafts/mug_model.py, estimated from the photos): 8.5 cm across, 7.5 cm tall, 330 g, a stacking foot
1.2 cm high and 7.1 cm across that drops inside the other mug's rim (7.5 cm inside); seated, the upper mug's bottom
is 6.3 cm above the lower one's and the stack is 13.8 cm tall.
Physics check of the goal state (tools/check_mug_stack.py, mugs alone, no pib): released with the foot 3 mm above
the rim and no push, the mug seats itself up to 5 mm off centre (8 directions each), up to 5 deg tilted; at 8 mm it
stays perched on the rim. So the release has to be within ~4 mm of the lower mug's axis: the set-down correction
below is not optional.

Builds on: the drinks teachers' side power grip and set-down correction (the glass and the jugs are 6.4 cm across;
this mug is 8.5 cm, the first thing to check), keyframes solved on pib-sdk's model (pibsim.sdk_kin.ik_near) as in the
cube-stacking draft. Draft, not run yet: the two hooks marked HOOK are wired against the code on the laptop.
"""
import math

import numpy as np

from pibsim.pour import play_keyframes
from pibsim.sdk_kin import IKFail, ik_near
from pibsim.skills import Q_READY_R

from . import mug_model as MM

UP = np.array([0.0, 0.0, 1.0])
GRIP_Z = 0.050          # grip height on the moving mug, above its bottom: fingers clear of the lower mug's rim
CLEAR = 0.035           # carry with the moving mug's foot this far above the lower mug's rim
ABOVE_RIM = 0.003       # set-down: foot 3 mm above the rim when the hand opens
CENTRE_TOL = 0.003      # correct the hand until the mug's axis is within 3 mm of the lower mug's axis
SLIP_TOL = 0.006        # the mug may move at most 6 mm in the hand while lifting
STAND_OFF = 0.045       # pre-grasp: open hand this far out from the mug's wall


def solve(sim, pos, axes, q_ref, tol=0.006):
    """Keyframe IK on pib-sdk's model with axis targets, closest to q_ref (as in the cube-stacking draft)."""
    q, err = ik_near(sim, pos, axes, q_ref)
    if err > tol:
        raise IKFail(f"{err * 1000:.0f} mm short of the target")
    return q


def mug_pose(sim, name):
    """Privileged: the mug's true bottom centre and handle heading (the teacher may look; the network may not)."""
    b = sim.m.body(name).id
    R = sim.d.xmat[b].reshape(3, 3)
    return sim.d.xpos[b].copy(), math.atan2(R[1, 0], R[0, 0]), R[:, 2].copy()


def grip_heading(sim, c, handle_yaw):
    """Approach direction (from the hand to the mug's axis): from pib's right side and front, but at least 70 deg
    away from the handle so the palm lands on plain wall. Returns the heading closest to the right pour's grip."""
    home = math.atan2(c[1] - sim.shoulder_r[1], c[0] - sim.shoulder_r[0])     # HOOK: shoulder position on the twin
    best = None
    for d in np.radians(np.arange(-60, 61, 10)):
        h = home + d
        away = abs((h + math.pi - handle_yaw + math.pi) % (2 * math.pi) - math.pi)   # handle vs the gripped side
        if away > math.radians(70) and (best is None or abs(d) < abs(best[1])):
            best = (h, d)
    return None if best is None else best[0]


def side_axes(heading):
    """HOOK: the axis targets of the drinks teachers' side power grip (palm toward the mug's axis, fingers wrapping,
    thumb up), for a palm heading `heading` about the vertical; taken from the right pour's grasp on the laptop."""
    raise NotImplementedError


def teacher(sim, rng, move="mug", base="mug_base"):
    # 1 find both mugs (privileged true poses) and pick the grip side away from the handle
    c, h_yaw, _ = mug_pose(sim, move)
    cb, _, up_b = mug_pose(sim, base)
    head = grip_heading(sim, c, h_yaw)
    if head is None:
        return {"success": False, "reason": "no grip side clear of the handle"}
    n = np.array([math.cos(head), math.sin(head), 0.0])           # from the hand toward the mug's axis
    ax = side_axes(head)
    g = c + GRIP_Z * UP - (MM.R_OUT - 0.004) * n                  # palm 4 mm into the wall: the fingers squeeze
    pre = g - STAND_OFF * n
    try:
        q_pre = solve(sim, pre + 0.03 * UP, ax, sim.q_arm)
        q_in = solve(sim, g, ax, q_pre)
    except IKFail as e:
        return {"success": False, "reason": f"grip unreachable: {e}"}

    # 2 approach from the side, close the power grip
    play_keyframes(sim, [sim.q_arm, q_pre], [1.2], label="approach")
    play_keyframes(sim, [sim.q_arm, q_in], [0.8], label="to the wall")
    sim.hand_to(1.0, 0.9, label="grip")

    # 3 lift straight up and check the hold (the mug's offset in the hand is measured once, as in the sorting teacher)
    site = sim.m.site("grasp_right").id
    off = mug_pose(sim, move)[0] - sim.d.site_xpos[site]
    lift = (MM.H + CLEAR + 0.01) * UP
    q_up = solve(sim, g + lift, ax, q_in)
    play_keyframes(sim, [sim.q_arm, q_up], [1.0], label="lift")
    sim.hold(0.3, label="check hold")
    if np.linalg.norm(mug_pose(sim, move)[0] - sim.d.site_xpos[site] - off) > SLIP_TOL:
        return {"success": False, "reason": "mug slipped in the grip"}

    # 4 carry over the lower mug, keeping the same palm heading (the stack works at any handle angle)
    tgt = cb + (MM.H + CLEAR) * up_b                               # moving mug's bottom, well above the rim
    try:
        q_over = solve(sim, tgt - off, ax, q_up)
    except IKFail as e:
        return {"success": False, "reason": f"place unreachable: {e}"}
    play_keyframes(sim, [sim.q_arm, q_over], [1.4], label="carry")

    # 5 down to 3 mm above the rim, then correct sideways until the axes line up (privileged, as the drinks
    #   teachers' set-down corrections; the servo offsets and sag move the hand by up to a few cm)
    seat = cb + MM.SEAT_DZ * up_b
    hover = seat + (MM.FOOT_H + ABOVE_RIM) * UP
    q = solve(sim, hover - off, ax, sim.q_arm)
    play_keyframes(sim, [sim.q_arm, q], [1.0], label="lower")
    for k in range(4):
        err = (mug_pose(sim, base)[0] - mug_pose(sim, move)[0])[:2]
        if np.linalg.norm(err) < CENTRE_TOL:
            break
        dz = hover[2] - mug_pose(sim, move)[0][2]                    # also hold the height against the sag
        cmd = sim.d.site_xpos[site] + np.array([err[0], err[1], dz])
        q = solve(sim, cmd, ax, sim.q_arm)
        play_keyframes(sim, [sim.q_arm, q], [0.5], label=f"centre {k + 1}")
    sim.hold(0.3, label="steady")

    # 6 open the hand, back the palm out sideways, then up and to the ready pose
    sim.hand_to(0.0, 0.5, label="release")
    out = sim.d.site_xpos[site] - 0.03 * n
    q_out = solve(sim, out, ax, sim.q_arm)
    q_hi = solve(sim, out + 0.06 * UP, ax, q_out)
    play_keyframes(sim, [sim.q_arm, q_out, q_hi], [0.5, 0.5], label="retreat")
    play_keyframes(sim, [sim.q_arm, Q_READY_R], [1.2], label="ready")

    # 7 success: seated (bottom 6.3 cm above the lower mug's, within 2 mm), upright, lower mug not moved, after 2 s
    sim.hold(2.0, label="stack settles")
    p, _, z = mug_pose(sim, move)
    pb, _, zb = mug_pose(sim, base)
    dz, off_xy = float(p[2] - pb[2] - MM.SEAT_DZ), float(np.linalg.norm((p - pb)[:2]))
    ok = abs(dz) < 0.002 and z[2] > math.cos(math.radians(2)) and zb[2] > 0.99 and np.linalg.norm((pb - cb)[:2]) < 0.01
    return {"success": bool(ok), "seat_dz_mm": round(dz * 1000, 1), "centre_mm": round(off_xy * 1000, 1)}
