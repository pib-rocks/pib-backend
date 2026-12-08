"""The objects_cam observation: what a network trained in a described scene sees, and the twin side of
recording and running it.

One frame is the cube_cam frame (q_read 6, hand 1, object_est 3, est_age 1, est_valid 1, place_xy 2), so the
ROS skill runner builds it the same way; the object and the place are the ones of the program's current
segment. A segment starts at the step that names a new object (pick the red box ... place it on the red pad,
then pick the blue box ...): the network is told which object and which place, like the cube-sorting
network is told which cube and which pad, and a multi-object skill is that network called once per segment.
"""

from __future__ import annotations

import math

import numpy as np

from . import blocks_generic as BG
from .scenes import Twin


def program_segments(program: dict) -> list[dict]:
    """[{"start_step", "object", "place", "push", "look_before"}] in program order (steps numbered from 1)."""
    segs: list[dict] = []
    cur = None
    steps = program["steps"]
    for i, st in enumerate(steps, start=1):
        oid = st.get("object")
        if isinstance(oid, str) and (cur is None or cur["object"] != oid):
            cur = {"start_step": i, "object": oid, "place": None, "push": None,
                   "look_before": i > 1 and steps[i - 2].get("block") == "look"}
            segs.append(cur)
        if cur is None:
            continue
        if isinstance(st.get("to"), str) and cur["place"] is None:
            cur["place"] = st["to"]
        if st.get("block") == "push" and not st.get("to"):
            cur["push"] = {"direction_deg": float(st.get("direction_deg") or 0.0),
                           "distance_cm": float(st.get("distance_cm") or 10.0)}
    if not segs:
        t = program.get("target") or {}
        segs = [{"start_step": 1, "object": t.get("object"), "place": t.get("place"), "push": None, "look_before": False}]
    for k, sg in enumerate(segs):                 # its demonstrations end at the ready pose (back_at_ready)
        last = segs[k + 1]["start_step"] - 1 if k + 1 < len(segs) else len(steps)
        sg["ends_at_ready"] = bool(steps) and last >= 1 and steps[last - 1].get("block") == "ready"
    return segs


READY_DEG = 6.0   # 3 deg until 22 Nov: the dice network came back only to 3.6-5.4 deg in 9 of its 17 misses


def back_at_ready(tw: Twin):
    """stop(t, command) for run_policy, for a segment whose demonstrations end at the ready pose: its call ends
    once the hand has closed and opened again and the arm is within READY_DEG of the ready pose. A segment's call
    lasts as long as its longest demonstration; a network that finished sooner started reaching again, so the next
    segment began with the arm out and the hand closing (22 Nov, three foam dice: 6 of 100 sorted with the full
    calls, 83 of 100 with 3 deg). A network comes back near the ready pose, not onto it (median 2.7 deg, 90 % under
    4 deg), and one that misses 3 deg turns around there and reaches again: with 6 deg the same network sorted 146
    of 160 new layouts against 134 of 160 with 3 deg (18 better, 6 worse)."""
    from pibsim.skills import Q_READY_R
    st = {"closed": False}

    def stop(t, a) -> bool:
        h = float(tw.sim.hand_state)
        if h > 0.5:
            st["closed"] = True
        if not st["closed"] or h >= 0.05:
            return False
        return float(np.degrees(np.abs(np.asarray(tw.sim.q_arm) - Q_READY_R).max())) < READY_DEG
    return stop


def object_estimate(tw: Twin, oid: str) -> np.ndarray | None:
    """The head camera's centre estimate of an object (the last look, else the latest frame)."""
    est = (tw.ctx.get("look") or {}).get(oid)
    if est is not None:
        return np.asarray(est, float)
    raw, _, valid = tw.cam.estimate(oid)
    return BG.centre_estimate(tw, oid, raw) if valid else None


def segment_place_xy(tw: Twin, seg: dict) -> np.ndarray:
    """Where the network is told the object goes: a fixture's known spot, an object's camera estimate, or
    for a push by distance the point that distance away from where the camera saw the object."""
    if seg.get("place"):
        return BG.place_xy(tw, seg["place"])
    if seg.get("push"):
        est = object_estimate(tw, seg["object"])
        if est is None:
            return np.zeros(2)
        a = math.radians(seg["push"]["direction_deg"])
        return est[:2] + seg["push"]["distance_cm"] / 100 * np.array([math.cos(a), math.sin(a)])
    return np.zeros(2)


def observe(tw: Twin, oid: str, place_xy) -> np.ndarray:
    """objects_cam's frame; in a scene across objects (objects_cam_desc) followed by the object's kind and
    described size (scene_spec.descriptor)."""
    from pibsim.realism import q_read_noisy
    est, age, valid = tw.cam.estimate(oid)
    if valid:
        est = BG.centre_estimate(tw, oid, est)
    parts = [q_read_noisy(tw.sim), [tw.sim.hand_state], est, [age, valid], np.asarray(place_xy, float)]
    if tw.scene and tw.scene.get("descriptor"):
        from . import scene_spec as SS
        parts.append(SS.descriptor(SS.object_spec(tw, oid)))
    return np.concatenate(parts).astype(np.float32)


def grip_for(tw: Twin, oid: str, trained: str | None) -> str | None:
    """The hand schedule for a segment: what its demonstrations used, or in a scene across objects the grasp the
    teacher picks for this layout's object (a box gets the pinch, a can the side grip)."""
    if tw.scene and tw.scene.get("descriptor"):
        g, _ = BG._choose_grasp(tw, oid, None)
        return g or trained
    return trained


def run_policy(tw: Twin, policy, oid: str, place_xy, duration: float, ensemble_k: float = 0.05,
               label: str = "learned policy", stop=None) -> int:
    """The network in charge for `duration` s: history of observations in, chunks of commands out (arm relative
    to the arm as read, hand absolute), temporal ensembling over overlapping chunks (pibsim.sort_cam's loop).
    stop(tick, command): end before carrying out that command (a correction round's takeover). Returns the
    number of ticks the network was in charge."""
    from pibsim import sort_cam as SC
    sim = tw.sim
    K = policy.K
    n = int(round(duration / sim.dt_ctrl))
    seq, preds = [], []
    sim.events.append((sim.t, label))
    for t in range(n):
        seq.append(observe(tw, oid, place_xy))
        x = SC.stack_history(seq, t, policy.hist_n, policy.hist_stride)
        chunk = policy.predict(x)
        chunk[:, :6] += seq[-1][:6]
        preds.append((t, chunk))
        preds = [(t0, ch) for (t0, ch) in preds if t - t0 < K]
        acts = np.array([ch[t - t0] for t0, ch in preds])
        ws = np.exp(-ensemble_k * np.array([t - t0 for t0, _ in preds]))
        a = np.average(acts, axis=0, weights=ws)
        if stop is not None and stop(t, a):
            return t
        sim._tick(np.clip(a[:6], sim.ik.lo, sim.ik.hi), float(np.clip(a[6], 0.0, 1.0)))
    return n
