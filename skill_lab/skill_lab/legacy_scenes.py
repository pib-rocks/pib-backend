"""The trainings that already existed on the laptop, as Studio scenes: pass the cube, cup to coaster, pour, Jenga,
and the drinks chain's three steps (right pour, left pour, stir: three networks, three scenes).

Each one keeps its own scene, scripted teacher, network input and test from pibsim (transfer_cam, cup_cam,
pour_cam, jenga_cam): the Studio runs the teacher as one block, records what that network saw tick by tick,
trains with the same recipe as every other skill and tests the network the way its laptop evaluation did.

The episode setups follow the laptop generators: tools/gen_transfer_cam.py is in pibsim_tools (same draws, same
order); gen_cup_cam, gen_pour_cam and gen_jenga_cam were not copied into the repository, so their setups are
rebuilt here from the modules (scene, the measured servo flaws, camera, look) and their draws differ.
"""

from __future__ import annotations

import os

import numpy as np

from .scenes import Twin, _scene_file

LEGACY_SEEDS = {"cup_coaster": 7_100_000, "pour_glass": 7_200_000, "jenga_tower": 7_300_000}


def _ok(**info) -> dict:
    return {"ok": True, "reason": "", "info": info}


def _fail(reason: str, **info) -> dict:
    return {"ok": False, "reason": reason, "info": info}


def _true_site(sim):
    return sim.d.site_xpos[sim.m.site("grasp_right").id].copy()


# ==== pass the cube (two hands) ==================================================================================
class HandOver:
    """pibsim.transfer / transfer_cam, as tools/gen_transfer_cam.py records it."""
    relative = [[0, 6, 0], [7, 13, 7]]          # right arm, left arm commands relative to their joints as read

    def dart(self, tw: Twin, sd: float, decay: float) -> None:
        st_r, st_l = np.zeros(6), np.zeros(6)

        def ou_r():
            st_r[:] = decay * st_r + tw.rng.normal(0, sd, 6)
            return st_r.copy()

        def ou_l():
            st_l[:] = decay * st_l + tw.rng.normal(0, sd, 6)
            return st_l.copy()
        tw.sim.action_noise, tw.bi.action_noise_l = ou_r, ou_l

    def record(self, tw: Twin, rec: dict) -> None:
        from pibsim import transfer_cam as TC
        inner = tw.bi.tick

        def tick(q_r, h_r, q_l, h_l):
            if rec["on"]:
                rec["obs"].append(TC.observe(tw.sim, tw.bi, tw.cam))
                rec["act"].append(np.concatenate([q_r, [h_r], q_l, [h_l]]).astype(np.float32))
                rec["seg"].append(0)
            inner(q_r, h_r, q_l, h_l)
        tw.bi.tick = tick

    def run(self, tw: Twin, policy, seconds: float, ensemble_k: float) -> dict:
        from pibsim import transfer_cam as TC
        out = TC.run_policy(tw.sim, tw.bi, tw.cam, policy, duration=seconds, ensemble_k=ensemble_k)
        tw.ctx["outcome"] = {k: v for k, v in out.items() if isinstance(v, (bool, int, float))}
        return tw.ctx["outcome"]


# ==== cup to coaster (camera, corrections) =========================================================================
class CupCoaster:
    relative = [[0, 6, 0]]

    @staticmethod
    def build(seed: int, record: bool = True) -> Twin:
        """A cup of one of three sizes somewhere in the cup area, a coaster that moves (10 x 10 cm), the measured
        servo flaws, the head camera turned toward the cup; look before the skill (cup and coaster estimates)."""
        import mujoco
        from pibsim import cup_cam as CC
        from pibsim import realism as R
        from pibsim import skills as K
        from pibsim.robot import Pib
        rng = np.random.default_rng(seed)
        r = float(rng.choice(CC.RADII))
        mass, fr = float(rng.uniform(0.06, 0.12)), float(rng.uniform(0.9, 1.5))
        path = _scene_file(f"cup_coaster_{r:.3f}",
                           lambda: CC.build_cup_scene(f"scene_sl_cup_{int(r * 1000)}_{os.getpid()}.xml", r=r))
        cup_xy = rng.uniform(*K.CUP_REGION)
        cxy = CC.sample_coaster(rng, cup_xy)
        sim = Pib(path)
        g, b = sim.m.geom("cup_col").id, sim.m.body("cup").id
        sim.m.geom_friction[g, 0] = fr
        sim.m.body_inertia[b] *= mass / float(sim.m.body_mass[b])
        sim.m.body_mass[b] = mass
        mujoco.mj_setConst(sim.m, sim.d)
        sim.record = record
        R.apply_measured(sim, rng)
        K.reset(sim, cup_xy, float(rng.uniform(-np.pi, np.pi)))
        CC.set_coaster(sim, cxy)
        cam = CC.attach_camera(sim, rng)
        cup_est, coaster_est = CC.look(cam)
        layout = {"cup": [round(float(v), 4) for v in cup_xy], "coaster": [round(float(v), 4) for v in cxy]}
        tw = Twin("cup_coaster", seed, sim, cam, rng, layout,
                  {"cup_radius_cm": round(r * 100, 1), "cup_mass_g": round(mass * 1000), "friction": round(fr, 2)})
        tw.ctx.update(cup_xy=np.asarray(cup_xy, float), coaster_xy=np.asarray(cxy, float), cup_est=cup_est,
                      coaster_est=coaster_est)
        return tw

    def dart(self, tw: Twin, sd: float, decay: float) -> None:
        _right_dart(tw, sd, decay)

    def record(self, tw: Twin, rec: dict) -> None:
        from pibsim import cup_cam as CC
        _record_right(tw, rec, lambda: CC.observe(tw.sim, tw.cam, tw.ctx["coaster_est"]))

    def run(self, tw: Twin, policy, seconds: float, ensemble_k: float) -> dict:
        from pibsim import cup_cam as CC
        out = CC.run_policy(tw.sim, tw.cam, policy, tw.ctx["coaster_est"], duration=seconds, ensemble_k=ensemble_k)
        tw.ctx["outcome"] = out
        return out


def cup_to_coaster(tw: Twin, step: dict) -> dict:
    """The cup-to-coaster teacher (pibsim.cup_cam.teacher): side grasp with corrections before the grasp and above
    the coaster, from the true cup, coaster and grasp site (privileged)."""
    from pibsim import cup_cam as CC
    sim = tw.sim
    info = CC.teacher(sim, tw.ctx["cup_xy"], CC.coaster_pos(sim)[:2], _true_site, speed=float(step.get("speed") or 1.0),
                      corrections=int(step.get("corrections", 4)), privileged=True)
    out = CC.outcome(sim)
    tw.ctx["outcome"] = out
    return _ok(**info, place_err_mm=round(out["place_err_m"] * 1000, 1), upright=round(out["upright"], 3))


# ==== pour (beads as the drink) =========================================================================================
class PourGlass:
    relative = [[0, 6, 0]]

    @staticmethod
    def build(seed: int, record: bool = True) -> Twin:
        """The jug (4 g beads, 150-240 g of drink) where the cup teacher picks, the glass within +-2 cm of the
        reachable pour spot, the measured servo flaws, the camera; look before the skill."""
        from pibsim import pour as P
        from pibsim import pour_cam as PC
        from pibsim import realism as R
        from pibsim.robot import Pib
        pour_constants(drinks=False)
        rng = np.random.default_rng(seed)
        jug_xy = np.array([-0.37, -0.30]) + rng.uniform(-0.02, 0.02, 2)
        glass_xy = np.asarray(P.GLASS_XY) + rng.uniform(-PC.GLASS_SPREAD, PC.GLASS_SPREAD, 2)
        n_beads = int(rng.integers(36, 61))
        bead_fr = float(rng.uniform(0.2, 0.3))
        path = PC.build_scene(f"scene_sl_pour_{os.getpid()}.xml", tuple(jug_xy), n_beads, tuple(glass_xy), bead_fr)
        sim = Pib(path)
        sim.record = record
        R.apply_measured(sim, rng)
        P.reset_pour(sim, jug_xy)
        cam = PC.attach_camera(sim, rng)
        jug_est, glass_est = PC.look(cam)
        tw = Twin("pour_glass", seed, sim, cam, rng,
                  {"jug": [round(float(v), 4) for v in jug_xy], "glass": [round(float(v), 4) for v in glass_xy]},
                  {"beads": n_beads, "drink_g": round(n_beads * PC.BEAD_MASS * 1000)})
        tw.ctx.update(jug_xy=jug_xy, glass_xy=glass_xy, n_beads=n_beads, jug_est=jug_est, glass_est=glass_est)
        return tw

    def dart(self, tw: Twin, sd: float, decay: float) -> None:
        _right_dart(tw, sd, decay)

    def record(self, tw: Twin, rec: dict) -> None:
        from pibsim import pour_cam as PC
        _record_right(tw, rec, lambda: PC.observe(tw.sim, tw.cam, tw.ctx["glass_est"], tw.ctx["jug_est"]))

    def run(self, tw: Twin, policy, seconds: float, ensemble_k: float) -> dict:
        from pibsim import pour_cam as PC
        PC.run_policy(tw.sim, tw.cam, policy, tw.ctx["glass_est"], tw.ctx["jug_est"], duration=seconds, ensemble_k=ensemble_k)
        out = PC.outcome(tw.sim, tw.ctx["jug_xy"], tw.ctx["n_beads"])
        tw.ctx["outcome"] = out
        return out


def pour(tw: Twin, step: dict) -> dict:
    """The pour teacher (pibsim.pour_cam.teacher): side grasp of the jug, carry to the pour pose by the glass,
    tip to `tilt_deg` until it is empty, put the jug back where it was, from the true poses (privileged)."""
    from pibsim import pour_cam as PC
    sim = tw.sim
    info = PC.teacher(sim, tw.ctx["jug_xy"], tw.ctx["glass_xy"], tw.ctx["jug_xy"], _true_site, privileged=True,
                      speed=float(step.get("speed") or 1.0), tilt_deg=float(step.get("tilt_deg") or 120.0))
    out = PC.outcome(sim, tw.ctx["jug_xy"], tw.ctx["n_beads"])
    tw.ctx["outcome"] = out
    return _ok(**{k: v for k, v in info.items() if isinstance(v, (int, float, bool))},
               beads_glass=out["beads_glass"], beads_spill=out["beads_spill"], jug_back_mm=out["jug_back_mm"])


# ==== Jenga (pointing finger) ==========================================================================================
class JengaTower:
    relative = [[0, 6, 0]]

    @staticmethod
    def build(seed: int, record: bool = True) -> Twin:
        """A 12-level tower (some middle blocks loose) within +-1 cm of the scanned spot, block friction 0.32-0.45,
        the measured servo flaws, the camera on the top block (the draws of gen_jenga_cam.setup before its build)."""
        from pibsim import jenga as J
        from pibsim import jenga_cam as JC
        from pibsim.robot import Pib
        rng = np.random.default_rng(seed)
        fr = float(rng.uniform(0.32, 0.45))
        txy = np.array(J.TOWER_XY) + rng.uniform(-JC.TOWER_SPREAD, JC.TOWER_SPREAD, 2)
        path = J.build_jenga_scene(name=f"scene_sl_jenga_{os.getpid()}.xml", rng=rng, friction=fr, tower_xy=tuple(txy))
        sim = Pib(path)
        sim.record = record
        tower = J.reset_jenga(sim, rng=rng)
        cam = JC.attach_camera(sim, rng)
        tw = Twin("jenga_tower", seed, sim, cam, rng, {"tower": [round(float(v), 4) for v in txy]}, {"friction": round(fr, 3)})
        tw.ctx.update(tower=tower)
        return tw

    def dart(self, tw: Twin, sd: float, decay: float) -> None:
        _right_dart(tw, sd, decay)

    def record(self, tw: Twin, rec: dict) -> None:
        from pibsim import jenga_cam as JC
        _record_right(tw, rec, lambda: JC.observe(tw.sim, tw.cam, *tw.ctx.get("block", (6, 1))))

    def run(self, tw: Twin, policy, seconds: float, ensemble_k: float) -> dict:
        from pibsim import jenga as J
        from pibsim import jenga_cam as JC
        r = J.play_jenga(tw.sim, tw.ctx["tower"],
                         lambda s, tower, k, b: JC.run_push(s, tower, tw.cam, policy, k, b, duration=seconds, ensemble_k=ensemble_k),
                         max_attempts=6)
        out = {"score": r["score"], "standing": r["standing"], "attempts": len(r["attempts"])}
        tw.ctx["outcome"] = out
        return out


def jenga_game(tw: Twin, step: dict) -> dict:
    """The Jenga teacher (pibsim.jenga.play_jenga with push_block): try the candidate blocks in order, push each
    slowly with the pointing finger, leave a stuck one, stop when the tower would fall. Each push is one segment
    of the demonstration (the network is told which block)."""
    from pibsim import jenga as J
    sim, tower = tw.sim, tw.ctx["tower"]
    seg = tw.ctx.setdefault("rec", None)

    def skill(s, tower_, k, b):
        tw.ctx["block"] = (k, b)
        if seg is not None:
            seg["k"] += 1
        return J.push_block(s, tower_, k, b, speed=float(step.get("speed") or 1.0))
    r = J.play_jenga(sim, tower, skill, max_attempts=int(step.get("max_attempts") or 6))
    out = {"score": r["score"], "standing": r["standing"], "attempts": len(r["attempts"])}
    tw.ctx["outcome"] = out
    return _ok(**out)


# ==== the drinks chain (pibsim.drinks: three steps, three networks) ==================================================
class DrinksStage:
    """One step of the drinks chain as its own scene: the table as the earlier steps leave it (set up directly, as
    pibsim.drinks.setup_stage does), both arms with their measured servo flaws, the head camera turned toward the
    step's object and its look before the step. A: right pour (jug 1, blue drink, into the glass); B: left pour (jug 2,
    red drink on top of the blue); C: stir (the full glass, power grip, lift 1.5 cm, three circles, set down).
    The network of each step sees pibsim.drinks.observe (34, 34, 31 values: the working arm's joints first)."""

    SCENES = {"A": "drinks_right_pour", "B": "drinks_left_pour", "C": "drinks_stir"}

    def __init__(self, stage: str):
        self.stage = stage
        self.relative = [[0, 6, 0]]

    def build(self, seed: int, record: bool = True) -> Twin:
        pour_constants(drinks=True)
        from pibsim import drinks as D
        from pibsim import realism as R
        from pibsim.robot import Pib
        st = self.stage
        rng = np.random.default_rng(seed)
        L = D.sample_layout(rng)
        path = _scene_file("drinks", lambda: D.build_scene(f"scene_sl_drinks_{os.getpid()}.xml"))
        sim = Pib(path)
        sim.record = record
        bi = D.make_bimanual(sim)
        R.apply_measured(sim, rng)
        bi.apply_measured_left(rng)
        D.setup_stage(sim, bi, st, L)
        cam = D.attach_camera(sim, rng, st)
        obj_est, glass_est, home_est = D.look(cam, st)
        # what is in the glass when the step starts (B: the blue drink must stay; C: all of it)
        sim.blue0 = D.drink_stats(sim, sim.bead_ids, "jug")[1]
        sim.c0 = D.drink_stats(sim, np.concatenate([sim.bead_ids, sim.red_ids]).astype(int), "jug")[1]
        tracker = D.Tracker(sim) if st == "C" else None
        layout = {k: [round(float(v), 4) for v in L[k]] for k in ("jug1", "jug2", "glass")}
        tw = Twin(self.SCENES[st], seed, sim, cam, rng, layout,
                  {"blue_beads": int(L["n_blue"]), "red_beads": int(L["n_red"]), "bead_friction": round(float(L["friction"]), 3),
                   "in_glass_at_start": int(sim.c0 if st == "C" else sim.blue0)})
        tw.bi = bi
        tw.ctx.update(L=L, obj_est=obj_est, glass_est=glass_est, home_est=home_est, tracker=tracker)
        return tw

    def dart(self, tw: Twin, sd: float, decay: float) -> None:
        if self.stage != "B":
            _right_dart(tw, sd, decay)
            return
        state = np.zeros(6)

        def ou():
            state[:] = decay * state + tw.rng.normal(0, sd, 6)
            return state.copy()
        tw.bi.action_noise_l = ou

    def _frame(self, tw: Twin):
        from pibsim import drinks as D
        return D.observe(tw.sim, tw.bi, tw.cam, self.stage, tw.ctx["glass_est"], tw.ctx["home_est"])

    def record(self, tw: Twin, rec: dict) -> None:
        if self.stage != "B":
            _record_right(tw, rec, lambda: self._frame(tw))
            return
        inner = tw.bi.tick                     # the left pour drives the left arm through the two-arm tick

        def tick(q_r, h_r, q_l, h_l):
            if rec["on"]:
                rec["obs"].append(self._frame(tw))
                rec["act"].append(np.concatenate([q_l, [h_l]]).astype(np.float32))
                rec["seg"].append(max(0, rec["k"]))
            inner(q_r, h_r, q_l, h_l)
        tw.bi.tick = tick

    def run(self, tw: Twin, policy, seconds: float, ensemble_k: float) -> dict:
        from pibsim import drinks as D
        D.run_policy(tw.sim, tw.bi, tw.cam, self.stage, policy, tw.ctx["glass_est"], tw.ctx["home_est"],
                     duration=seconds, ensemble_k=ensemble_k)
        out = D.outcome(tw.sim, self.stage, tw.ctx["L"], tw.ctx.get("tracker"))
        tw.ctx["outcome"] = out
        return out


DRINKS_A, DRINKS_B, DRINKS_C = DrinksStage("A"), DrinksStage("B"), DrinksStage("C")


def _numbers(d: dict) -> dict:
    return {k: v for k, v in (d or {}).items() if isinstance(v, (int, float, bool)) and not isinstance(v, np.ndarray)}


def drinks_right_pour(tw: Twin, step: dict) -> dict:
    """The right pour teacher (pibsim.drinks.teacher_A, pour_cam's teacher at the tumbler): side grasp of jug 1,
    carry it to the pour pose over the glass, tip to 115 deg until empty, put it back where it was, back to rest;
    from the true jug, glass and hand (privileged)."""
    from pibsim import drinks as D
    L = tw.ctx["L"]
    info = D.teacher_A(tw.sim, L["jug1"], L["glass"], L["jug1"], privileged=True)
    out = D.outcome(tw.sim, "A", L)
    tw.ctx["outcome"] = out
    return _ok(**{**_numbers(info), **_numbers(out)})


def drinks_left_pour(tw: Twin, step: dict) -> dict:
    """The left pour teacher (pibsim.drinks.teacher_B, the mirror image with the left hand): side grasp of jug 2 with
    corrections, carry, tip quickly to 80 deg and slowly to 115 over the glass, hold until empty, put it back, rest."""
    from pibsim import drinks as D
    L = tw.ctx["L"]
    info = D.teacher_B(tw.sim, tw.bi, L["jug2"], L["glass"], L["jug2"], privileged=True,
                       corrections=int(step.get("corrections", 4)))
    out = D.outcome(tw.sim, "B", L)
    tw.ctx["outcome"] = out
    return _ok(**{**_numbers(info), **_numbers(out)})


def drinks_stir(tw: Twin, step: dict) -> dict:
    """The stir teacher (pibsim.drinks.teacher_C): power grip on the full glass from its right, 8 cm up, lift it
    1.5 cm, three circles of 2 cm in 3.3 s, set it down, let go, back to rest."""
    from pibsim import drinks as D
    L = tw.ctx["L"]
    before = os.environ.get("DRINKS_C_HIGH")
    # up and over jug 1 on the way to the glass and back (pibsim.drinks SW_HIGH_Z): the straight reach from rest
    # knocked jug 1 over in every teacher and network run (6 Nov; the Studio's "others must stay" check sees it)
    os.environ["DRINKS_C_HIGH"] = "1" if step.get("over_jug", True) else "0"
    try:
        info = D.teacher_C(tw.sim, L["glass"], privileged=True, corrections=int(step.get("corrections", 4)))
    finally:
        if before is None:
            os.environ.pop("DRINKS_C_HIGH", None)
        else:
            os.environ["DRINKS_C_HIGH"] = before
    out = D.outcome(tw.sim, "C", L, tw.ctx.get("tracker"))
    tw.ctx["outcome"] = out
    return _ok(**{**_numbers(info), **_numbers(out)})


# ---- pibsim.pour's constants: pibsim.drinks patches them in place (its tumbler, 2 g beads, its pour pose) when it is
# imported, and twinenv imports it in every twin process. The pour scene needs its own back.
_POUR_KEYS = ("GLASS_R", "GLASS_H", "GLASS_WALL", "BEAD_MASS", "POUR_YAW", "POUR_TILT", "_n", "_reach", "POUR_SITE")
_POUR_ORIG: dict = {}


def _pristine(module_name: str):
    """A fresh copy of a pibsim module, for its own constants."""
    import importlib.util
    import sys
    mod = sys.modules[module_name]
    spec = importlib.util.spec_from_file_location(module_name + "_pristine", mod.__file__)
    copy = importlib.util.module_from_spec(spec)
    copy.__package__ = "pibsim"
    spec.loader.exec_module(copy)
    return copy


def pour_constants(drinks: bool) -> None:
    from pibsim import pour as P
    from pibsim import pour_cam as PC
    if not _POUR_ORIG:
        p0, pc0 = _pristine("pibsim.pour"), _pristine("pibsim.pour_cam")
        _POUR_ORIG.update({("P", k): getattr(p0, k) for k in _POUR_KEYS})
        _POUR_ORIG[("PC", "BEAD_MASS")] = pc0.BEAD_MASS
    if drinks:
        from pibsim import drinks as D
        D.patch_pour()
        return
    for (m, k), v in _POUR_ORIG.items():
        setattr(P if m == "P" else PC, k, v)


# ==== shared pieces ===================================================================================================
def _right_dart(tw: Twin, sd: float, decay: float) -> None:
    state = np.zeros(6)

    def ou():
        state[:] = decay * state + tw.rng.normal(0, sd, 6)
        return state.copy()
    tw.sim.action_noise = ou


def _record_right(tw: Twin, rec: dict, frame) -> None:
    inner = tw.sim._tick

    def tick(q_arm, hand):
        if rec["on"]:
            rec["obs"].append(frame())
            rec["act"].append(np.concatenate([q_arm, [hand]]).astype(np.float32))
            rec["seg"].append(max(0, rec["k"]))
        inner(q_arm, hand)
    tw.sim._tick = tick


LEGACY = {"hand_over_cube": HandOver(), "cup_coaster": CupCoaster(), "pour_glass": PourGlass(), "jenga_tower": JengaTower(),
          "drinks_right_pour": DRINKS_A, "drinks_left_pour": DRINKS_B, "drinks_stir": DRINKS_C}


def for_scene(scene_id: str):
    return LEGACY.get(scene_id)


# ---- success tests (on the outcome the teacher or the network left in tw.ctx) -------------------------------------
def test_on_coaster(tw: Twin, t: dict) -> dict:
    from pibsim import cup_cam as CC
    out = CC.outcome(tw.sim)
    return {"passed": bool(out["success"]), "off_mm": round(out["place_err_m"] * 1000, 1), "upright": round(out["upright"], 3)}


def test_poured(tw: Twin, t: dict) -> dict:
    from pibsim import pour_cam as PC
    out = PC.outcome(tw.sim, tw.ctx["jug_xy"], tw.ctx["n_beads"])
    return {"passed": bool(out["success"]), "in_glass": out["beads_glass"], "of": tw.ctx["n_beads"],
            "spilled": out["beads_spill"], "jug_back_mm": out["jug_back_mm"]}


def test_blocks_out(tw: Twin, t: dict) -> dict:
    out = tw.ctx.get("outcome") or {}
    need = int(t.get("blocks") or 1)
    ok = bool(out.get("standing")) and int(out.get("score", 0)) >= need
    return {"passed": ok, "blocks_out": out.get("score", 0), "standing": out.get("standing")}


def _drinks_test(tw: Twin, stage: str) -> dict:
    from pibsim import drinks as D
    out = D.outcome(tw.sim, stage, tw.ctx["L"], tw.ctx.get("tracker"))
    keys = ("beads_glass", "beads_spill", "jug_back_mm", "jug_up", "glass_up", "blue_kept", "glass_moved_mm",
            "lift_mm", "swirl_mm")
    return {"passed": bool(out["success"]), **{k: out[k] for k in keys if k in out}}


def test_poured_right(tw: Twin, t: dict) -> dict:
    return _drinks_test(tw, "A")


def test_poured_left(tw: Twin, t: dict) -> dict:
    return _drinks_test(tw, "B")


def test_stirred(tw: Twin, t: dict) -> dict:
    return _drinks_test(tw, "C")


TESTS = {"on_coaster": test_on_coaster, "poured": test_poured, "blocks_out": test_blocks_out,
         "poured_right": test_poured_right, "poured_left": test_poured_left, "stirred": test_stirred}
