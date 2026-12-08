"""Placement-free sorting (Mazen, 22 Nov: "the placement of objects should not matter"): the "Foam dice anywhere in
reach" scene draws its pads and dice anywhere in pib's reach every layout; the teacher picks the order of the dice
that keeps pib's arm off the others."""
import math

import numpy as np
import pytest

from conftest import needs_assets


def _anywhere_spec():
    from skill_lab import scene_spec as SS
    from skill_lab.config import settings
    return SS.normalize(next(d for d in settings().scenes["described"] if d["label"] == "Foam dice anywhere in reach"))


def _anywhere_id():
    from skill_lab import catalogue
    return next(k for k, v in catalogue.scenes().items() if v.get("label") == "Foam dice anywhere in reach")


def test_the_anywhere_scene_is_a_reach_table():
    spec = _anywhere_spec()
    assert spec["table"] == "reach"
    assert {p["id"] for p in spec["places"]} == {"pad_pink", "pad_yellow", "pad_green"}
    assert all(p["size"] == pytest.approx(0.09) for p in spec["places"])


def test_poly_gap():
    from skill_lab import scene_spec as SS
    a = SS._rect((0.0, 0.0), 0.05, 0.05, 0.0)
    assert SS.poly_gap(a, SS._rect((0.13, 0.0), 0.05, 0.05, 0.0)) == pytest.approx(0.03)
    assert SS.poly_gap(a, SS._rect((0.09, 0.0), 0.05, 0.05, 0.0)) == 0.0               # overlapping
    turned = SS._rect((0.15, 0.0), 0.05, 0.05, math.pi / 4)                              # corner first
    assert SS.poly_gap(a, turned) == pytest.approx(0.15 - 0.05 - 0.05 * math.sqrt(2), abs=1e-6)


def test_every_anywhere_layout_is_found_with_its_gaps():
    """22 Nov: drawn one by one, 3 pads and 3 dice found room in 0-5 % of tries; drawn together and pushed apart,
    every seed has a layout, every centre in pib's reach, every gap of REACH_GAPS kept."""
    from skill_lab import scene_spec as SS
    spec = _anywhere_spec()
    for seed in range(30):
        places, starts = SS.sample_reach(spec, np.random.default_rng([seed, 1780]))
        assert set(places) == {"pad_pink", "pad_yellow", "pad_green"} and len(starts) == 3
        fps = [("place", SS._rect(xy, 0.045, 0.045, 0.0)) for xy in places.values()]
        for oid, (x, y, yaw) in starts.items():
            assert SS.in_reach((x, y)) and abs(yaw) <= SS.REACH_YAW + 1e-9
            fps.append(("object", SS._rect((x, y), 0.0365, 0.0365, yaw)))
        for xy in places.values():
            assert SS.in_reach(xy)
        for i in range(len(fps)):
            for j in range(i + 1, len(fps)):
                (ka, A), (kb, B) = fps[i], fps[j]
                need = SS.REACH_GAPS["places" if ka == kb == "place" else "objects" if ka == kb == "object" else "mixed"]
                assert SS.poly_gap(A, B) >= need - 1e-3, (seed, i, j)


def test_other_scenes_keep_their_order():
    from skill_lab import interpreter

    class _Tw:
        scene = {"table": "wide"}
    prog = {"steps": [{"block": "look"}, {"block": "pick", "object": "a"}], "scene": "x"}
    assert interpreter.order_for_layout(prog, _Tw()) is prog


def test_run_on_pib_waits_for_the_pads():
    """On the real table the pads move and pib's camera does not find pads yet: the twin only."""
    from skill_lab import api, catalogue
    sid = _anywhere_id()
    sc = catalogue.scenes()[sid]
    assert sc["layout"] == "anywhere" and "anywhere in pib's reach" in sc["randomize"][0]
    off = api.robot_offer({"id": "no-such-skill", "plan": {"scene": sid}})
    assert off["offered"] is False and "pads" in off["reason"]


@needs_assets
def test_anywhere_layouts_move_the_pads_and_the_order_is_stable():
    from skill_lab import interpreter
    from test_dice_table import _sort_program
    sid = _anywhere_id()
    tw = interpreter.build_twin(sid, 700000, record=False)
    m = tw.sim.m
    for pid, xy in tw.info["places"].items():          # the pad geoms stand where the scene says
        assert np.allclose(m.geom_pos[m.geom(pid).id, :2], xy)
        assert next(p for p in tw.scene["places"] if p["id"] == pid)["xy"] == xy
    prog = _sort_program(sid)
    a = interpreter.order_for_layout(prog, tw)
    picks = [st["object"] for st in a["steps"] if st["block"] == "pick"]
    assert sorted(picks) == ["die_green", "die_pink", "die_yellow"]
    assert len(a["steps"]) == len(prog["steps"]) and a["steps"][0]["block"] == "look"
    b = interpreter.order_for_layout(a, tw)            # running it again keeps that order
    assert [st["object"] for st in b["steps"] if st["block"] == "pick"] == picks


@needs_assets
@pytest.mark.parametrize("seed", [700002, 700041])
def test_the_teacher_sorts_dice_anywhere(seed):
    """Cloud, 22 Nov: 35 of 40 random layouts with 6 cm between the pads and dice (9 of 40 in the program's own
    order with 3 cm)."""
    from skill_lab import interpreter
    from test_dice_table import _sort_program
    r = interpreter.run_program(_sort_program(_anywhere_id()), seed, record=False)
    r.pop("_twin")
    assert r["passed"], r["reason"]
