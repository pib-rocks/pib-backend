"""22 Nov: the 7.3 cm foam dice (pink, yellow, green, white pips, 15 g) on pib's training table."""

import math

import numpy as np
import pytest

from conftest import needs_assets


def _grasps(**obj):
    from skill_lab import scene_spec as SS
    o = SS.normalize({"label": "t", "objects": [{"id": "o", "label": "thing", **obj}], "places": []})["objects"][0]
    return o["grasps"]


def test_the_wide_pinch_takes_boxes_up_to_8cm_when_no_side_grip_fits():
    assert _grasps(shape="box", size_cm=[7.3]) == ["pinch"]
    assert _grasps(shape="box", size_cm=[8]) == ["pinch"]
    assert _grasps(shape="box", size_cm=[8.5]) == []
    assert _grasps(shape="box", size_cm=[7, 7, 12]) == ["power"]        # tall enough for the side grip: as before
    assert _grasps(shape="cylinder", size_cm=[7.3, 5]) == []            # tested on boxes only
    assert _grasps(shape="box", size_cm=[4.5]) == ["pinch"]


def _dice_spec():
    from skill_lab.config import settings
    return next(d for d in settings().scenes["described"] if d["label"] == "Foam dice table")


def test_the_dice_table_has_its_own_layout():
    from skill_lab import scene_spec as SS
    n = SS.normalize(_dice_spec())
    assert n["table"] == "wide"
    assert [p["xy"] for p in n["places"]] == [list(xy) for xy in SS.WIDE_SPOTS[3]]
    assert all(abs(p["size"] - 0.09) < 1e-9 for p in n["places"])
    assert all(o["pattern"] == "dice" and o["grasps"] == ["pinch"] for o in n["objects"])
    (x0, y0), (x1, y1) = SS.WIDE_AREA
    for seed in range(60):
        lay = SS.sample_layout(n, np.random.default_rng(seed))
        pts = [np.array(lay[o["id"]]["pos"][:2]) for o in n["objects"]]
        for p in pts:
            assert x0 <= p[0] <= x1 and y0 <= p[1] <= y1
            assert not (p[0] < SS.WIDE_CORNER[0] and p[1] < SS.WIDE_CORNER[1])
            for pad in n["places"]:
                dx = max(abs(p[0] - pad["xy"][0]) - pad["size"] / 2, 0.0)
                dy = max(abs(p[1] - pad["xy"][1]) - pad["size"] / 2, 0.0)
                assert math.hypot(dx, dy) >= SS.footprint(n["objects"][0]) + SS.WIDE_GAP - 1e-9
        for i in range(3):
            for j in range(i + 1, 3):
                assert np.linalg.norm(pts[i] - pts[j]) >= 0.138 - 1e-9


def test_scenes_with_cube_sized_objects_keep_their_layouts():
    """The same draws as before the dice (22 Nov): seeds keep meaning the same layouts."""
    from skill_lab import scene_spec as SS
    spec = {"label": "Three blocks",
            "objects": [{"id": f"b{k}", "label": f"block {k}", "shape": "box", "size_cm": [4.5], "colour": c}
                        for k, c in enumerate(["red", "green", "blue"])],
            "places": [{"id": f"p{k}", "label": f"pad {k}", "kind": "pad", "colour": c}
                       for k, c in enumerate(["red", "green", "blue"])]}
    n = SS.normalize(spec)
    assert "table" not in n and [p["xy"] for p in n["places"]] == [[-0.24, -0.412], [-0.172, -0.322], [-0.218, -0.232]]
    lay = SS.sample_layout(n, np.random.default_rng(0))
    got = {k: [round(v["pos"][0], 6), round(v["pos"][1], 6), round(v["yaw"], 6)] for k, v in lay.items()}
    assert got == {"b0": [-0.325028, -0.334233, -0.034377], "b1": [-0.428615, -0.267468, 0.136343],
                   "b2": [-0.41998, -0.388077, 0.059362]}


def test_dice_pips_are_drawn_not_felt():
    import mujoco
    from skill_lab import scene_spec as SS
    o = SS.normalize(_dice_spec())["objects"][0]
    xml = SS._object_xml(o, [0, 0, 0.1], [1, 0, 0, 0])
    assert xml.count("_pip") == 21                      # 1 + 2 + ... + 6
    m = mujoco.MjModel.from_xml_string(f"<mujoco><worldbody>{xml}</worldbody></mujoco>")
    b = m.body(o["id"]).id
    assert m.body_geomnum[b] == 22 and m.body_geomadr[b] == m.geom(o["id"]).id    # the box first: the camera's size
    assert abs(m.body_mass[b] - o["mass_kg"]) < 1e-6                              # the pips weigh nothing
    pips = [g for g in range(m.ngeom) if m.geom(g).name.startswith(o["id"] + "_pip")]
    assert all(m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0 for g in pips)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    half = o["half"][0]
    for g in pips:                                       # each pip lies on a face, just proud of it
        p = d.geom_xpos[g] - d.xpos[b]
        assert abs(np.max(np.abs(p)) - half) < 0.001


def test_claude_is_offered_the_dice_table_not_the_cube_table():
    from skill_lab import catalogue
    sc = catalogue.scenes()
    dice = [k for k, v in sc.items() if v.get("label") == "Foam dice table"]
    assert len(dice) == 1 and sc[dice[0]]["source"] == "builtin"
    assert set(sc[dice[0]]["objects"]) == {"die_pink", "die_yellow", "die_green"}
    text = catalogue.scenes_text()
    assert dice[0] in text and "dice pips" in text and "- cube_table [" not in text
    assert "cube_table" in sc                            # the cube networks and their skills still run


def _sort_program(sid):
    steps = [{"block": "look"}]
    for c in ("green", "yellow", "pink"):
        steps += [{"block": "pick", "object": f"die_{c}", "grasp": "auto"}, {"block": "carry", "to": f"pad_{c}"},
                  {"block": "place", "to": f"pad_{c}"}, {"block": "release"}, {"block": "retreat"}, {"block": "ready"}]
    return {"skill": "sort_dice", "scene": sid, "target": {"object": "die_green", "place": "pad_green"}, "steps": steps,
            "success": {"test": "on_place", "object": "die_green", "place": "pad_green",
                        "also": [{"test": "on_place", "object": f"die_{c}", "place": f"pad_{c}"} for c in ("yellow", "pink")]}}


@needs_assets
@pytest.mark.parametrize("seed", [0, 2])
def test_the_teacher_sorts_the_dice(seed):
    """Cloud, 22 Nov: 74 of 80 layouts (the misses are picks at the area's edge)."""
    from skill_lab import catalogue, interpreter
    sid = next(k for k, v in catalogue.scenes().items() if v.get("label") == "Foam dice table")
    r = interpreter.run_program(_sort_program(sid), seed, record=False)
    r.pop("_twin")
    assert r["passed"], r["reason"]


def test_every_dice_layout_is_found():
    """22 Nov: 8 of 1800 seeds found no layout in 200 tries and the first (1000043) stopped the trial training; with
    more tries every seed has one, and the seeds that had one keep it."""
    from skill_lab import scene_spec as SS
    n = SS.normalize(_dice_spec())
    for seed in (1000043, 1000494, 1000554, 1000800, 1000912, 1000981, 1001227, 1001498):
        lay = SS.sample_layout(n, np.random.default_rng(seed))
        assert len(lay) == 3
    lay = SS.sample_layout(n, np.random.default_rng(1000000))     # found before the change (939fc6d): the same layout
    got = {k: [round(v["pos"][0], 6), round(v["pos"][1], 6), round(v["yaw"], 6)] for k, v in lay.items()}
    assert got == {"die_pink": [-0.330043, -0.270972, -0.162836], "die_yellow": [-0.449828, -0.20071, 0.166892], "die_green": [-0.418624, -0.378882, -0.180617]}


def test_a_layout_that_cannot_be_built_is_skipped_not_fatal(tmp_path, monkeypatch):
    from skill_lab import interpreter, scene_spec as SS
    from skill_lab.pipeline import train_pipeline as TP

    def boom(*a, **k):
        raise SS.SceneError("the objects do not fit side by side")
    monkeypatch.setattr(interpreter, "build_twin", boom)
    monkeypatch.setattr(TP, "_W", {"program": {"scene": "x", "target": {"object": "o"}},
                                   "recipe": {"data": {"dart_fraction": 0.5}}, "out": str(tmp_path)})
    meta = TP._demo(7)
    assert meta["keep"] is False and meta["seed"] == 7 and "not built" in meta["reason"]
    assert (tmp_path / next(p.name for p in tmp_path.glob("meta_*.jsonl"))).read_text().count('"seed": 7') == 1


def test_segments_that_end_at_ready_end_back_there():
    """22 Nov: the dice network sorted 6 of 100 with full-length calls (finished early, then reached again) and 28
    of 30 of the same layouts when each call ended back at the ready pose with the hand open after a grasp."""
    from types import SimpleNamespace
    from pibsim.skills import Q_READY_R
    from skill_lab import objects_cam as OC
    segs = OC.program_segments(_sort_program("gen_x"))
    assert [s["object"] for s in segs] == ["die_green", "die_yellow", "die_pink"]
    assert all(s["ends_at_ready"] for s in segs)
    prog = {"steps": [{"block": "look"}, {"block": "pick", "object": "a"}, {"block": "release"}]}
    assert OC.program_segments(prog)[0]["ends_at_ready"] is False
    sim = SimpleNamespace(hand_state=0.0, q_arm=np.array(Q_READY_R, float))
    stop = OC.back_at_ready(SimpleNamespace(sim=sim))
    assert not stop(0, None)                     # at ready before any grasp: a segment's start
    sim.hand_state = 0.9
    assert not stop(1, None)
    sim.hand_state = 0.0
    sim.q_arm = np.array(Q_READY_R, float) + np.radians(8)
    assert not stop(2, None)                     # released, still 8 deg away
    sim.q_arm = np.array(Q_READY_R, float) + np.radians(5)
    assert stop(3, None)                         # 5 deg: back (a network stops 3.6-5.4 deg short, then reaches again)
    assert OC.READY_DEG == 6.0


@needs_assets
def test_replays_draw_the_dice_with_filleted_edges():
    """22 Nov (Mazen): the real foam dice have slightly rounded edges. Replays mark each die's box with a drawn edge
    radius (8 % of the edge, about 6 mm); the twin's box and everything else stay as they were."""
    from skill_lab import catalogue, interpreter, replay, scene_spec as SS
    sid = next(k for k, v in catalogue.scenes().items() if v.get("label") == "Foam dice table")
    tw = interpreter.build_twin(sid, 0, record=True)
    tw.sim.hold(0.2)
    rp = replay.build(tw.sim)
    dice = {s["name"]: s for s in rp["shapes"] if s["name"] in ("die_pink", "die_yellow", "die_green")}
    assert len(dice) == 3
    for s in dice.values():
        assert abs(s["round"] - SS.DICE_ROUND * 2 * min(s["size"])) < 1e-4 and 0.005 < s["round"] < 0.007
    assert not [s for s in rp["shapes"] if "round" in s and s["name"] not in dice]     # pips, pads, table: unchanged
    m = tw.sim.m
    assert all(m.geom_type[m.geom(n).id] == 6 for n in dice)                           # mjGEOM_BOX in the twin


def test_foam_dice_without_a_size_are_the_ones_pib_ships_with():
    """22 Nov (Mazen): "foam dice" with no dimensions are our 7.3 cm, 15 g dice with pips."""
    from skill_lab import scene_spec as SS
    from skill_lab.config import settings

    def obj(**o):
        return SS.normalize({"label": "t", "objects": [{"id": "d", **o}], "places": []})["objects"][0]
    d = obj(label="pink foam die", shape="box", colour="pink")
    assert d["size_cm"] == [7.3] and d["half"] == [0.0365] * 3 and abs(d["mass_kg"] - 0.015) < 1e-9
    assert d["pattern"] == "dice" and d["grasps"] == ["pinch"]
    assert obj(label="two foam dice", shape="box")["size_cm"] == [7.3]
    assert obj(label="foam die", shape="box", size_cm=[5])["size_cm"] == [5.0]               # a size given stays
    assert abs(obj(label="foam die", shape="box", mass_g=40)["mass_kg"] - 0.04) < 1e-9          # so does a mass
    assert obj(label="foam die", shape="box", pattern="plain").get("pattern") is None
    assert obj(label="wooden die", shape="box")["size_cm"] != [7.3]                            # other dice: as before
    assert "pattern dice" in settings().prompt("pib_facts") and "without a size" in settings().prompt("pib_facts")
