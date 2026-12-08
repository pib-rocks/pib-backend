"""Scenes described in words: checks, the registry, programs in them, the plan flow, and twin runs."""

import json
import time

import pytest

from conftest import HERE, needs_assets

MUG = {"label": "Mug and coaster", "objects": [{"id": "mug", "label": "white mug", "shape": "cup", "size_cm": [7, 12]}],
       "places": [{"id": "coaster", "label": "blue coaster", "kind": "coaster", "colour": "blue"}]}


def test_a_description_is_checked_registered_and_listed():
    from skill_lab import catalogue, scene_spec as SS
    reg = SS.register(MUG)
    assert reg["id"].startswith("gen_mug_and_coaster_")
    assert SS.register(MUG)["id"] == reg["id"]               # the same description is stored once
    sc = catalogue.scenes()[reg["id"]]
    assert sc["kind"] == "generic" and sc["objects"]["mug"]["grasps"] == ["power"]
    assert {"on_place", "inside", "upside_down", "moved"} <= set(sc["success_tests"])
    assert "cube_table" in catalogue.scenes()                 # the built-in scenes stay
    assert reg["id"] in catalogue.scenes_text() and "Mug and coaster" in catalogue.scenes_text(only=[reg["id"]])


def test_grasps_follow_the_measured_limits():
    from skill_lab import scene_spec as SS
    n = SS.normalize({"label": "Many things", "objects": [
        {"id": "cube", "label": "cube", "shape": "box", "size_cm": [4.5]},
        {"id": "mug", "label": "mug", "shape": "cup", "size_cm": [8, 10]},
        {"id": "wide", "label": "wide cup", "shape": "cup", "size_cm": [9, 11]},
        {"id": "ball", "label": "ball", "shape": "sphere", "size_cm": [5]},
        {"id": "plate", "label": "plate", "shape": "cylinder", "size_cm": [20, 2]}]})
    g = {o["id"]: o["grasps"] for o in n["objects"]}
    assert g == {"cube": ["pinch"], "mug": ["power"], "wide": [], "ball": ["pinch"], "plate": []}


@pytest.mark.parametrize("spec, words", [
    ({"label": "Heavy", "objects": [{"id": "brick", "label": "brick", "shape": "box", "size_cm": [6], "mass_g": 900}]}, "too heavy"),
    ({"label": "Huge", "objects": [{"id": "tub", "label": "tub", "shape": "bowl", "size_cm": [40, 10]}]}, "outside"),
    ({"label": "Bad ref", "objects": [{"id": "box_a", "label": "box a", "shape": "box"}],
      "places": [{"id": "on_b", "label": "on b", "kind": "on_object", "object": "box_b"}]}, "names no object"),
    ({"label": "Not a container", "objects": [{"id": "box_a", "label": "box a", "shape": "box"}],
      "places": [{"id": "in_a", "label": "in a", "kind": "in_object", "object": "box_a"}]}, "not a cup or bowl"),
    ({"label": "Too many pads", "objects": [{"id": "box_a", "label": "box a", "shape": "box"}],
      "places": [{"id": f"p{k}", "label": f"pad {k}", "kind": "pad"} for k in range(4)]}, "room for 3"),
    ({"label": "Crowded", "objects": [{"id": f"o{k}", "label": f"box {k}", "shape": "box", "size_cm": [9, 9, 5]} for k in range(5)]},
     "do not fit"),
    ({"label": "Typo", "objects": [{"id": "A", "label": "box", "shape": "cube"}]}, "objects/0"),
])
def test_impossible_scenes_say_why(spec, words):
    from skill_lab import scene_spec as SS
    probs, _ = SS.check(spec)
    assert probs and any(words in p for p in probs), probs
    with pytest.raises(SS.SceneError):
        SS.register(spec)


def test_layouts_keep_room_between_objects_and_off_the_fixtures():
    import numpy as np
    from skill_lab import scene_spec as SS
    n = SS.normalize({"label": "Three boxes", "objects": [{"id": f"b{k}", "label": f"box {k}", "shape": "box"} for k in range(3)],
                      "places": [{"id": "pad", "label": "pad", "kind": "pad"}]})
    for seed in range(20):
        lay = SS.sample_layout(n, np.random.default_rng(seed))
        pts = [np.array(lay[f"b{k}"]["pos"][:2]) for k in range(3)]
        assert min(np.linalg.norm(pts[i] - pts[j]) for i in range(3) for j in range(i + 1, 3)) >= 0.10
        assert all(np.linalg.norm(p - np.array(n["places"][0]["xy"])) > 0.07 for p in pts)
        assert all(abs(lay[f"b{k}"]["yaw"]) <= SS.YAW_RANGE for k in range(3))


def test_programs_in_a_described_scene_are_checked():
    from skill_lab import catalogue, scene_spec as SS
    sid = SS.register(MUG)["id"]
    prog = json.loads((HERE / "fixtures" / "claude_mock_scene" / "teacher.json").read_text())
    prog["scene"] = sid
    assert catalogue.check_program(prog).ok
    bad = dict(prog, steps=prog["steps"] + [{"block": "push", "object": "mug", "direction_deg": 0}],
               success={"test": "on_place", "object": "mug", "place": "coaster",
                        "also": [{"test": "upright", "object": "mug"}, {"test": "flying", "object": "mug"}]})
    res = catalogue.check_program(bad)
    assert not res.ok and any("flying" in i.message for i in res.issues)
    assert not any(i.step == len(prog["steps"]) + 1 for i in res.issues)     # push without `to` is fine
    cube = dict(prog, scene="cube_table", target={"object": "cube_red", "place": "pad_red"},
                steps=[{"block": "push", "object": "cube_red", "to": "pad_red"}],
                success={"test": "on_place", "object": "cube_red", "place": "pad_red"})
    assert "push" in catalogue.check_program(cube).needs_developer             # no push in the cube scene


@pytest.fixture
def scene_client(lab_env, monkeypatch, tmp_path):
    monkeypatch.setenv("SKILL_LAB_CLAUDE_MOCK", str(HERE / "fixtures" / "claude_mock_scene"))
    monkeypatch.setenv("SKILL_LAB__PATHS__ASSETS_DIR", str(tmp_path / "no-assets"))
    from fastapi.testclient import TestClient
    from skill_lab.config import settings
    settings(reload=True).ensure_dirs()
    from skill_lab import api
    with TestClient(api.app) as c:
        yield c


def test_a_plan_that_describes_its_table(scene_client):
    c = scene_client
    sid = c.post("/skills", json={"ask": "Put the mug on the coaster", "objects": "a white mug, a blue coaster"}).json()["id"]
    t0 = time.time()
    while time.time() - t0 < 20:
        doc = c.get(f"/skills/{sid}").json()
        if doc["status"] in ("plan_ready", "needs_developer", "teacher_failed", "failed", "not_feasible"):
            break
        time.sleep(0.1)
    assert doc["status"] == "plan_ready", doc.get("note")
    assert doc["plan"]["scene"].startswith("gen_mug_and_coaster_") and doc["teacher"]["scene"] == doc["plan"]["scene"]
    info = doc["scene_info"]
    assert info["generated"] and set(info["objects"]) == {"mug"} and info["places"]["coaster"]["kind"] == "coaster"
    assert doc["check"]["ok"] and doc["scene_generated"]["id"] == doc["plan"]["scene"]


def test_a_scene_the_check_rejects_twice_stops_with_the_reason(scene_client, tmp_path, monkeypatch):
    mock = tmp_path / "mock_bad_scene"
    mock.mkdir()
    plan = json.loads((HERE / "fixtures" / "claude_mock_scene" / "plan.json").read_text())
    plan["new_scene"]["objects"][0]["mass_g"] = 2000
    (mock / "plan.json").write_text(json.dumps(plan))
    monkeypatch.setenv("SKILL_LAB_CLAUDE_MOCK", str(mock))
    c = scene_client
    sid = c.post("/skills", json={"ask": "Put the heavy mug on the coaster"}).json()["id"]
    t0 = time.time()
    while time.time() - t0 < 20:
        doc = c.get(f"/skills/{sid}").json()
        if doc["status"] in ("plan_ready", "not_feasible", "failed"):
            break
        time.sleep(0.1)
    assert doc["status"] == "not_feasible" and "too heavy" in doc["note"] and "cannot be built" in doc["note"]


# ---- in the twin ----------------------------------------------------------------------------------------------
def _run(spec, steps, success, seed=330000, target=None):
    from skill_lab import interpreter, scene_spec as SS
    sid = SS.register(spec)["id"]
    prog = {"skill": "described_scene_test", "scene": sid, "target": target or {"object": success["object"], "place": success.get("place")},
            "steps": steps, "success": success}
    return interpreter.run_program(prog, seed, record=False)


PICK_PLACE = lambda o, p: [{"block": "look"}, {"block": "pick", "object": o}, {"block": "carry", "to": p},
                           {"block": "place", "to": p}, {"block": "release"}, {"block": "retreat"}, {"block": "ready"}]


@needs_assets
def test_cup_to_coaster_with_the_side_grip():
    res = _run(MUG, PICK_PLACE("mug", "coaster"), {"test": "on_place", "object": "mug", "place": "coaster"})
    assert res["passed"], res["reason"]
    assert res["steps"][1]["info"]["grasp"] == "power"


@needs_assets
def test_ball_into_a_bowl_and_a_block_on_a_block():
    ball = {"label": "Ball and bowl", "objects": [{"id": "ball", "label": "ball", "shape": "sphere", "size_cm": [5]},
                                                  {"id": "bowl", "label": "bowl", "shape": "bowl", "size_cm": [13, 6], "fixed": True}],
            "places": [{"id": "in_bowl", "label": "in the bowl", "kind": "in_object", "object": "bowl"}]}
    res = _run(ball, PICK_PLACE("ball", "in_bowl"), {"test": "inside", "object": "ball", "place": "in_bowl"})
    assert res["passed"], res["reason"]
    stack = {"label": "Two blocks", "objects": [{"id": "top", "label": "green block", "shape": "box", "size_cm": [4.5]},
                                                {"id": "base", "label": "yellow block", "shape": "box", "size_cm": [6, 6, 4]}],
             "places": [{"id": "on_base", "label": "on the yellow block", "kind": "on_object", "object": "base"}]}
    res = _run(stack, PICK_PLACE("top", "on_base"), {"test": "on_place", "object": "top", "place": "on_base"})
    assert res["passed"], res["reason"]


@needs_assets
def test_push_goes_left_or_right_and_says_when_it_cannot():
    can = {"label": "A can to slide", "objects": [{"id": "can", "label": "can", "shape": "cylinder", "size_cm": [6.6, 11]}]}
    res = _run(can, [{"block": "push", "object": "can", "direction_deg": 0, "distance_cm": 12}, {"block": "ready"}],
               {"test": "moved", "object": "can", "distance_cm": 9}, seed=330001)
    assert res["passed"], res["reason"]
    res = _run(can, [{"block": "push", "object": "can", "direction_deg": -90, "distance_cm": 8}, {"block": "ready"}],
               {"test": "moved", "object": "can", "distance_cm": 6})
    assert not res["passed"] and "cannot push" in res["reason"]


def test_a_plan_without_its_table_gets_one_correction(scene_client, tmp_path, monkeypatch):
    mock = tmp_path / "mock_no_table"
    mock.mkdir()
    plan = json.loads((HERE / "fixtures" / "claude_mock_scene" / "plan.json").read_text())
    plan.pop("new_scene")
    (mock / "plan.json").write_text(json.dumps(plan))
    monkeypatch.setenv("SKILL_LAB_CLAUDE_MOCK", str(mock))
    c = scene_client
    sid = c.post("/skills", json={"ask": "Put the mug on the coaster"}).json()["id"]
    t0 = time.time()
    while time.time() - t0 < 20:
        doc = c.get(f"/skills/{sid}").json()
        if doc["status"] in ("plan_ready", "not_feasible", "failed"):
            break
        time.sleep(0.1)
    assert doc["status"] == "not_feasible" and "neither a listed scene" in doc["note"]
    assert doc["claude"]["plan"]["attempts"] == 2 and doc.get("scene_info") is None


@needs_assets
def test_turn_over_right_after_the_grasp():
    """Claude's flip program grasps and turns without a lift step (seen on the VM, 19 Nov)."""
    bottle = {"label": "A bottle to turn", "objects": [{"id": "bottle", "label": "bottle", "shape": "cylinder", "size_cm": [6, 15]}]}
    res = _run(bottle, [{"block": "look"}, {"block": "reach", "object": "bottle", "grasp": "power"},
                        {"block": "grasp", "object": "bottle"}, {"block": "turn_over"}, {"block": "ready"}],
               {"test": "upside_down", "object": "bottle"})
    assert "KeyError" not in res["reason"], res["reason"]
    assert res["steps"][3]["block"] == "turn_over" and res["steps"][3]["ok"], res["steps"][3]


@needs_assets
def test_a_failed_teacher_test_stays_teacher_failed_and_starts_a_fix_round(scene_client, tmp_path, monkeypatch):
    """0 of N layouts passing is a test result, not a crash: the skill keeps "teacher failed N/M" and the
    bounded Claude fix round starts (here the mock gives up)."""
    monkeypatch.setenv("SKILL_LAB__PATHS__ASSETS_DIR", __import__("os").environ["SKILL_LAB_TEST_ASSETS"])
    mock = tmp_path / "mock_hopeless"
    mock.mkdir()
    plan = json.loads((HERE / "fixtures" / "claude_mock_scene" / "plan.json").read_text())
    teacher = json.loads((HERE / "fixtures" / "claude_mock_scene" / "teacher.json").read_text())
    teacher["success"] = {"test": "lifted", "object": "mug", "height_cm": 40}      # never true after the program
    (mock / "plan.json").write_text(json.dumps(plan))
    (mock / "teacher.json").write_text(json.dumps(teacher))
    (mock / "fix.json").write_text(json.dumps({"diagnosis": "the mug is set down, so it is not lifted: the success "
                                               "test contradicts the program", "changes": [], "give_up": True}))
    monkeypatch.setenv("SKILL_LAB_CLAUDE_MOCK", str(mock))
    from skill_lab.config import settings
    settings(reload=True)
    c = scene_client
    sid = c.post("/skills", json={"ask": "Put the mug on the coaster"}).json()["id"]
    t0 = time.time()
    while time.time() - t0 < 20 and c.get(f"/skills/{sid}").json()["status"] != "plan_ready":
        time.sleep(0.1)
    job = c.post(f"/skills/{sid}/test", params={"layouts": 2}).json()
    while c.get(f"/jobs/{job['id']}").json()["status"] in ("queued", "running"):
        time.sleep(0.5)
    assert c.get(f"/jobs/{job['id']}").json()["status"] == "done"
    t0 = time.time()
    while time.time() - t0 < 20:
        doc = c.get(f"/skills/{sid}").json()
        if doc.get("fix_rounds"):
            break
        time.sleep(0.2)
    assert doc["status"] == "teacher_failed", (doc["status"], doc.get("note"))
    assert doc["teacher_test"]["passed"] == 0 and doc["fix_rounds"][0]["give_up"]


@needs_assets
def test_the_side_grip_carries_a_mug_to_a_coaster_it_used_to_refuse():
    """20 Nov: 267 of 3000 mug demonstrations stopped at "cannot reach above coaster" (20-23 mm short on the
    way over at 11 cm) although the mug could be placed; the carry now picks a yaw that reaches the carry
    height and lets the way over be up to 35 mm short (seed 1000003 of the speed test's mug scene)."""
    from skill_lab import interpreter
    from skill_lab.pipeline import benchmark
    r = interpreter.run_program(benchmark.described_program(), 1000003, record=False)
    r.pop("_twin", None)
    assert r["passed"], r["reason"]


def test_a_point_inside_an_open_container_is_told_from_one_on_its_wall():
    """21 Nov: the camera looks into a bowl from above; the median depth then lies on the bowl's floor (below
    half its height), where the measured offset put the estimate 28-67 mm off."""
    from skill_lab import scene_spec as SS
    n = SS.normalize({"label": "Bowl and box", "objects": [
        {"id": "bowl", "label": "bowl", "shape": "bowl", "size_cm": [13, 6]},
        {"id": "box", "label": "box", "shape": "box", "size_cm": [5, 5, 5]}]})
    bowl, box = n["objects"]
    z = SS.TABLE_Z
    assert SS.inside_hit(bowl, (0.0, 0.0, z + 0.01)) and not SS.inside_hit(bowl, (0.0, 0.0, z + 0.04))
    assert not SS.inside_hit(box, (0.0, 0.0, z + 0.005))         # a box has no inside: its offset stays


@needs_assets
def test_replays_show_where_the_camera_said_the_object_is():
    """The replay carries one pin per object at the estimate the robot was given (held until the next result,
    below the floor before the first), so the Library's twin run shows the camera's error next to the object."""
    import numpy as np
    from skill_lab import interpreter, replay, scene_spec as SS, blocks_generic as BG
    sid = SS.register({"label": "A can", "objects": [{"id": "can", "label": "can", "shape": "cylinder",
                                                       "size_cm": [6.6, 11]}]})["id"]
    tw = interpreter.build_twin(sid, 330002, record=True)
    tw.sim.hold(0.3)                                    # frames before the camera's first result
    BG.look(tw, {"frames": 3})
    tw.cam.watch = "can"
    tw.sim.hold(0.6)
    tw.cam.watch = None
    tw.sim.hold(0.3)                                    # the last results arrive well before the last frame
    rp = replay.build(tw.sim, to_centre=replay.centre_of(tw))
    assert "camera_estimate:can" in rp["bodies"] and rp["meta"]["camera_estimates"] == ["can"]
    assert {s["name"] for s in rp["shapes"] if s["body"] == "camera_estimate:can"} >= {"camera_estimate_stem",
                                                                                       "camera_estimate_head"}
    import base64
    P = np.frombuffer(base64.b64decode(rp["poses"]), "<f4").reshape(rp["frames"], len(rp["bodies"]), 7)
    j, c = rp["bodies"].index("camera_estimate:can"), rp["bodies"].index("can")
    assert P[0, j, 2] < -1.0                                     # nothing measured yet: out of sight
    err = np.linalg.norm(P[-1, j, :2] - P[-1, c, :2])
    assert err < 0.03, err                                       # the last estimate lies next to the can
    assert np.allclose(P[-1, j, :3], BG.centre_estimate(tw, "can", tw.cam.latest["can"][1]), atol=1e-4)


@needs_assets
def test_a_network_keeps_the_camera_rule_it_was_trained_with():
    """A network trained before 21 Nov saw camera points pushed back by the radius or half width; the measured
    offsets would shift its inputs by a few millimetres, so it keeps the old rule (policy.json without
    "camera_centre"); new trainings record the rule they used."""
    import numpy as np
    from skill_lab import interpreter, scene_spec as SS, blocks_generic as BG
    sid = SS.register({"label": "A can", "objects": [{"id": "can", "label": "can", "shape": "cylinder",
                                                       "size_cm": [6.6, 11]}]})["id"]
    tw = interpreter.build_twin(sid, 330003, record=False)
    raw = tw.cam.look(["can"], 3)["can"]
    new = BG.centre_estimate(tw, "can", raw)
    tw.ctx["camera_centre"] = "push"
    old = BG.centre_estimate(tw, "can", raw)
    pb, _ = tw.cam.believed
    ray = raw - pb
    assert np.allclose(old, raw + ray / np.linalg.norm(ray) * 0.033, atol=1e-9)
    assert 0.0005 < np.linalg.norm(new - old) < 0.03


@needs_assets
def test_a_pin_goes_once_its_object_has_been_carried_away():
    """The teacher looks once and then carries the object: its old estimate is hidden once it is more than a
    second old and the object has moved more than 2 cm from where it was measured."""
    import base64
    import numpy as np
    from skill_lab import interpreter, replay, scene_spec as SS, blocks_generic as BG
    sid = SS.register({"label": "A can", "objects": [{"id": "can", "label": "can", "shape": "cylinder",
                                                       "size_cm": [6.6, 11]}]})["id"]
    tw = interpreter.build_twin(sid, 330004, record=True)
    BG.look(tw, {"frames": 3})
    tw.sim.hold(0.5)
    a = tw.sim.qadr["can_free"]
    tw.sim.d.qpos[a] += 0.10                                    # the can is somewhere else now
    tw.sim.hold(1.5)
    rp = replay.build(tw.sim, to_centre=replay.centre_of(tw))
    P = np.frombuffer(base64.b64decode(rp["poses"]), "<f4").reshape(rp["frames"], len(rp["bodies"]), 7)
    j = rp["bodies"].index("camera_estimate:can")
    shown = P[:, j, 2] > -1.0
    assert shown.any() and not shown[-1]


@needs_assets
def test_a_teacher_taking_over_on_the_final_approach_goes_on_from_there():
    """Correction rounds: the teacher takes over where the network got the hand. On the final approach it must go
    on from there (backing off to start again would teach the network to back off where it should grasp); from
    anywhere else it reaches as usual."""
    from skill_lab import interpreter, scene_spec as SS, blocks_generic as BG
    for spec, oid, kind in (({"label": "Mug", "objects": [{"id": "mug", "label": "mug", "shape": "cup", "size_cm": [7, 12]}]},
                             "mug", "in"),
                            ({"label": "Block", "objects": [{"id": "block", "label": "block", "shape": "box", "size_cm": [4.5]}]},
                             "block", "down")):
        sid = SS.register(spec)["id"]
        tw = interpreter.build_twin(sid, 330006, record=False)
        BG.look(tw, {"frames": 3})
        tw.ctx["resume"] = True                        # from the ready pose: not on any approach
        r0 = BG.reach(tw, {"object": oid})
        assert r0["ok"] and "resumed" not in r0["info"], r0
        t = tw.sim.t
        tw.ctx["resume"] = True                        # now on the approach the reach just made
        r1 = BG.reach(tw, {"object": oid})
        assert r1["ok"] and r1["info"].get("resumed") == kind, r1
        assert tw.sim.t - t < (0.7 if kind == "down" else 0.05)
        assert BG.grasp(tw, {"object": oid})["ok"] and BG.lift(tw, {})["ok"]
        assert tw.object_pos(oid)[2] > SS.TABLE_Z + SS.object_spec(tw, oid)["half"][2] + 0.03


def test_the_pinch_starts_at_3cm():
    """22 Nov, cloud: a 2.5 cm block was lifted in none of 24 layouts; 3 cm in 20 of 24 (after the thumb-side
    shift). Narrower objects are for pushing."""
    from skill_lab import scene_spec as SS
    def grasps(cm):
        o = SS.normalize({"label": "t", "objects": [{"id": "b", "label": "block", "shape": "box", "size_cm": [cm]}],
                          "places": []})["objects"][0]
        return o["grasps"]
    assert "pinch" in grasps(3) and "pinch" in grasps(4.5)
    assert "pinch" not in grasps(2.5)
