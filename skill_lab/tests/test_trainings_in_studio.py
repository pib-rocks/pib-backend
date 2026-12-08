"""The existing trainings as Studio scenes, and what training data the Studio builds for any scene."""

import json

import numpy as np
import pytest

from conftest import needs_assets

PROGS = {
    "cup_coaster": {"skill": "cup_to_coaster", "scene": "cup_coaster", "target": {"object": "cup", "place": "coaster"},
                    "steps": [{"block": "cup_to_coaster", "object": "cup"}],
                    "success": {"test": "on_coaster", "object": "cup", "place": "coaster"}},
    "pour_glass": {"skill": "pour_drink", "scene": "pour_glass", "target": {"object": "jug", "place": "in_glass"},
                   "steps": [{"block": "pour", "object": "jug"}], "success": {"test": "poured", "object": "jug"}},
    "jenga_tower": {"skill": "jenga_push", "scene": "jenga_tower", "target": {"object": "tower", "place": None},
                    "steps": [{"block": "jenga_game", "object": "tower"}],
                    "success": {"test": "blocks_out", "object": "tower", "blocks": 1}},
    "hand_over_cube": {"skill": "pass_cube", "scene": "hand_over_cube", "target": {"object": "cube", "place": "handover_point"},
                       "steps": [{"block": "hand_over", "object": "cube"}], "success": {"test": "held_left", "object": "cube"}},
    "drinks_right_pour": {"skill": "right_pour", "scene": "drinks_right_pour", "target": {"object": "jug", "place": "in_glass"},
                          "steps": [{"block": "right_pour", "object": "jug"}], "success": {"test": "poured_right", "object": "jug"}},
    "drinks_left_pour": {"skill": "left_pour", "scene": "drinks_left_pour", "target": {"object": "jug2", "place": "in_glass"},
                         "steps": [{"block": "left_pour", "object": "jug2"}], "success": {"test": "poured_left", "object": "jug2"}},
    "drinks_stir": {"skill": "stir", "scene": "drinks_stir", "target": {"object": "glass", "place": None},
                    "steps": [{"block": "stir", "object": "glass"}], "success": {"test": "stirred", "object": "glass"}},
}
DRINKS_OBS = {"drinks_right_pour": 34, "drinks_left_pour": 34, "drinks_stir": 31}


@pytest.mark.parametrize("scene", sorted(PROGS))
def test_every_existing_training_is_a_trainable_studio_scene(scene):
    from skill_lab import catalogue
    sc = catalogue.scenes()[scene]
    assert sc["builder"] and sc["training"]["wired"] and sc["observation"] in catalogue.observations()
    assert catalogue.check_program(PROGS[scene]).ok, catalogue.check_program(PROGS[scene]).as_dict()
    assert "drinks" in catalogue.scenes() and not catalogue.scenes()["drinks"]["training"]["wired"]


def _episode(folder, seed, obs, act, seg, keep=True):
    np.savez_compressed(folder / f"ep_{seed}.npz", obs=obs, act=act, seg=np.asarray(seg, np.int16))
    with open(folder / "meta_1.jsonl", "a") as fh:
        fh.write(json.dumps({"seed": seed, "keep": keep, "seg_ticks": np.bincount(seg).tolist()}) + "\n")


def test_history_and_targets_stay_inside_a_segment(tmp_path):
    from skill_lab.pipeline.train_pipeline import load_dataset
    T, F = 30, 14
    obs = np.zeros((T, F), np.float32)
    obs[:, 0] = np.arange(T)                     # q_read[0] counts the ticks
    act = np.zeros((T, 7), np.float32)
    act[:, 0] = np.arange(T) + 100               # command = tick + 100
    seg = [0] * 12 + [1] * 18                    # two segments: ticks 0-11 and 12-29
    _episode(tmp_path, 1, obs, act, seg)
    _episode(tmp_path, 2, obs, act, seg)
    recipe = {"network": {"history_frames": 3, "history_stride_ticks": 5, "chunk": 4},
              "training": {"val_every_seed_mod": 1000, "val_seed_rest": 999}}
    Xtr, Ytr, Xva, Yva, info = load_dataset(tmp_path, recipe)
    X = Xtr[:T].reshape(T, 3, F)
    assert list(X[13, :, 0]) == [13, 12, 12]       # tick 13: frames 13, 8 -> 12 (segment start), 3 -> 12
    assert list(X[5, :, 0]) == [5, 0, 0]
    Y = Ytr[:T].reshape(T, 4, 7)
    assert list(Y[10, :, 0]) == [100, 101, 101, 101]   # targets stop at the segment's last tick (11), relative to q_read 10
    assert list(Y[12, :, 0]) == [100, 101, 102, 103]


def test_both_arms_are_relative_for_two_arm_skills(tmp_path):
    from skill_lab.pipeline.train_pipeline import load_dataset
    T = 10
    obs = np.zeros((T, 32), np.float32)
    obs[:, 0], obs[:, 7] = 1.0, 2.0
    act = np.zeros((T, 14), np.float32)
    act[:, 0], act[:, 7] = 1.5, 2.5
    _episode(tmp_path, 1, obs, act, [0] * T)
    _episode(tmp_path, 2, obs, act, [0] * T)
    recipe = {"network": {"history_frames": 2, "history_stride_ticks": 5, "chunk": 2},
              "training": {"val_every_seed_mod": 1000, "val_seed_rest": 999}, "relative": [[0, 6, 0], [7, 13, 7]]}
    Xtr, Ytr, *_ = load_dataset(tmp_path, recipe)
    Y = Ytr.reshape(-1, 2, 14)
    assert np.allclose(Y[:, :, 0], 0.5) and np.allclose(Y[:, :, 7], 0.5)


def test_segments_of_a_program():
    from skill_lab.objects_cam import program_segments
    prog = {"target": {"object": "red", "place": "pad_red"}, "steps": [
        {"block": "look"}, {"block": "pick", "object": "red"}, {"block": "carry", "to": "pad_red"},
        {"block": "place", "to": "pad_red"}, {"block": "release"}, {"block": "pick", "object": "blue"},
        {"block": "carry", "to": "pad_blue"}, {"block": "place", "to": "pad_blue"}, {"block": "release"},
        {"block": "push", "object": "can", "direction_deg": 180, "distance_cm": 8}, {"block": "ready"}]}
    segs = program_segments(prog)
    assert [(s["object"], s["place"], s["start_step"], s["look_before"]) for s in segs] == \
        [("red", "pad_red", 2, True), ("blue", "pad_blue", 6, False), ("can", None, 10, False)]
    assert segs[2]["push"] == {"direction_deg": 180.0, "distance_cm": 8.0}


@needs_assets
@pytest.mark.parametrize("scene", ["cup_coaster", "hand_over_cube"])
def test_existing_teachers_run_in_the_studio(scene):
    from skill_lab import interpreter
    res = interpreter.run_program(PROGS[scene], 330001, record=False)
    assert res["passed"], res["reason"]


@needs_assets
@pytest.mark.parametrize("scene", sorted(DRINKS_OBS))
def test_drinks_steps_record_the_working_arm(scene):
    """The left pour's network drives the left arm: its commands are recorded from the two-arm tick."""
    from skill_lab import interpreter, legacy_scenes
    tw = interpreter.build_twin(scene, 2, record=False)
    rec = {"on": True, "obs": [], "act": [], "seg": [], "k": 0}
    legacy_scenes.for_scene(scene).record(tw, rec)
    tw.bi.hold(0.2)                                  # 10 ticks of both arms (the right arm's tick runs inside)
    obs, act = np.array(rec["obs"]), np.array(rec["act"])
    assert obs.shape == (10, DRINKS_OBS[scene]) and act.shape == (10, 7)
    q_cmd = tw.bi.q_l if scene == "drinks_left_pour" else tw.sim.q_arm
    assert np.allclose(act[-1, :6], q_cmd, atol=1e-6)


@needs_assets
def test_a_drinks_network_runs_its_step(tmp_path):
    from test_onnx_export import tiny_npz
    from skill_lab import interpreter, legacy_scenes, onnx_policy
    tiny_npz(tmp_path / "n.npz", in_size=2 * 34)
    onnx_policy.export(tmp_path / "n.npz", tmp_path / "n.onnx")
    pol = onnx_policy.OnnxPolicy(tmp_path / "n.onnx", hist_n=2, hist_stride=5, K=10, act_dim=7)
    tw = interpreter.build_twin("drinks_left_pour", 3, record=False)
    out = legacy_scenes.for_scene("drinks_left_pour").run(tw, pol, 1.0, 0.05)
    assert "success" in out and "beads_glass" in out and "blue_kept" in out


@needs_assets
def test_pour_keeps_its_own_glass_next_to_the_drinks_scenes():
    """pibsim.drinks patches pibsim.pour's glass, beads and pour pose when it is imported (twinenv imports it)."""
    from skill_lab import interpreter
    from pibsim import pour as P
    interpreter.build_twin("drinks_right_pour", 1, record=False)
    assert P.GLASS_R == pytest.approx(0.032) and P.GLASS_H == pytest.approx(0.12)
    tw = interpreter.build_twin("pour_glass", 1, record=False)
    assert P.GLASS_R == pytest.approx(0.045) and P.GLASS_H == pytest.approx(0.085)
    assert tw.info["drink_g"] == tw.info["beads"] * 4


def test_drinks_jugs_must_stay_and_the_stir_goes_over_jug_1():
    """Knocking a jug over fails a drinks step (the laptop's outcome only reported it); the stir reaches the glass
    over jug 1, as the laptop's fix did (the straight reach knocked it over in every run, 6 Nov)."""
    from skill_lab import catalogue
    sc = catalogue.scenes()
    assert not sc["drinks_stir"]["objects"]["jug"].get("fixed") and not sc["drinks_stir"]["objects"]["jug2"].get("fixed")
    assert not sc["drinks_right_pour"]["objects"]["jug2"].get("fixed") and not sc["drinks_left_pour"]["objects"]["jug"].get("fixed")
    assert catalogue.blocks()["stir"]["params"]["over_jug"]["default"] is True


def test_a_correction_episode_trains_on_the_teachers_ticks_only(tmp_path):
    """Correction rounds: the network's part of an episode (teach 0) is history for the teacher's ticks, never a
    sample; episodes from several folders (the demonstrations and this training's rounds) are read together."""
    from skill_lab.pipeline.train_pipeline import load_dataset
    T, F = 20, 14
    obs = np.zeros((T, F), np.float32)
    obs[:, 0] = np.arange(T)
    act = np.zeros((T, 7), np.float32)
    act[:, 0] = np.arange(T) + 100
    corr = tmp_path / "corrections_x_r1"
    corr.mkdir()
    teach = np.array([False] * 8 + [True] * 12)
    np.savez_compressed(corr / "ep_5.npz", obs=obs, act=act, seg=np.zeros(T, np.int16), teach=teach)
    (corr / "meta_1.jsonl").write_text(json.dumps({"seed": 5, "keep": True, "seg_ticks": [T], "kind": "correction"}) + "\n")
    _episode(tmp_path, 1, obs, act, [0] * T)
    recipe = {"network": {"history_frames": 3, "history_stride_ticks": 5, "chunk": 4},
              "training": {"val_every_seed_mod": 1000, "val_seed_rest": 999}}
    Xtr, Ytr, Xva, Yva, info = load_dataset([tmp_path, corr], recipe)
    X = np.concatenate([Xtr, Xva]).reshape(-1, 3, F)
    assert len(X) == T + 12 and info["corrections"] == 1
    firsts = sorted(X[:, 0, 0].tolist())
    assert firsts.count(8.0) == 2 and firsts.count(0.0) == 1          # tick 8 from both, tick 0 only from the demo
    assert [8.0, 3.0, 0.0] in X[:, :, 0].tolist()                       # its history reaches into the network's part


@needs_assets
def test_varied_objects_rest_on_the_table_at_their_drawn_size():
    import numpy as np
    from skill_lab import interpreter, scene_spec as SS
    sid = SS.register({"label": "Mug and coaster", "objects": [{"id": "mug", "label": "white mug", "shape": "cup",
                                                                 "size_cm": [7, 12]}],
                       "places": [{"id": "coaster", "label": "blue coaster", "kind": "coaster", "colour": "blue"}]})["id"]
    plain = interpreter.build_twin(sid, 330005, record=False)
    tw = interpreter.build_twin(sid, 330005, record=False, vary={"size": 0.12})
    sxy, sz = tw.info["size_scale"]["mug"]
    assert 0.88 <= sxy <= 1.12 and 0.88 <= sz <= 1.12 and "size_scale" not in plain.info
    o = SS.object_spec(tw, "mug")
    assert np.allclose(o["half"], [0.035 * sxy, 0.035 * sxy, 0.06 * sz], atol=1e-4)
    assert SS.object_spec(plain, "mug")["half"] == [0.035, 0.035, 0.06]          # the scene itself stays as described
    tw.sim.hold(0.5)
    assert abs(tw.object_pos("mug")[2] - (SS.TABLE_Z + o["half"][2])) < 0.002


@needs_assets
def test_a_correction_round_end_to_end(tmp_path):
    """Smoke: demonstrations with varied objects, a network, one correction round (the network runs, the teacher
    takes over), the network trained again; the better of the two networks is the skill's."""
    import json as _json
    from skill_lab import scene_spec as SS
    from skill_lab.config import settings
    from skill_lab.pipeline import train_pipeline as TP
    from skill_lab.store import SkillStore
    sid = SS.register({"label": "A block and a pad", "objects": [{"id": "block", "label": "red block", "shape": "box",
                                                                   "size_cm": [4.5]}],
                       "places": [{"id": "pad", "label": "red pad", "kind": "pad", "colour": "red"}]})["id"]
    store = SkillStore()
    skill_id = store.create("Block on the pad", {"text": "put the block on the pad"}, skill_id="block-on-pad-test")["id"]
    prog = {"skill": "block_on_pad", "scene": sid, "target": {"object": "block", "place": "pad"},
            "steps": [{"block": "look"}, {"block": "pick", "object": "block"}, {"block": "carry", "to": "pad"},
                      {"block": "place", "to": "pad"}, {"block": "release"}, {"block": "retreat"}, {"block": "ready"}],
            "success": {"test": "on_place", "object": "block", "place": "pad"}}
    folder = store.folder(skill_id)
    recipe = settings().train_template("smoke_varied")
    recipe["data"]["layouts"], recipe["corrections"]["layouts"], recipe["tests"]["layouts"] = 6, 3, 2
    store.save_file(skill_id, "teacher", prog)
    store.save_file(skill_id, "train", recipe)
    out = TP.run(tmp_path, {"skill_id": skill_id, "workers": 2, "threads": 1})
    assert out["ok"] and len(out["corrections"]) == 1
    r1 = out["corrections"][0]
    assert r1["layouts"] == 3 and r1["tests"]["layouts"] == 2
    metas = [_json.loads(l) for f in (folder / "data").glob("corrections_*_r1/meta_*.jsonl") for l in open(f)]
    assert len(metas) == 3 and all(m["kind"] == "correction" for m in metas)
    assert any(m["n_teach"] > 0 for m in metas)
    d = store.get(skill_id)
    assert d["results"]["corrections"]["rounds"][0]["round"] == 1


def _block_pad_skill(skill_id):
    from skill_lab import scene_spec as SS
    from skill_lab.store import SkillStore
    sid = SS.register({"label": "A block and a pad", "objects": [{"id": "block", "label": "red block", "shape": "box",
                                                                   "size_cm": [4.5]}],
                       "places": [{"id": "pad", "label": "red pad", "kind": "pad", "colour": "red"}]})["id"]
    store = SkillStore()
    store.create("Block on the pad", {"text": "put the block on the pad"}, skill_id=skill_id)
    prog = {"skill": "block_on_pad", "scene": sid, "target": {"object": "block", "place": "pad"},
            "steps": [{"block": "look"}, {"block": "pick", "object": "block"}, {"block": "carry", "to": "pad"},
                      {"block": "place", "to": "pad"}, {"block": "release"}, {"block": "retreat"}, {"block": "ready"}],
            "success": {"test": "on_place", "object": "block", "place": "pad"}}
    store.save_file(skill_id, "teacher", prog)
    return store


@needs_assets
@pytest.mark.parametrize("pass_rate, steps_run", [(0.0, 1), (1.01, 2)])
def test_training_in_steps_stops_at_the_first_step_that_passes(tmp_path, pass_rate, steps_run):
    from skill_lab.config import settings
    from skill_lab.pipeline import train_pipeline as TP
    store = _block_pad_skill("block-steps-test")
    recipe = settings().train_template("smoke_in_steps")
    recipe["steps"]["pass_rate"] = pass_rate
    store.save_file("block-steps-test", "train", recipe)
    out = TP.run(tmp_path, {"skill_id": "block-steps-test", "workers": 2, "threads": 1})
    assert len(out["steps"]) == steps_run and out["tests"]["layouts"] == recipe["tests"]["layouts"]
    assert out["steps"][0]["layouts"] == 6 and out["steps"][0]["test_layouts"] == 2
    assert bool(out["steps"][-1].get("stopped_here")) == (steps_run == 1)
    doc = store.get("block-steps-test")
    assert doc["results"]["steps"] == out["steps"] and doc["status"] == "done"
    n_demos = sum(1 for _ in (store.folder("block-steps-test") / "data").glob("ep_*.npz"))
    assert n_demos <= (6 if steps_run == 1 else 12)


def test_an_estimate_in_steps_says_how_long_if_it_stops_early():
    from skill_lab import estimates
    from skill_lab.config import settings
    e = estimates.estimate("cube_table", settings().train_template("in_steps"))
    full = estimates.estimate("cube_table", settings().train_template("cube_table"))
    assert e["early_total_min"] < full["total_min"] < e["total_min"] and e["steps"] == [500, 1500, 3000]


MIX_BASE = {"label": "One of several objects to the pad", "objects": [{"id": "obj", "label": "red block", "shape": "box",
                                                                        "size_cm": [4.5], "colour": "red"}],
            "places": [{"id": "pad", "label": "blue pad", "kind": "pad", "colour": "blue"}]}
MIX_VARIANTS = {"obj": [{"label": "grey can", "shape": "cylinder", "size_cm": [6.6, 11], "colour": "grey"},
                        {"label": "orange ball", "shape": "sphere", "size_cm": [5], "colour": "orange"}]}
MIX_PROG = lambda sid: {"skill": "pick_place_any", "scene": sid, "target": {"object": "obj", "place": "pad"},
                        "steps": [{"block": "look"}, {"block": "pick", "object": "obj"}, {"block": "carry", "to": "pad"},
                                  {"block": "place", "to": "pad"}, {"block": "release"}, {"block": "retreat"},
                                  {"block": "ready"}],
                        "success": {"test": "on_place", "object": "obj", "place": "pad"}}


@needs_assets
def test_a_scene_across_objects_draws_one_per_layout_and_tells_the_network_which():
    """Learned building block trial: one network for several objects. Each layout draws the object; the network's
    frame says its kind and described size; the teacher picks the grasp that fits (pinch or side grip)."""
    from skill_lab import catalogue, interpreter, scene_spec as SS
    from skill_lab import objects_cam as OC
    sid = SS.register_mix(MIX_BASE, MIX_VARIANTS)["id"]
    sc = catalogue.scene(sid)
    assert sc["observation"] == "objects_cam_desc" and sc.get("mixed") and len(sc["objects"]["obj"]["variants"]) == 2
    seen, passed = {}, 0
    for seed in range(330010, 330019):
        r = interpreter.run_program(MIX_PROG(sid), seed, record=False)
        tw = r.pop("_twin")
        label = tw.info["variant"]["obj"]
        seen[label] = seen.get(label, 0) + 1
        passed += int(r["passed"])
        f = OC.observe(tw, "obj", [0.0, 0.0])
        assert f.shape == (21,) and f[14:19].sum() == 1.0
        grasp = r["steps"][1]["info"].get("grasp")
        assert grasp == ("power" if label == "grey can" else "pinch"), (label, grasp)
    assert len(seen) == 3, seen
    assert passed >= 7, passed


@needs_assets
def test_a_network_across_objects_reports_each_object(tmp_path):
    from skill_lab import scene_spec as SS
    from skill_lab.config import settings
    from skill_lab.pipeline import train_pipeline as TP
    from skill_lab.store import SkillStore
    sid = SS.register_mix(MIX_BASE, MIX_VARIANTS)["id"]
    store = SkillStore()
    store.create("Any object to the pad", {"text": "put it on the pad"}, skill_id="mix-smoke-test")
    store.save_file("mix-smoke-test", "teacher", MIX_PROG(sid))
    recipe = settings().train_template("smoke")
    recipe["data"]["layouts"], recipe["tests"]["layouts"] = 8, 4
    store.save_file("mix-smoke-test", "train", recipe)
    out = TP.run(tmp_path, {"skill_id": "mix-smoke-test", "workers": 2, "threads": 1})
    assert out["ok"] and sum(v["layouts"] for v in out["tests"]["by_object"].values()) == 4
    pol = [p for p in (store.folder("mix-smoke-test")).glob("policy_*.json")]
    spec = __import__("json").loads(pol[0].read_text())
    assert spec["observation"] == "objects_cam_desc" and spec["input"]["frame_size"] == 21
