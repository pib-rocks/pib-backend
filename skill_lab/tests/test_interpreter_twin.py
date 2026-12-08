"""One teacher run in the MuJoCo twin (needs the assets)."""

import json

import pytest

from conftest import MOCK, needs_assets


@needs_assets
def test_teacher_program_runs_in_the_twin():
    from skill_lab import interpreter
    prog = json.loads((MOCK / "teacher.json").read_text())
    res = interpreter.run_program(prog, seed=330001, record=False)
    assert set(res) >= {"passed", "reason", "steps", "success", "others_moved_cm"}
    assert [s["block"] for s in res["steps"]][:2] == ["look", "pick"]
    assert isinstance(res["passed"], bool)


@needs_assets
def test_unknown_block_stops_before_the_twin():
    from skill_lab import interpreter
    prog = json.loads((MOCK / "teacher.json").read_text())
    prog["steps"].insert(0, {"block": "teleport"})
    with pytest.raises(ValueError, match="teleport"):
        interpreter.run_program(prog, seed=330001, record=False)


@needs_assets
def test_twin_model_for_the_viewer(lab_env):
    """One GLB per body from the MuJoCo model; the head carries the display with the eyes texture."""
    import json
    import struct
    from skill_lab import twin_model
    out = twin_model.ensure()
    model = json.loads((out / "model.json").read_text())
    names = {link["name"] for link in model["links"]}
    assert "root" in names and "a81_motor_shaft" in names and model["stats"]["triangles"] > 100_000
    head = (out / "meshes" / "a81_motor_shaft.glb").read_bytes()
    n = struct.unpack("<I", head[12:16])[0]
    gl = json.loads(head[20:20 + n])
    assert gl.get("images") and any(m.get("emissiveTexture") for m in gl["materials"])
    assert twin_model.ensure() == out          # built once, then reused


SMALL_SCENE = {"label": "Preview test", "description": "a block and a pad",
               "objects": [{"id": "blk", "label": "red block", "shape": "box", "size_cm": [4.5], "colour": "red"}],
               "places": [{"id": "pad", "label": "blue pad", "kind": "pad", "colour": "blue"}]}


def _block_to_pad(scene_id: str) -> dict:
    return {"skill": "block_to_pad", "scene": scene_id, "target": {"object": "blk", "place": "pad"},
            "steps": [{"block": "look"}, {"block": "pick", "object": "blk"}, {"block": "carry", "to": "pad"},
                      {"block": "place", "to": "pad"}, {"block": "release"}, {"block": "retreat"}],
            "success": {"test": "on_place", "object": "blk", "place": "pad"}}


def _decode(b64: str, shape) -> "np.ndarray":
    import base64
    import numpy as np
    return np.frombuffer(base64.b64decode(b64), dtype="<f4").reshape(shape)


@needs_assets
def test_a_quick_try_after_the_plan_records_a_replay_and_leaves_the_status(lab_env, tmp_path):
    """22 Nov: the plan card shows the teacher once in the twin, at once. The preview job runs the program on the
    teacher test's first seed, records the replay with both arms' joint angles and the grasp sites (the viewer's
    q, speed and acceleration graphs and distances), and leaves status, notes and the teacher test alone."""
    import gzip, json
    import numpy as np
    from skill_lab import scene_spec as SS
    from skill_lab.pipeline import preview
    from skill_lab.store import SkillStore
    st = SkillStore()
    sid = SS.register(SMALL_SCENE)["id"]
    doc = st.create(name="block to pad", request={"ask": "put the red block on the blue pad"})
    st.save_file(doc["id"], "teacher", _block_to_pad(sid))
    st.update(doc["id"], status="plan_ready", note="the program checks out")
    job = tmp_path / "job"
    job.mkdir()
    out = preview.run(job, {"skill_id": doc["id"]})
    after = st.get(doc["id"])
    assert out["scene_only"] is False and out["passed"] is True
    assert after["status"] == "plan_ready" and after["history"][-1]["note"] == "the program checks out"
    assert after["files"]["preview"] == out["run_id"] and "teacher_test" not in (after.get("files") or {})
    run_dir = lab_env.runs_dir / out["run_id"]
    rep = json.loads((run_dir / "report.json").read_text())
    assert rep["kind"] == "preview" and rep["seed"] == lab_env.get("twin.test_seed0")
    with gzip.open(run_dir / "layout_1.json.gz", "rt") as fh:
        rp = json.load(fh)
    n = rp["frames"]
    assert rp["fps"] == lab_env.get("twin.preview_fps")
    assert rp["joints"]["unit"] == "rad" and len(rp["joints"]["names"]) == 12
    assert rp["joints"]["arms"][:6] == ["right"] * 6
    q = _decode(rp["joints"]["q"], (n, 12))
    assert np.ptp(q[:, :6], axis=0).max() > 0.2          # the right arm moved
    assert np.ptp(q[:, 6:], axis=0).max() < 1e-3         # the left arm did not
    sites = _decode(rp["sites"]["pos"], (n, len(rp["sites"]["names"]), 3))
    assert rp["sites"]["names"][0] == "grasp_right"
    blk = _decode(rp["poses"], (n, len(rp["bodies"]), 7))[:, rp["bodies"].index("blk"), :3]
    assert np.linalg.norm(sites[:, 0] - blk, axis=1).min() < 0.06      # the hand came to the block
    assert rp["meta"]["target"]["object"] == "blk" and rp["meta"]["target"]["place"] == "pad"
    assert rp["meta"]["target"]["place_kind"] == "pad" and len(rp["meta"]["target"]["place_xy"]) == 2
    assert rp["meta"]["labels"] == {"blk": "red block", "pad": "blue pad"}


@needs_assets
def test_a_plan_that_stops_shows_the_described_table(lab_env, tmp_path):
    """Not feasible, on a table Claude described: the box shows that table with pib standing still."""
    import gzip, json
    from skill_lab import scene_spec as SS
    from skill_lab.pipeline import preview
    from skill_lab.store import SkillStore
    st = SkillStore()
    sid = SS.register(SMALL_SCENE)["id"]
    doc = st.create(name="juggle", request={"ask": "juggle the red block"})
    st.update(doc["id"], status="not_feasible", note="Claude: no juggling block")
    job = tmp_path / "job"
    job.mkdir()
    out = preview.run(job, {"skill_id": doc["id"], "scene_only": True, "scene": sid})
    assert out["scene_only"] is True and out["passed"] is None
    assert st.get(doc["id"])["status"] == "not_feasible"
    with gzip.open(lab_env.runs_dir / out["run_id"] / "layout_1.json.gz", "rt") as fh:
        rp = json.load(fh)
    assert rp["meta"]["scene_only"] is True and rp["duration"] >= 1.0 and "blk" in rp["bodies"]


@needs_assets
def test_the_pinch_holds_a_3cm_block(lab_env):
    """22 Nov: the six-object network passed the 3 cm block in 7 of 24 tests; its teacher lifted it in 2 of 20 cloud
    layouts (the closing fingertips pushed it toward the wrist past the thumb). The hand now shifts so a narrow
    object sits nearer the thumb and keeps the pinch 2 cm above the object's bottom (cloud: 20 of 24 layouts; here 8
    layouts of another table, at least 5 must pass)."""
    import numpy as np
    from skill_lab import blocks_generic as BG, interpreter, scene_spec as SS
    spec = dict(SMALL_SCENE, objects=[dict(SMALL_SCENE["objects"][0], size_cm=[3], label="small block")])
    sid = SS.register(spec)["id"]
    passed = [interpreter.run_program(_block_to_pad(sid), seed, record=False) for seed in range(520000, 520008)]
    tw = passed[0]["_twin"]
    assert np.allclose(BG._pinch_fine(tw, "blk")[:1], [BG._mods()[0].FINE[0] + BG.SMALL_SHIFT[0]])
    assert sum(r["passed"] for r in passed) >= 5, [r["reason"] for r in passed]     # before: about 1 in 10
