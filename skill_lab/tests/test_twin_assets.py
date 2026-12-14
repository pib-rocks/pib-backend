"""The twin's files without the Skill Lab data zip: the shipped set, and display meshes from pib's robot model.

The real pib-3d model is used only when SKILL_LAB_TEST_ROBOT_MODEL points at an unpacked robot-model
release (model.json, version.json, meshes/*.glb); everything else runs on small made-up files.
"""

import json
import os
import struct
from pathlib import Path

import numpy as np
import pytest

from skill_lab import twin_assets as ta
from skill_lab.config import settings

ROBOT_MODEL = os.environ.get("SKILL_LAB_TEST_ROBOT_MODEL", "")


def _box(lo, hi):
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    V = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                  [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], float)
    F = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
                  [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]], np.uint32)
    return V, F


def _glb(prims, translation=(0.0, 0.0, 0.0)):
    """A GLB with one node (moved by `translation`) holding one mesh with a primitive per (V, F, colour)."""
    blob, views, accessors, primitives, materials = b"", [], [], [], []
    for V, F, colour in prims:
        arrays = ((V.astype(np.float32), 5126, "VEC3"), (F.astype(np.uint32).reshape(-1), 5125, "SCALAR"))
        for arr, ctype, kind in arrays:
            data = arr.tobytes()
            views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(data)})
            acc = {"bufferView": len(views) - 1, "componentType": ctype, "count": len(arr), "type": kind}
            if kind == "VEC3":
                acc.update(min=arr.min(0).tolist(), max=arr.max(0).tolist())
            accessors.append(acc)
            blob += data + b"\0" * (-len(data) % 4)
        materials.append({"name": colour})
        primitives.append({"attributes": {"POSITION": len(accessors) - 2}, "indices": len(accessors) - 1,
                           "mode": 4, "material": len(materials) - 1})
    doc = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}],
           "nodes": [{"name": "n", "mesh": 0, "translation": list(translation)}],
           "meshes": [{"primitives": primitives}], "materials": materials, "accessors": accessors,
           "bufferViews": views, "buffers": [{"byteLength": len(blob)}]}
    js = json.dumps(doc).encode()
    js += b" " * (-len(js) % 4)
    body = struct.pack("<II", len(js), 0x4E4F534A) + js + struct.pack("<II", len(blob), 0x004E4942) + blob
    return struct.pack("<III", 0x46546C67, 2, 12 + len(body)) + body


def _obj(path: Path, V, F):
    path.parent.mkdir(parents=True, exist_ok=True)
    ta.write_obj(path, np.asarray(V, float), np.asarray(F, np.int64), "test")


PIB_XML = """<mujoco model="t">
  <compiler angle="radian" meshdir="meshes"/>
  <default>
    <default class="visual"><geom type="mesh" contype="0" conaffinity="0" group="2" density="0"/></default>
  </default>
  <asset>
    <mesh name="arm_hull" file="arm_hull.obj"/>
    <mesh name="vis_arm__white_pla" file="vis/arm__white_pla.obj" inertia="shell"/>
    <mesh name="vis_arm__dark_pla" file="vis/arm__dark_pla.obj" inertia="shell"/>
    <mesh name="vis_arm__elec_lamp" file="vis/arm__elec_lamp.obj" inertia="shell"/>
  </asset>
  <worldbody>
    <body name="arm">
      <freejoint/>
      <geom type="mesh" mesh="arm_hull"/>
      <geom class="visual" mesh="vis_arm__white_pla"/>
      <geom class="visual" mesh="vis_arm__dark_pla"/>
      <geom class="visual" mesh="vis_arm__elec_lamp"/>
    </body>
  </worldbody>
</mujoco>
"""


@pytest.fixture
def shipped(tmp_path, monkeypatch):
    """A tiny shipped set: pib.xml, a hull, a modelled lamp, a colour map and a network."""
    src = tmp_path / "shipped"
    (src / "model").mkdir(parents=True)
    (src / "model" / "pib.xml").write_text(PIB_XML)
    _obj(src / "model" / "meshes" / "arm_hull.obj", *_box((0, 0, 0), (0.1, 0.05, 0.02)))
    _obj(src / "model" / "meshes" / "vis" / "arm__elec_lamp.obj", *_box((0.02, 0.02, 0.02), (0.03, 0.03, 0.025)))
    (src / "model" / ta.COLOUR_MAP).write_text(json.dumps({
        "colours": {"arm": {"c230_230_230": "white_pla", "c60_60_60": "dark_pla"}},
        "default_by_colour": {}, "triangles": {}, "simplify": {"keep_fraction_default": 1.0}}))
    (src / "networks").mkdir()
    (src / "networks" / "demo.npz").write_bytes(b"weights")
    ta.write_manifest(src)
    monkeypatch.setenv("SKILL_LAB__ASSETS__SHIPPED_DIR", str(src))
    monkeypatch.setenv("SKILL_LAB__ASSETS__ROBOT_MODEL_DIR", str(tmp_path / "robot-model"))
    monkeypatch.setenv("SKILL_LAB__PATHS__ASSETS_DIR", str(tmp_path / "data" / "assets"))
    settings(reload=True)
    return src


def _robot_model(root: Path, version: str, shift=(0.0, 0.0, 0.0), colours=("c230_230_230", "c60_60_60")):
    (root / "meshes").mkdir(parents=True, exist_ok=True)
    a = _box((0, 0, 0), (0.06, 0.05, 0.02))
    b = _box((0.06, 0, 0), (0.1, 0.05, 0.02))
    (root / "meshes" / "arm.glb").write_bytes(_glb([(a[0], a[1], colours[0]), (b[0], b[1], colours[1])], shift))
    (root / "model.json").write_text(json.dumps({"links": [{"name": "arm", "mesh": "meshes/arm.glb"}]}))
    (root / "version.json").write_text(json.dumps({"version": version, "modelBuild": "b" + version}))


def test_manifest_lists_every_shipped_file():
    src = ta.shipped_dir()
    if not (src / ta.MANIFEST).exists():
        pytest.skip("no shipped twin files in this checkout")
    recorded = json.loads((src / ta.MANIFEST).read_text())["files"]
    assert recorded == ta.manifest_of(src)["files"], "run: python -m skill_lab.twin_assets manifest"
    assert any(k.startswith("networks/") and k.endswith(".npz") for k in recorded)
    assert "model/pib.xml" in recorded and f"model/{ta.COLOUR_MAP}" in recorded


def test_shipped_set_is_copied_once_and_never_overwritten(shipped, tmp_path):
    s = settings()
    info = ta.ensure_shipped()
    assert info["source"] == "shipped"
    assert (s.assets_dir / "model" / "pib.xml").read_text() == PIB_XML
    assert (s.assets_dir / "networks" / "demo.npz").read_bytes() == b"weights"
    marker = json.loads((s.assets_dir / ta.MARKER).read_text())
    assert marker["shipped"] == ta.shipped_version(shipped)
    assert "copied" not in ta.ensure_shipped()["detail"]                 # second start: nothing to do
    # a newer shipped set: the old folder is kept beside the new one
    (shipped / "networks" / "demo.npz").write_bytes(b"new weights")
    ta.write_manifest(shipped)
    ta.ensure_shipped()
    assert (s.assets_dir / "networks" / "demo.npz").read_bytes() == b"new weights"
    old = [p for p in s.assets_dir.parent.iterdir() if p.name.startswith("assets.")]
    assert len(old) == 1 and (old[0] / "networks" / "demo.npz").read_bytes() == b"weights"


def test_zip_installation_is_left_alone(shipped):
    s = settings()
    (s.assets_dir / "model").mkdir(parents=True)
    (s.assets_dir / "model" / "pib.xml").write_text("<mujoco/>")
    assert ta.ensure_shipped()["source"] == "installed"
    assert (s.assets_dir / "model" / "pib.xml").read_text() == "<mujoco/>"
    assert ta.ensure_display()["display"] == "not managed"
    assert ta.status()["source"] == "installed"


def test_display_waits_for_pibs_robot_model(shipped):
    ta.ensure_shipped()
    assert ta.ensure_display()["display"] == "waiting"
    assert ta.status()["display"] == "waiting for pib's robot model"


def test_glb_triangles_apply_the_node_transform():
    V, F = _box((0, 0, 0), (1, 1, 1))
    (v, f, colour), = list(ta.glb_triangles(_glb([(V, F, "c1")], translation=(0.5, 0, 0))))
    assert colour == "c1" and np.allclose(v.min(0), [0.5, 0, 0]) and np.allclose(v.max(0), [1.5, 1, 1])
    assert len(f) == 12


def test_display_meshes_from_pibs_robot_model(shipped, tmp_path):
    s = settings()
    _robot_model(tmp_path / "robot-model", "v1")
    ta.ensure_shipped()
    info = ta.ensure_display()
    assert info["display"] == "ready", info
    vis = s.assets_dir / "model" / "meshes" / "vis"
    white = vis / "arm__white_pla.obj"
    assert white.exists() and (vis / "arm__dark_pla.obj").exists()
    lines = white.read_text().splitlines()
    assert sum(1 for line in lines if line.startswith("f ")) == 12
    assert sum(1 for line in lines if line.startswith("vn ")) == sum(1 for line in lines if line.startswith("v "))
    marker = json.loads((s.assets_dir / ta.MARKER).read_text())
    assert marker["display"]["robot_model"] == "v1+bv1" and marker["display"]["problems"] == []
    assert ta.ensure_display()["display"] == "ready"                     # nothing to do the second time
    assert ta.missing_display(s.model_dir) == []
    from skill_lab import twin_model
    out = twin_model.ensure()
    glbs = sorted(p.name for p in (out / "meshes").iterdir())
    assert glbs == ["arm.glb"]


def test_a_new_robot_model_that_does_not_fit_keeps_the_display(shipped, tmp_path):
    s = settings()
    _robot_model(tmp_path / "robot-model", "v1")
    ta.ensure_shipped()
    ta.ensure_display()
    before = (s.assets_dir / "model" / "meshes" / "vis" / "arm__white_pla.obj").read_text()
    # pib-3d moved the part by 2 cm: the twin's physics still has it where it was
    _robot_model(tmp_path / "robot-model", "v2", shift=(0.02, 0, 0))
    info = ta.ensure_display()
    assert info["display"] == "kept" and "off its collision shape" in info["detail"]
    assert (s.assets_dir / "model" / "meshes" / "vis" / "arm__white_pla.obj").read_text() == before
    assert ta.status()["refused"] == "v2+bv2"
    # a new robot model that fits replaces it, and the earlier meshes stay beside
    _robot_model(tmp_path / "robot-model", "v3", shift=(0.001, 0, 0))
    assert ta.ensure_display()["display"] == "ready"
    kept = [p for p in (s.assets_dir / "model" / "meshes").iterdir() if p.name.startswith("vis.")]
    assert len(kept) == 1 and (kept[0] / "arm__white_pla.obj").read_text() == before


def test_first_build_uses_the_parts_that_fit(shipped, tmp_path):
    s = settings()
    _robot_model(tmp_path / "robot-model", "v1", colours=("c230_230_230", "c_unknown"))
    ta.ensure_shipped()
    info = ta.ensure_display()
    assert info["display"] == "partial" and "arm__dark_pla" in info["detail"]
    assert ta.missing_display(s.model_dir) == ["vis/arm__dark_pla.obj"]
    from skill_lab import twin_model
    model = twin_model._compile(s.model_dir / "pib.xml")      # the missing mesh's geom is left out
    assert model.ngeom == 3


@pytest.mark.skipif(not ROBOT_MODEL, reason="SKILL_LAB_TEST_ROBOT_MODEL is not set")
def test_real_twin_from_pib3d(tmp_path, monkeypatch):
    monkeypatch.setenv("SKILL_LAB__ASSETS__ROBOT_MODEL_DIR", ROBOT_MODEL)
    monkeypatch.setenv("SKILL_LAB__PATHS__ASSETS_DIR", str(tmp_path / "data" / "assets"))
    s = settings(reload=True)
    assert ta.ensure_shipped()["source"] == "shipped"
    info = ta.ensure_display()
    assert info["display"] == "ready", info
    marker = json.loads((s.assets_dir / ta.MARKER).read_text())
    cmap = json.loads((s.model_dir / ta.COLOUR_MAP).read_text())
    assert marker["display"]["problems"] == [] and marker["display"]["unknown_colours"] == []
    assert sorted(marker["display"]["files"]) == sorted(cmap["triangles"])
    assert ta.missing_display(s.model_dir) == []
    import mujoco
    m = mujoco.MjModel.from_xml_path(str(s.model_dir / "pib.xml"))
    assert m.nbody == 50 and abs(float(m.body_mass.sum()) - 14.4121) < 1e-3
