"""22 Nov (Mazen): the Studio's object list has pib's own trained objects, lists a repeated object once, and takes a
3D model file (STL, OBJ, PLY, GLB, glTF, OFF) as well as photos and camera scans."""

import base64
import io
import json

import numpy as np
import pytest


@pytest.fixture
def client(lab_env, monkeypatch, tmp_path):
    monkeypatch.setenv("SKILL_LAB__PATHS__ASSETS_DIR", str(tmp_path / "no-assets"))
    from skill_lab.config import settings
    settings(reload=True).ensure_dirs()
    from fastapi.testclient import TestClient
    from skill_lab import api
    with TestClient(api.app) as c:
        yield c


def _scan(name, created, shape, **size_mm):
    from skill_lab import object_scans
    d = object_scans.objects_dir() / f"{name.replace(' ', '-')}-{created.replace(':', '')}"
    d.mkdir(parents=True)
    measured = {"shape": shape, "views": 4, **{f"{k}_m": v / 1000 for k, v in size_mm.items()}}
    (d / "object.json").write_text(json.dumps({"name": name, "created_at": created, "measured": measured,
                                               "colour": {"rgb": [200, 30, 30]}, "files": {"photos": []}}))
    return d.name


def test_pibs_own_objects_come_first_and_a_repeated_object_is_listed_once():
    from skill_lab import object_scans
    a = _scan("4.5 cm cube", "2026-11-18T10:00:00", "box", length=45.5, width=44.8, height=45.2)
    b = _scan("cube again", "2026-11-19T10:00:00", "box", length=44.0, width=46.0, height=45.0)
    c = _scan("tea box", "2026-11-20T10:00:00", "box", length=120, width=60, height=80)
    d = _scan("tea box", "2026-11-21T10:00:00", "box", length=61, width=119, height=81)     # turned: same box
    e = _scan("bottle", "2026-11-21T11:00:00", "cylinder", diameter=60, height=150)
    lst = object_scans.studio_list()
    pib = [o for o in lst if o["kind"] == "pib"]
    assert lst[:len(pib)] == pib and pib[0]["id"] == "pib:foam_dice" and pib[0]["ships_with_pib"]
    assert {o["name"].split(" ")[0] for o in pib} >= {"Foam", "Cube", "Mug", "Cup", "Jug", "Ball"}
    assert sum(o["name"].startswith("Cube 4.5") for o in pib) == 1
    dup = {o["id"]: o["duplicate_of"] for o in lst if o["kind"] == "scan"}
    assert dup[a] == "pib:cube_45" and dup[b] == "pib:cube_45"          # the 4.5 cm cube once: pib's own
    assert dup[d] is None and dup[c] == d                               # the newer scan of the same box stays
    assert dup[e] == "pib:bottle"
    assert [o["id"] for o in lst if o["kind"] == "scan"] == [e, d, c, b, a]      # every scan is still returned


def _bytes(mesh, ext):
    out = mesh.export(file_type=ext)
    return out.encode() if isinstance(out, str) else out                     # OBJ comes back as text


def _post(client, data, filename, **kw):
    return client.post("/objects/mesh", json={"name": kw.pop("name", ""), "filename": filename,
                                              "data": base64.b64encode(data).decode(), **kw})


def test_a_3d_model_file_becomes_an_object(client):
    import trimesh
    from skill_lab import object_scans
    box = trimesh.creation.box(extents=[60, 40, 30])                           # a CAD box in millimetres
    r = _post(client, _bytes(box, "stl"), "tea box.stl", name="Tea box")
    assert r.status_code == 200, r.text
    o = r.json()
    assert o["shape"] == "box" and o["kind"] == "scan" and o["source"] == "mesh upload"
    assert o["size_mm"]["length"] == pytest.approx(60, abs=0.2) and o["size_mm"]["width"] == pytest.approx(40, abs=0.2)
    assert o["size_mm"]["height"] == pytest.approx(30, abs=0.2) and "3D model file (STL, read in mm)" in o["summary"]
    folder = object_scans.objects_dir() / o["id"]
    assert (folder / "original.stl").read_bytes() == _bytes(box, "stl") and (folder / "object.glb").exists()
    o2 = _post(client, _bytes(box, "stl"), "tea box.stl", name="Tea box").json()
    assert o2["id"] != o["id"]                                                   # a new folder every time

    can = trimesh.creation.cylinder(radius=0.033, height=0.11, sections=64)
    can.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))   # glTF: y up
    o = _post(client, _bytes(can, "glb"), "can.glb").json()
    assert o["shape"] == "cylinder" and o["name"] == "can"
    assert o["size_mm"]["diameter"] == pytest.approx(66, abs=1) and o["size_mm"]["height"] == pytest.approx(110, abs=1)

    ball = trimesh.creation.icosphere(subdivisions=3, radius=25.0)
    o = _post(client, _bytes(ball, "obj"), "ball.obj").json()
    assert o["shape"] == "sphere" and o["size_mm"]["diameter"] == pytest.approx(50, abs=1)

    profile = [[0, 0], [35, 0], [35, 120], [31, 120], [31, 4], [0, 4]]     # a mug's wall and bottom, turned
    mug = trimesh.creation.revolve(profile, sections=64)
    assert mug.is_watertight
    o = _post(client, _bytes(mug, "ply"), "mug.ply").json()
    assert o["shape"] == "cup" and o["size_mm"]["diameter"] == pytest.approx(70, abs=1)
    assert o["size_mm"]["height"] == pytest.approx(120, abs=1) and "cup (open container)" in o["summary"]

    cone = trimesh.creation.cone(radius=0.03, height=0.08)                      # neither: an irregular footprint
    o = _post(client, _bytes(cone, "stl"), "cone.stl", units="m").json()
    assert o["shape"] in ("irregular", "cylinder") and o["size_mm"]["height"] == pytest.approx(80, abs=1)

    names = [x["id"] for x in client.get("/objects").json() if x["kind"] == "scan"]
    assert o["id"] in names


def test_a_model_file_that_cannot_be_used_says_why(client):
    import trimesh
    box = trimesh.creation.box(extents=[3, 3, 3])
    assert "choose the units" in _post(client, _bytes(box, "stl"), "big.stl", units="m").json()["detail"]
    assert "use one of" in _post(client, b"solid x", "thing.step").json()["detail"]
    assert "could not be read" in _post(client, b"not a mesh at all", "x.glb").json()["detail"]
    assert _post(client, b"", "x.stl").status_code == 400
    assert client.post("/objects/mesh", json={"filename": "x.stl", "data": "%%%"}).status_code == 400


def test_pibs_object_or_a_model_goes_with_the_request(client):
    import trimesh
    from skill_lab import planner, scene_spec as SS
    r = client.post("/skills", json={"ask": "Sort the foam dice by colour", "object_scan": "pib:foam_dice"})
    assert r.status_code in (200, 201), r.text
    req = client.get(f"/skills/{r.json()['id']}").json()["request"]
    assert req["object_scan"]["kind"] == "pib" and req["object_scan"]["shape"] == "box"
    assert "pib's own object 'Foam dice 7.3 cm" in planner.request_text(req)
    outer = trimesh.creation.cylinder(radius=35, height=120, sections=64)
    o = _post(client, _bytes(outer, "stl"), "pot.stl").json()
    assert o["shape"] == "cylinder"
    text = planner.request_text({"ask": "x", "object_scan": {**o, "kind": "scan"}})
    assert "Measured from a 3D model file" in text and o["id"] in text
    n = SS.normalize({"label": "t", "objects": [{"id": "p", "label": "pot", "shape": "cylinder", "from_scan": o["id"]}],
                      "places": []})["objects"][0]
    assert n["size_cm"] == [pytest.approx(7.0, abs=0.1), pytest.approx(12.0, abs=0.1)]


def test_every_object_has_a_picture_beside_it(client):
    """22 Nov (Mazen): the card showed a scan's first photo; pib's own objects and 3D models get a drawn picture."""
    import trimesh
    lst = client.get("/objects").json()
    pib = [o for o in lst if o["kind"] == "pib"]
    assert pib and all(o["picture"] == "picture.png" for o in pib)
    for o in pib:
        r = client.get(f"/objects/{o['id']}/picture.png")
        assert r.status_code == 200 and r.content[:8] == b"\x89PNG\r\n\x1a\n", o["id"]
    assert client.get("/objects/pib:foam_dice/object.json").status_code == 404      # only the picture
    assert client.get("/objects/pib:nope/picture.png").status_code == 404
    o = _post(client, _bytes(trimesh.creation.box(extents=[50, 50, 50]), "stl"), "block.stl").json()
    assert o["picture"] == "picture.png"
    r = client.get(f"/objects/{o['id']}/picture.png")
    assert r.status_code == 200 and r.content[:8] == b"\x89PNG\r\n\x1a\n"
    s = _scan("tea box", "2026-11-20T10:00:00", "box", length=120, width=60, height=80)
    assert next(x for x in client.get("/objects").json() if x["id"] == s)["picture"] is None   # no photo, no picture
