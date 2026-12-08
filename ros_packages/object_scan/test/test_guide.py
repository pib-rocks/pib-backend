"""The whole guided scan on a rendered cube turned by script, with a fake clock: files and numbers."""
import json

import numpy as np

from object_scan import config
from object_scan.guide import ScanGuide
from object_scan.laptop import synthetic_script
from object_scan.sources import SyntheticSource


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def run_scan(tmp_path, shape, size, views=4):
    cfg = config.load(None, {"scan": {"views": views, "noise_frames": 6}})
    clock = Clock()
    src = SyntheticSource(shape=shape, size=size, script=synthetic_script(views), clock=clock, noise_mm=1.0)
    src.start()
    guide = ScanGuide(cfg, tmp_path, source_info={"source": "synthetic"}, clock=clock)
    guide.action("name", f"test {shape}")
    steps = []
    for _ in range(600):
        clock.t += 0.25
        guide.update(src.read())
        if not steps or steps[-1] != guide.step:
            steps.append(guide.step)
        if guide.step == "done":
            break
    return guide, steps


def test_cube_scan_end_to_end(tmp_path):
    guide, steps = run_scan(tmp_path, "box", (0.045, 0.045, 0.045), views=3)
    # "save" runs inside the frame that finishes the noise step, so it is seldom seen between frames
    assert [s for s in steps if s != "save"] == ["table", "place", "turn", "noise", "done"], \
        (steps, guide.message, guide.warning)
    rep = json.loads((guide.out_dir / "object.json").read_text())
    m = rep["measured"]
    assert m["shape"] == "box" and m["views"] == 3
    for k in ("length_m", "width_m", "height_m"):
        assert abs(m[k] - 0.045) < 0.005, (k, m[k])
    assert rep["twin"]["mujoco_geom"].startswith('<geom type="box"')
    assert len(rep["noise"]["spots"]) == 3 and "summary" in rep["noise"]
    mesh = rep["scan_mesh"]
    assert mesh["views"] == 3 and mesh["triangles"] > 1000 and max(mesh["align_error_mm"]) < 3
    assert 40 < mesh["extent_mm"][0] < 52 and 40 < mesh["extent_mm"][1] < 52      # 45 mm cube
    for f in ("object.glb", "object_scan_mesh.glb", "object_footprint.glb", "detector_hsv.json",
              "photos/view_01.jpg"):
        assert (guide.out_dir / f).exists(), f
    assert (guide.out_dir / "object.glb").read_bytes()[:4] == b"glTF"


def test_cylinder_scan(tmp_path):
    guide, steps = run_scan(tmp_path, "cylinder", (0.08, 0.08, 0.095), views=2)
    assert steps[-1] == "done", (steps, guide.message, guide.warning)
    m = json.loads((guide.out_dir / "object.json").read_text())["measured"]
    assert m["shape"] == "cylinder" and abs(m["diameter_m"] - 0.08) < 0.006


def test_never_writes_into_an_existing_folder(tmp_path):
    g1, _ = run_scan(tmp_path, "box", (0.045, 0.045, 0.045), views=2)
    g2, _ = run_scan(tmp_path, "box", (0.045, 0.045, 0.045), views=2)
    assert g1.out_dir != g2.out_dir and g1.out_dir.exists() and g2.out_dir.exists()


def test_name_keeps_decimal_point(tmp_path):
    guide = ScanGuide(config.load(None, {}), tmp_path, source_info={"source": "synthetic"})
    guide.action("name", "Three 4.5 cm cubes, red/blue")
    assert guide.name == "Three 4.5 cm cubes, redblue"
    assert guide._text("done", path="/x/y", folder="y") == "Done. Files are in /x/y."


def test_frame_clock_plays_the_whole_scan_without_waiting(tmp_path):
    """The rendered scene and the guide on one FrameClock: no sleeping at all, the scan still ends (with the wall
    clock a slow machine never saw the object still and the scan ran on for hours)."""
    from object_scan.sources import FrameClock
    cfg = config.load(None, {"scan": {"views": 2, "noise_frames": 4}})
    clock = FrameClock(0.25)
    src = SyntheticSource(script=synthetic_script(2), clock=clock, noise_mm=1.0)
    src.start()
    guide = ScanGuide(cfg, tmp_path, source_info={"source": "synthetic"}, clock=clock)
    for _ in range(600):
        clock.tick()
        guide.update(src.read())
        if guide.step == "done":
            break
    assert guide.step == "done", (guide.step, guide.message)
