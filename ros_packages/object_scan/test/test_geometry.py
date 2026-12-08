"""Size from rendered frames: the measurement must be within a few millimetres of the truth."""
import numpy as np
import pytest

from object_scan import geometry as G
from object_scan.guide import DEFAULTS
from object_scan.sources import SyntheticSource


def measure(shape, size, yaw, tilt=50.0, height=0.45):
    src = SyntheticSource(shape=shape, size=size, tilt_deg=tilt, cam_height=height, noise_mm=1.0)
    empty = src.render(0, 0, 0, False)
    pts, _ = G.backproject(empty.depth_mm, empty.K, stride=4)
    n, d, ratio = G.fit_plane(pts)
    f = src.render(0.0, 0.0, yaw, True)
    seg = G.segment_object(f.depth_mm, f.K, n, d, DEFAULTS["segment"])
    R, origin = G.plane_frame(n, d)
    return G.measure_view(seg["points"], R, origin, DEFAULTS["measure"]), (n, d, ratio), f, seg


def test_table_plane_gives_camera_height_and_tilt():
    _, (n, d, ratio), _, _ = measure("box", (0.045, 0.045, 0.045), 0)
    pose = G.camera_pose_text(n, d)
    assert abs(pose["height_m"] - 0.45) < 0.004 and abs(pose["tilt_deg"] - 50) < 1.0 and ratio > 0.9


@pytest.mark.parametrize("yaw", [0, 30, 60])
def test_cube_45mm(yaw):
    v, *_ = measure("box", (0.045, 0.045, 0.045), yaw)
    assert G.classify(v, DEFAULTS["measure"]) == "box"
    for k in ("height", "length", "width"):
        assert abs(v[k] - 0.045) < 0.005, (k, v[k])


def test_box_jenga_block():
    v, *_ = measure("box", (0.075, 0.025, 0.015), 20)
    assert abs(v["length"] - 0.075) < 0.006 and abs(v["width"] - 0.025) < 0.005 and abs(v["height"] - 0.015) < 0.004


def test_mug_sized_cylinder():
    v, *_ = measure("cylinder", (0.08, 0.08, 0.095), 0)
    assert G.classify(v, DEFAULTS["measure"]) == "cylinder"
    assert abs(v["diameter"] - 0.08) < 0.006 and abs(v["height"] - 0.095) < 0.005


def test_colour_and_detector_thresholds():
    v, _, f, seg = measure("box", (0.045, 0.045, 0.045), 0)
    c = G.colour_stats(f.bgr, seg["mask"])
    assert c["hue"] < 10 or c["hue"] > 170            # the rendered cube is red
    ranges = G.hsv_ranges(c)
    assert len(ranges) == 2                           # red wraps around H = 0
