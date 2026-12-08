"""RosCameraSource against stand-ins for rclpy and the camera node's services (no ROS needed)."""
import base64
import json
import sys
import types

import cv2
import numpy as np

from object_scan.sources import SyntheticSource


class _Future:
    def __init__(self, result):
        self._r = result

    def done(self):
        return True

    def result(self):
        return self._r


class _Client:
    def __init__(self, name, answer):
        self.srv_name, self.answer = name, answer

    def wait_for_service(self, timeout_sec=None):
        return True

    def call_async(self, req):
        return _Future(self.answer())


def _install_fakes(monkeypatch, frame, with_intrinsics=True, depth_half=False):
    rclpy = types.ModuleType("rclpy")
    rclpy.spin_until_future_complete = lambda node, fut, timeout_sec=None: None
    monkeypatch.setitem(sys.modules, "rclpy", rclpy)
    ns = types.SimpleNamespace
    srv_mod = types.ModuleType("datatypes.srv")
    for name in ("GetCameraImage", "GetDepthFrame"):
        setattr(srv_mod, name, type(name, (), {"Request": type("Request", (), {})}))
    pkg = types.ModuleType("datatypes")
    pkg.srv = srv_mod
    monkeypatch.setitem(sys.modules, "datatypes", pkg)
    monkeypatch.setitem(sys.modules, "datatypes.srv", srv_mod)
    std = types.ModuleType("std_srvs.srv")
    std.Trigger = type("Trigger", (), {"Request": type("Request", (), {})})
    stdp = types.ModuleType("std_srvs")
    stdp.srv = std
    monkeypatch.setitem(sys.modules, "std_srvs", stdp)
    monkeypatch.setitem(sys.modules, "std_srvs.srv", std)

    ok, jpg = cv2.imencode(".jpg", frame.bgr)
    depth = frame.depth_mm[::2, ::2] if depth_half else frame.depth_mm
    K = frame.K
    answers = {
        "get_camera_image": lambda: ns(image_base64=base64.b64encode(jpg.tobytes()).decode()),
        "get_depth_frame": lambda: ns(width=depth.shape[1], height=depth.shape[0], encoding="16UC1",
                                      depth_base64=base64.b64encode(depth.astype("<u2").tobytes()).decode()),
        "get_scene": lambda: ns(success=True, message=json.dumps(
            {"intrinsics": {"fx": K.fx, "fy": K.fy, "cx": K.cx, "cy": K.cy}} if with_intrinsics else {})),
    }
    node = ns(create_client=lambda typ, name: _Client(name, answers[name]))
    return node


def test_frames_and_intrinsics_from_the_camera_node(monkeypatch):
    frame = SyntheticSource().render(0, 0, 20, True)
    node = _install_fakes(monkeypatch, frame)
    from object_scan.sources import RosCameraSource
    src = RosCameraSource(node, {})
    got = src.read()
    assert got.depth_mm.shape == got.bgr.shape[:2] == (480, 640)
    assert np.array_equal(got.depth_mm, frame.depth_mm)
    assert abs(got.K.fx - frame.K.fx) < 1e-6 and not src.warnings


def test_missing_intrinsics_and_unaligned_depth_are_reported(monkeypatch):
    frame = SyntheticSource().render(0, 0, 20, True)
    node = _install_fakes(monkeypatch, frame, with_intrinsics=False, depth_half=True)
    from object_scan.sources import RosCameraSource
    src = RosCameraSource(node, {"fallback_hfov_deg": 69.0})
    got = src.read()
    assert got.depth_mm.shape == (480, 640)
    assert any("intrinsics" in w for w in src.warnings) and any("depth size" in w for w in src.warnings)
