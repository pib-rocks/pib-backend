"""The ROS node's command/status/trajectory flow, with small stand-ins for rclpy and the message types
(so it runs without ROS). The real node is exercised in the pib-backend containers."""

import json
import sys
import types
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))


class _Msg:
    def __init__(self, **kw):
        for k, v in kw.items():
            setattr(self, k, v)


class String(_Msg):
    data = ""


class Bool(_Msg):
    data = False


class JointState(_Msg):
    name: list = []
    position: list = []


class JointTrajectory(_Msg):
    def __init__(self, **kw):
        self.joint_names, self.points = [], []
        super().__init__(**kw)


class JointTrajectoryPoint(_Msg):
    positions: list = []
    time_from_start = None


class Duration(_Msg):
    pass


class _Future:
    def __init__(self):
        self._done = False

    def done(self):
        return self._done


class _Client:
    def __init__(self):
        self.calls = []

    def call_async(self, req):
        f = _Future()
        self.calls.append((req, f))
        return f


class ApplyJointTrajectory:
    class Request(_Msg):
        joint_trajectory = None


class _Pub:
    def __init__(self, topic):
        self.topic, self.sent = topic, []

    def publish(self, msg):
        self.sent.append(msg)


class _Logger:
    def info(self, *_): pass
    def error(self, *_): pass
    def warning(self, *_): pass


class Node:
    def __init__(self, name):
        self.pubs, self.subs, self.clients, self._params = {}, {}, [], {}

    def declare_parameter(self, name, value):
        self._params[name] = value

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self._params[name])

    def create_publisher(self, _type, topic, _q):
        self.pubs[topic] = _Pub(topic)
        return self.pubs[topic]

    def create_subscription(self, _type, topic, cb, _q):
        self.subs[topic] = cb

    def create_client(self, _type, name):
        c = _Client()
        self.clients.append(c)
        return c

    def create_timer(self, _period, cb):
        return cb

    def get_logger(self):
        return _Logger()


def _install_stubs():
    mods = {
        "rclpy": types.SimpleNamespace(init=lambda **k: None, spin=lambda n: None, shutdown=lambda: None),
        "rclpy.node": types.SimpleNamespace(Node=Node),
        "std_msgs": types.ModuleType("std_msgs"), "std_msgs.msg": types.SimpleNamespace(String=String, Bool=Bool),
        "sensor_msgs": types.ModuleType("sensor_msgs"), "sensor_msgs.msg": types.SimpleNamespace(JointState=JointState),
        "trajectory_msgs": types.ModuleType("trajectory_msgs"),
        "trajectory_msgs.msg": types.SimpleNamespace(JointTrajectory=JointTrajectory, JointTrajectoryPoint=JointTrajectoryPoint),
        "builtin_interfaces": types.ModuleType("builtin_interfaces"),
        "builtin_interfaces.msg": types.SimpleNamespace(Duration=Duration),
        "datatypes": types.ModuleType("datatypes"), "datatypes.srv": types.SimpleNamespace(ApplyJointTrajectory=ApplyJointTrajectory),
    }
    for k, v in mods.items():
        sys.modules[k] = v


@pytest.fixture
def node(tmp_path, monkeypatch):
    _install_stubs()
    import importlib
    import skill_runner.core as core
    import skill_runner.node as node_mod
    importlib.reload(node_mod)
    from test_core import FakeNet, spec
    monkeypatch.setattr(core, "OnnxNet", lambda path: FakeNet())
    skill = tmp_path / "skills" / "demo"
    skill.mkdir(parents=True)
    (skill / "policy.json").write_text(json.dumps(spec()))
    clock = {"t": 100.0}
    monkeypatch.setattr(node_mod.time, "monotonic", lambda: clock["t"])
    n = node_mod.SkillRunnerNode()
    n.conf["skills_root"] = str(tmp_path / "skills")
    n.clock = clock
    return n


def _statuses(n):
    return [json.loads(m.data) for m in n.pubs["/skill_runner/status"].sent]


def _run(n, seconds, dt=0.02):
    steps = int(round(seconds / dt)) + 2
    for _ in range(steps):
        n.clock["t"] += dt
        n.on_tick()


def test_dry_run_publishes_previews_and_never_calls_motors(node):
    node.on_command(String(data=json.dumps({"cmd": "run", "run_id": "r1", "skill_id": "demo", "dry_run": True, "seconds": 1.0})))
    _run(node, 1.0)
    st = _statuses(node)
    assert st[0]["state"] == "running" and st[-1]["state"] == "done"
    assert st[-1]["sent"] >= 9 and st[-1]["first_trajectory"]["joint_names"][0] == "shoulder_vertical_right"
    previews = node.pubs["/skill_runner/preview"].sent
    assert len(previews) == st[-1]["sent"] and len(previews[0].points) == 10
    assert all(not c.calls for c in node.clients), "a dry run must not call /apply_joint_trajectory"


def test_motion_is_refused_with_unverified_map(node):
    node.on_command(String(data=json.dumps({"cmd": "run", "run_id": "r2", "skill_id": "demo", "dry_run": False})))
    st = _statuses(node)
    assert st[-1]["state"] == "failed" and "joint map" in st[-1]["message"]
    assert node.run is None


def test_motion_run_one_request_in_flight_and_stale_joints_stop(node):
    node.cfg.joint_map_verified = True
    names = ["shoulder_vertical_right", "shoulder_horizontal_right", "upper_arm_right_rotation", "elbow_right",
             "lower_arm_right_rotation", "wrist_right"]
    node.on_joints(JointState(name=names, position=[0.1] * 6))
    node.on_command(String(data=json.dumps({"cmd": "run", "run_id": "r3", "skill_id": "demo", "dry_run": False, "seconds": 2.0})))
    for _ in range(10):                                   # 0.2 s with fresh joint states, service never answers
        node.clock["t"] += 0.02
        node.on_joints(JointState(name=names, position=[0.1] * 6))
        node.on_tick()
    client = node.clients[0]
    assert len(client.calls) == 1, "only one trajectory request may be in flight"
    assert client.calls[0][0].joint_trajectory.joint_names[:6] == names
    client.calls[0][1]._done = True
    for _ in range(5):
        node.clock["t"] += 0.02
        node.on_joints(JointState(name=names, position=[0.1] * 6))
        node.on_tick()
    assert len(client.calls) == 2
    node.clock["t"] += 1.0                                # joint states stop arriving
    node.on_tick()
    st = _statuses(node)
    assert st[-1]["state"] == "failed" and "joint_states" in st[-1]["message"]


def test_stop_and_estop(node):
    node.on_command(String(data=json.dumps({"cmd": "run", "run_id": "r4", "skill_id": "demo", "seconds": 5})))
    _run(node, 0.1)
    node.on_command(String(data=json.dumps({"cmd": "stop", "run_id": "r4"})))
    assert _statuses(node)[-1]["state"] == "stopped" and node.run is None
    node.on_command(String(data=json.dumps({"cmd": "run", "run_id": "r5", "skill_id": "demo", "seconds": 5})))
    node.on_estop(Bool(data=True))
    assert _statuses(node)[-1]["state"] == "stopped" and _statuses(node)[-1]["message"] == "e-stop"


def test_second_run_while_busy_is_refused(node):
    node.on_command(String(data=json.dumps({"cmd": "run", "run_id": "a", "skill_id": "demo", "seconds": 5})))
    node.on_command(String(data=json.dumps({"cmd": "run", "run_id": "b", "skill_id": "demo", "seconds": 5})))
    st = _statuses(node)
    assert st[-1]["run_id"] == "b" and st[-1]["state"] == "failed" and node.run_info["run_id"] == "a"
