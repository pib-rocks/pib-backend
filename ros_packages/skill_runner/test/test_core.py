"""Runner logic without ROS: python3 -m pytest test/ (from ros_packages/skill_runner)."""

import json
import os
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from skill_runner.core import RunnerConfig, SkillRun, joint_dict  # noqa: E402

ARM = ["shoulder_vertical_right", "shoulder_horizontal_right", "upper_arm_right_rotation", "elbow_right",
       "lower_arm_right_rotation", "wrist_right"]
HAND = ["thumb_right_opposition", "thumb_right_stretch", "index_right_stretch", "middle_right_stretch",
        "ring_right_stretch", "pinky_right_stretch"]
FRAME = [{"name": "q_read", "size": 6}, {"name": "hand", "size": 1}, {"name": "object_est", "size": 3},
         {"name": "est_age", "size": 1}, {"name": "est_valid", "size": 1}, {"name": "place_xy", "size": 2}]


def spec(**over):
    d = {"format": "onnx", "file": "policy.onnx", "ensemble_k": 0.05,
         "input": {"name": "obs_history", "size": 112, "frame_size": 14, "history_frames": 8, "history_stride_ticks": 5,
                   "frame": FRAME},
         "output": {"name": "chunk", "chunk": 10, "act_dim": 7},
         "arm_joints": ARM, "hand_motors": HAND,
         "hand": {"grip": "pinch", "s": [0.0, 1.0], "motors": {m: [0.0, -1.0] for m in HAND}}}
    d.update(over)
    return d


class FakeNet:
    """Returns a fixed relative chunk and records every input it was given."""
    def __init__(self, rel=None, K=10, A=7):
        self.rel = np.zeros((K, A)) if rel is None else np.asarray(rel, float)
        self.inputs = []

    def __call__(self, x):
        self.inputs.append(np.array(x))
        return self.rel.ravel().astype(np.float32)


@pytest.fixture
def skill(tmp_path):
    (tmp_path / "policy.json").write_text(json.dumps(spec()))
    return tmp_path


def cfg(**kw):
    return RunnerConfig(**kw)


def test_config_from_package_yaml():
    d = yaml.safe_load((HERE.parent / "config" / "runner.yaml").read_text())
    c = RunnerConfig.from_yaml_dict(d)
    assert c.hz == 50 and c.points == 10 and abs(c.send_every_s - 0.1) < 1e-9
    assert c.joint_map_verified is False, "ship with an unverified map: motion stays off until the bench test"
    assert len(c.ready_pose_rad) == 6
    assert set(ARM + HAND) <= set(c.joint_map)


def test_motion_refused_until_joint_map_verified(skill):
    with pytest.raises(PermissionError):
        SkillRun(skill, "policy.json", cfg(), dry_run=False, net=FakeNet())
    SkillRun(skill, "policy.json", cfg(joint_map_verified=True), dry_run=False, net=FakeNet())


def test_frame_layout_and_ready_pose_without_joint_states(skill):
    run = SkillRun(skill, "policy.json", cfg(), place_xy=[0.1, -0.2], net=FakeNet())
    f = run.frame(None)
    assert f.shape == (14,)
    assert np.allclose(f[:6], run.cfg.ready_pose_rad, atol=1e-6)
    assert f[11] == 0.0 and f[10] == pytest.approx(9.9) and np.allclose(f[12:], [0.1, -0.2])  # not seen, place_xy as given
    assert any("ready pose" in w for w in run.warnings)
    f2 = run.frame(joint_dict(ARM, [0.1] * 6), camera={"xyz": [0.3, 0.0, 0.8], "age_s": 0.1})
    assert np.allclose(f2[:6], 0.1) and np.allclose(f2[7:10], [0.3, 0.0, 0.8]) and f2[11] == 1.0


def test_history_is_newest_first_with_stride(skill):
    net = FakeNet()
    run = SkillRun(skill, "policy.json", cfg(max_step_rad=10.0), net=net)
    for t in range(12):
        run.tick(joint_dict(ARM, [t * 0.01] * 6))
    x = net.inputs[-1].reshape(8, 14)
    # newest (t=11), then t=6, t=1, then the first frame repeated
    assert np.allclose(x[0, :6], 0.11) and np.allclose(x[1, :6], 0.06) and np.allclose(x[2, :6], 0.01)
    assert np.allclose(x[3:, :6], 0.0)


def test_zero_chunk_holds_position_and_trajectory_shape(skill):
    run = SkillRun(skill, "policy.json", cfg(), net=FakeNet())
    q = [0.2, 0.1, 0.3, -0.4, -1.0, 0.0]
    out = run.tick(joint_dict(ARM, q))
    assert np.allclose(out["arm"], q)
    tr = run.trajectory(out["chunk"], 0.0)
    assert tr["joint_names"] == ARM + HAND
    assert len(tr["points"]) == 10
    assert [p["time_from_start"] for p in tr["points"]][:3] == [0.02, 0.04, 0.06]
    assert all(len(p["positions"]) == 12 for p in tr["points"])
    assert np.allclose(tr["points"][0]["positions"][:6], q, atol=1e-5)


def test_step_limit_and_ensembling(skill):
    rel = np.zeros((10, 7)); rel[:, 0] = 1.0; rel[:, 6] = 1.0           # +1 rad on joint 0, close the hand
    run = SkillRun(skill, "policy.json", cfg(max_step_rad=0.05), net=FakeNet(rel))
    q = [0.0] * 6
    first = run.tick(joint_dict(ARM, q))
    assert abs(first["arm"][0] - 1.0) < 1e-6                            # first command is not limited (nothing sent yet)
    second = run.tick(joint_dict(ARM, q))
    assert abs(second["arm"][0] - first["arm"][0]) <= 0.05 + 1e-9
    tr = run.trajectory(second["chunk"], 0.02)
    steps = np.diff([p["positions"][0] for p in tr["points"]])
    assert np.all(np.abs(steps) <= 0.05 + 1e-5)
    assert tr["points"][-1]["positions"][6] == pytest.approx(-1.0)        # hand schedule at s=1


def test_joint_map_sign_and_offset(skill):
    m = {a: {"sign": -1, "offset_rad": 0.1} for a in ARM}
    run = SkillRun(skill, "policy.json", cfg(joint_map=m), net=FakeNet())
    assert run._to_twin("elbow_right", run._to_motor("elbow_right", 0.3)) == pytest.approx(0.3)
    out = run.tick(joint_dict(ARM, [0.1] * 6))                           # motor 0.1 -> twin 0.0
    assert np.allclose(out["arm"], 0.0)
    tr = run.trajectory(out["chunk"], 0.0)
    assert np.allclose(tr["points"][0]["positions"][:6], 0.1)


def test_send_cadence(skill):
    run = SkillRun(skill, "policy.json", cfg(send_every_s=0.1), net=FakeNet())
    out = run.tick(None)
    assert run.due(0.0)
    run.trajectory(out["chunk"], 0.0)
    assert not run.due(0.06) and run.due(0.1)


REAL = Path(os.environ.get("SKILL_RUNNER_TEST_SKILL", "/data/skill-lab/skills/sort-cubes-camera"))


@pytest.mark.skipif(not (REAL / "policy.json").exists(), reason="no exported Skill Lab policy on this machine")
def test_real_policy_runs_dry():
    pytest.importorskip("onnxruntime")
    run = SkillRun(REAL, "policy.json", cfg(), place_xy=[0.05, -0.12])
    q = list(run.cfg.ready_pose_rad)
    for t in range(100):
        out = run.tick(joint_dict(ARM, q))
        q = out["arm"]                                                   # perfect tracking, as in a dry run
        if run.due(t / 50):
            tr = run.trajectory(out["chunk"], t / 50)
            assert np.isfinite(np.array([p["positions"] for p in tr["points"]])).all()
    assert len(run.preds) <= run.K


def test_a_part_that_ends_at_ready_stops_back_there(skill):
    """22 Nov: as the twin's objects_cam.back_at_ready: hand closed and opened again, arm within 6 deg of ready."""
    ready = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6]
    run = SkillRun(skill, "policy.json", cfg(joint_map_verified=True), place_xy=[0.1, 0.2], net=FakeNet(),
                   stop_at_ready={"q": ready, "deg": 6.0})
    joints = {m: v for m, v in zip(ARM, ready)}
    out = run.tick(joints)
    assert not out["back"]                       # at ready, but no grasp yet: a part's start looks the same
    run.net.rel[:, 6] = 1.0                      # the network closes the hand ...
    for _ in range(12):
        out = run.tick(joints)
    assert run.closed and not out["back"]
    run.net.rel[:, 6] = 0.0                      # ... and opens it again
    for _ in range(12):
        out = run.tick(joints)
    assert out["back"]
    far = {m: v + 0.2 for m, v in joints.items()}
    assert not run.tick(far)["back"]             # 11 deg away: not yet
    plain = SkillRun(skill, "policy.json", cfg(joint_map_verified=True), net=FakeNet())
    assert plain.tick(joints)["back"] is False   # without stop_at_ready nothing changes
