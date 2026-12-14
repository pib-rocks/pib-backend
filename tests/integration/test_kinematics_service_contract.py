"""Contract tests between kinematics_service and joint_catalogue.json (PR-2420)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

pib_sdk = pytest.importorskip("pib_sdk")
from pib_sdk import ArmKinematics  # noqa: E402
from service import kinematics_service  # noqa: E402

CATALOGUE_PATH = (
    Path(__file__).resolve().parents[2] / "pib_api" / "flask" / "joint_catalogue.json"
)


def test_arm_motor_names_match_joint_catalogue_keys() -> None:
    catalogue = json.loads(CATALOGUE_PATH.read_text(encoding="utf-8"))
    keys = {entry["key"] for entry in catalogue["joints"]}
    for side in ("left", "right"):
        arm = ArmKinematics(side)
        missing = [name for name in arm.motor_names if name not in keys]
        assert not missing, f"{side} arm motor_names missing from catalogue: {missing}"


def test_kinematics_inverse_returns_canonical_motor_names_in_rep103() -> None:
    answer = kinematics_service.inverse("right", [0.25, -0.22, 0.45])
    assert answer["reach"]["ok"] is True
    assert answer["jointNames"] == list(ArmKinematics("right").motor_names)
    assert all(not name.startswith("dof_") for name in answer["jointNames"])
