"""Shared setup: every test gets its own data folder, mock Claude answers and no real key.

Twin tests need the Skill Lab assets (model + networks); they run when SKILL_LAB_TEST_ASSETS (default
/data/skill-lab/assets) holds them and are skipped otherwise.
"""

import os
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
for extra in (ROOT.parent / "pib_api" / "client",):
    if extra.exists():
        sys.path.insert(0, str(extra))

ASSETS = Path(os.environ.get("SKILL_LAB_TEST_ASSETS", "/data/skill-lab/assets"))
MOCK = HERE / "fixtures" / "claude_mock"


def has_assets() -> bool:
    return (ASSETS / "model" / "pib.xml").exists()


needs_assets = pytest.mark.skipif(not has_assets(), reason=f"no Skill Lab assets in {ASSETS}")


@pytest.fixture(autouse=True)
def lab_env(tmp_path, monkeypatch):
    monkeypatch.setenv("SKILL_LAB__PATHS__DATA_DIR", str(tmp_path / "data"))
    monkeypatch.setenv("SKILL_LAB__PATHS__WORKSPACE_DIR", str(tmp_path / "ws"))
    monkeypatch.setenv("SKILL_LAB__PATHS__ASSETS_DIR", str(ASSETS if has_assets() else tmp_path / "assets"))
    monkeypatch.setenv("SKILL_LAB_CLAUDE_MOCK", str(MOCK))
    monkeypatch.setenv("SKILL_LAB_CLAUDE_MOCK_DELAY", "0")
    # the service's start-up does not copy the shipped twin files or look for pib's robot model in the tests
    # (tests/test_twin_assets.py does that on purpose)
    monkeypatch.setenv("SKILL_LAB__ASSETS__ASSEMBLE_ON_START", "false")
    monkeypatch.delenv("SKILL_LAB_CONFIG_OVERRIDE", raising=False)
    monkeypatch.delenv("ANTHROPIC_API_KEY", raising=False)
    # no rosbridge in the tests: the service does not watch pib's runner and motors (pibguard.Monitor)
    monkeypatch.setenv("SKILL_LAB__PIB_GUARD__WATCH_ROBOT", "false")
    # no pib API in the tests: the version comes from the env var, the file or the default
    monkeypatch.delenv("FLASK_API_BASE_URL", raising=False)
    monkeypatch.delenv("PIB_ROBOT_VARIANT", raising=False)
    monkeypatch.setenv("SKILL_LAB__ROBOT__PIB_API_URL", "")
    monkeypatch.setenv("SKILL_LAB__ROBOT__VARIANT_FILE", str(tmp_path / "no_variant_file"))
    from skill_lab import robot_version
    robot_version._cache.update(at=0.0, value=None)
    from skill_lab.config import settings
    s = settings(reload=True)
    s.ensure_dirs()
    yield s
    settings(reload=True)
