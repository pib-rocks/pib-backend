"""PR-2125: a turn resolves its provider key from the personality's profile, not the base config.

Measured on 192.168.1.112 (2026-10-28) and 192.168.1.172 (2026-12-04): the pib.Cloud token is
stored and unlocked, and the personality's profile declares pib-cloud, yet stream_turn()/run_turn()
called provider_key_for_turn() without personality_id. In the voice container (no hermes_home_scope),
that read the stale base /home/pib/.hermes/config.yaml (gemini/gemini-3.8-flash) and failed before
contacting hermes-daemon with "No keys are available for provider gemini.".
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
VOICE_ASSISTANT_PKG = REPO_ROOT / "ros_packages" / "voice_assistant"
if str(VOICE_ASSISTANT_PKG) not in sys.path:
    sys.path.insert(0, str(VOICE_ASSISTANT_PKG))

from public_api_client import hermes_agent_client as hac  # noqa: E402
from voice_assistant import direct_tool_loop  # noqa: E402
from voice_assistant.direct_tool_loop import DirectToolLoopError  # noqa: E402

PERSONALITY_ID = "c3f47cdf-38fc-4df5-a453-2cc8b1abef90"
CLOUD_SECRET = "loehe-test-secret-0123456789"


def _write_yaml(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def _setup_stale_base_and_cloud_profile(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    *,
    write_base: bool = True,
) -> tuple[Path, Path]:
    """Mirror .172/.112: base config says gemini (or is absent), profile says pib-cloud."""
    base_home = Path(hac.hermes_home())
    base_home.mkdir(parents=True, exist_ok=True)
    base_cfg = base_home / "config.yaml"
    if write_base:
        _write_yaml(
            base_cfg,
            "model: gemini-3.8-flash\nprovider: gemini\n",
        )
    elif base_cfg.exists():
        base_cfg.unlink()
    profile_dir = Path(hac.profile_dir_for(PERSONALITY_ID))
    _write_yaml(
        profile_dir / "config.yaml",
        (
            "model: pib-cloud\n"
            "provider: pib-cloud\n"
            "providers:\n"
            "  pib-cloud:\n"
            "    name: pib-cloud\n"
            "    base_url: https://api.pib.rocks/v1\n"
            "    key_env: PIB_CLOUD_API_KEY\n"
        ),
    )

    # Plain voice container has no active hermes_home_scope -> _current_hermes_home()
    # returns the base home.
    monkeypatch.setattr(hac, "_current_hermes_home", lambda: str(base_home))
    monkeypatch.setattr(
        "pib_api_client.key_store_client.read_key_store_epoch", lambda: 2
    )
    hac.clear_provider_key_cache()
    # Restore real provider_key_for_turn (conftest replaces it with a stub).
    monkeypatch.setattr(hac, "provider_key_for_turn", _REAL_PROVIDER_KEY_FOR_TURN)
    return base_home, profile_dir


# Capture the real function at import time (before function-scoped autouse conftest patches it).
_REAL_PROVIDER_KEY_FOR_TURN = hac.provider_key_for_turn


def _use_real_provider_key(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(hac, "provider_key_for_turn", _REAL_PROVIDER_KEY_FOR_TURN)


def _store_with_only_pib_cloud(
    monkeypatch: pytest.MonkeyPatch,
) -> list[tuple[str, str | None]]:
    seen: list[tuple[str, str | None]] = []

    def fake_fetch(provider: str, api_name: str | None = None):
        seen.append((provider, api_name))
        if provider == "pib-cloud":
            return {"mode": "unlocked", "secret": CLOUD_SECRET}
        return {"mode": "unlocked", "secret": None}

    monkeypatch.setattr(direct_tool_loop, "_fetch_store_key", fake_fetch)
    return seen


class _FakeStreamResponse:
    def __init__(self, lines: list[dict]):
        self._lines = [json.dumps(item) for item in lines]

    def raise_for_status(self) -> None:
        return None

    def iter_lines(self, decode_unicode: bool = True):
        yield from self._lines

    def close(self) -> None:
        return None


def test_stream_turn_completes_with_pib_cloud_when_base_config_is_stale_gemini(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """PR-2125 AC1: stale gemini base config + pib-cloud profile + pib-cloud key -> turn completes."""
    _setup_stale_base_and_cloud_profile(tmp_path, monkeypatch, write_base=True)
    _use_real_provider_key(monkeypatch)
    seen = _store_with_only_pib_cloud(monkeypatch)

    posted: list[dict] = []

    class FakeSession:
        def post(self, url, json=None, timeout=None, stream=False):
            posted.append(dict(json or {}))
            return _FakeStreamResponse([{"delta": "Hallo!"}, {"reply": "Hallo!"}])

    monkeypatch.setattr(hac, "_get_daemon_session", lambda: FakeSession())

    chunks = list(
        hac.stream_turn(
            text="Hallo",
            chat_id="chat-1",
            personality_id=PERSONALITY_ID,
        )
    )

    assert "".join(chunks) == "Hallo!"
    assert seen == [("pib-cloud", "pib-cloud")]
    assert posted and posted[0]["personality_id"] == PERSONALITY_ID


def test_run_turn_completes_when_base_config_is_removed(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """PR-2125 AC3: missing base config does not change which provider a turn runs."""
    _setup_stale_base_and_cloud_profile(tmp_path, monkeypatch, write_base=False)
    _use_real_provider_key(monkeypatch)
    seen = _store_with_only_pib_cloud(monkeypatch)

    monkeypatch.setattr(
        hac, "_try_daemon_turn", lambda *args, **kwargs: ("Antwort", None)
    )

    reply = hac.run_turn(
        text="Hallo",
        chat_id="chat-2",
        personality_id=PERSONALITY_ID,
    )

    assert reply == "Antwort"
    assert seen == [("pib-cloud", "pib-cloud")]


def test_turn_error_names_credential_id_and_config_path(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """PR-2125 AC2: an unresolvable route names the requested credential id and config file."""
    _base_home, profile_dir = _setup_stale_base_and_cloud_profile(
        tmp_path, monkeypatch, write_base=True
    )
    _use_real_provider_key(monkeypatch)
    monkeypatch.setattr(
        direct_tool_loop,
        "_fetch_store_key",
        lambda provider, api_name=None: {"mode": "unlocked", "secret": None},
    )

    with pytest.raises(DirectToolLoopError) as caught:
        hac.provider_key_for_turn(personality_id=PERSONALITY_ID)

    message = str(caught.value)
    assert "No keys are available for provider pib-cloud." in message
    assert "credential=pib-cloud" in message
    assert f"config={profile_dir / 'config.yaml'}" in message


def test_subprocess_fallback_injects_profile_env_vars_not_stale_base(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Subprocess fallback also reads env_vars from the personality profile, not base config."""
    _setup_stale_base_and_cloud_profile(tmp_path, monkeypatch, write_base=True)
    monkeypatch.setattr(hac, "hermes_binary_available", lambda: True)

    captured_env: dict[str, str] = {}

    def fake_run(cmd, *, env=None, **kwargs):
        captured_env.update(env or {})
        return SimpleNamespace(returncode=0, stdout="ok\n", stderr="")

    monkeypatch.setattr(hac.subprocess, "run", fake_run)

    reply = hac.run_turn_subprocess(
        "Hallo",
        "chat-3",
        personality_id=PERSONALITY_ID,
        provider_key=CLOUD_SECRET,
    )

    assert reply == "ok"
    assert captured_env.get("PIB_CLOUD_API_KEY") == CLOUD_SECRET
    assert captured_env.get("GOOGLE_API_KEY") != CLOUD_SECRET
