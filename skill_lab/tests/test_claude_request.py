"""The request body the Skill Lab sends to the Messages API (no network: httpx.post is replaced)."""

import httpx

from conftest import MOCK


class _Reply:
    status_code = 200

    def __init__(self, text):
        self.text = text

    def json(self):
        return {"content": [{"type": "text", "text": self.text}], "usage": {"input_tokens": 3, "output_tokens": 5}}


def _real_claude(monkeypatch):
    """Leave mock mode; the development key is used because no key store answers."""
    monkeypatch.delenv("SKILL_LAB_CLAUDE_MOCK", raising=False)
    monkeypatch.setenv("ANTHROPIC_API_KEY", "test-key")
    monkeypatch.setenv("FLASK_API_BASE_URL", "http://127.0.0.1:9")
    sent = []
    answer = (MOCK / "plan.json").read_text()

    def post(url, json=None, timeout=None, headers=None):
        sent.append(json)
        return _Reply(answer)

    monkeypatch.setattr(httpx, "post", post)
    return sent


def test_no_temperature_by_default(monkeypatch):
    # Claude Sonnet 5.5 answered 400 "`temperature` is deprecated for this model" when it was sent.
    sent = _real_claude(monkeypatch)
    from skill_lab import claude_client
    from skill_lab.config import settings
    s = settings(reload=True)
    obj, meta = claude_client.ask_json("plan this", "plan")
    assert "temperature" not in sent[0]
    assert sent[0]["model"] == s.get("claude.model")
    assert meta["attempts"] == 1 and obj


def test_temperature_only_when_set(monkeypatch):
    sent = _real_claude(monkeypatch)
    monkeypatch.setenv("SKILL_LAB__CLAUDE__TEMPERATURE", "0.3")
    from skill_lab import claude_client
    from skill_lab.config import settings
    settings(reload=True)
    claude_client.ask_json("plan this", "plan")
    assert sent[0]["temperature"] == 0.3


def test_the_skill_lab_calls_claude_opus_5_5():
    # 8 Dec 2026 (Mazen): Opus 5.5 instead of Sonnet 5.5. The key is still found through pib's Anthropic registry
    # entry (pib's provider registry lists claude-sonnet-5-5 only), so the lookup name stays.
    from skill_lab.config import settings
    s = settings()
    assert s.get("claude.model") == "claude-opus-5-5"
    assert s.get("claude.key_store_api_name") == "claude-sonnet-5-5"
    assert s.get("claude.temperature") is None
