"""Claude through the Messages API, with the key from Cerebra's key store.

The key is read per call through pib_api_client.key_store_client (System > Keys must be unlocked);
it never leaves this service. Every reply must be one JSON object matching a schema; a reply that
does not is sent back once with the schema errors (claude.format_retries).
"""

from __future__ import annotations

import json
import os
import re
import time

import httpx

from . import schemas
from .config import settings


class ClaudeUnavailable(RuntimeError):
    pass


def _read_key() -> tuple[str | None, str]:
    """(secret or None, key-store mode). The development fallback is an environment variable."""
    s = settings()
    mode = "unavailable"
    try:
        from pib_api_client.key_store_client import read_provider_key
        res = read_provider_key(s.get("claude.key_store_api_name"),
                                base_url=os.environ.get("FLASK_API_BASE_URL", s.get("claude.flask_api_base_url")))
        mode = res.get("mode", "unavailable")
        if res.get("secret"):
            return res["secret"], mode
    except ImportError:
        pass
    env_key = os.environ.get(s.get("claude.key_env", "ANTHROPIC_API_KEY") or "")
    if env_key:
        return env_key, "environment"
    return None, mode


def _mock_dir():
    """Tests and offline demos only: SKILL_LAB_CLAUDE_MOCK=<dir> answers from <dir>/<schema>.json."""
    d = os.environ.get("SKILL_LAB_CLAUDE_MOCK")
    return d if d and os.path.isdir(d) else None


def status() -> dict:
    """For the tab's status chip; never returns the key."""
    s = settings()
    if _mock_dir():
        return {"ready": True, "mode": "mock (canned answers, no API calls)", "model": "mock"}
    if not s.get("claude.enabled", True):
        return {"ready": False, "mode": "disabled", "model": s.get("claude.model")}
    key, mode = _read_key()
    return {"ready": key is not None, "mode": mode, "model": s.get("claude.model")}


def _extract_json(text: str):
    text = text.strip()
    fence = re.search(r"```(?:json)?\s*(\{.*\})\s*```", text, re.S)
    if fence:
        text = fence.group(1)
    start, end = text.find("{"), text.rfind("}")
    if start < 0 or end <= start:
        raise ValueError("the reply holds no JSON object")
    return json.loads(text[start:end + 1])


def ask_json(prompt: str, schema_name: str, system: str | None = None,
             images: list[tuple[str, str]] | None = None) -> tuple[dict, dict]:
    """images: (media type, base64) pairs, put before the prompt (the object photos of a request)."""
    """One schema-checked JSON object, and call metadata (model, tokens, seconds, attempts)."""
    s = settings()
    mock = _mock_dir()
    if mock:
        with open(os.path.join(mock, f"{schema_name}.json"), encoding="utf-8") as fh:
            obj = json.load(fh)
        problems = schemas.errors(schema_name, obj)
        if problems:
            raise ValueError("mock answer fails its schema: " + "; ".join(problems))
        time.sleep(float(os.environ.get("SKILL_LAB_CLAUDE_MOCK_DELAY", "1.5")))
        return obj, {"model": "mock", "attempts": 1, "input_tokens": 0, "output_tokens": 0, "seconds": 0.0}
    if not s.get("claude.enabled", True):
        raise ClaudeUnavailable("Claude is switched off in skill_lab.yaml (claude.enabled)")
    key, mode = _read_key()
    if key is None:
        raise ClaudeUnavailable(f"no Claude key: the key store is {mode}. Unlock it in System > Keys.")
    content: list | str = prompt
    if images:
        content = [{"type": "image", "source": {"type": "base64", "media_type": mt, "data": data}}
                   for mt, data in images[:int(s.get("claude.max_images", 4))]] + [{"type": "text", "text": prompt}]
    messages = [{"role": "user", "content": content}]
    meta = {"model": s.get("claude.model"), "attempts": 0, "input_tokens": 0, "output_tokens": 0, "seconds": 0.0,
            "images": len(images or [])}
    retries = int(s.get("claude.format_retries", 1))
    last_errors: list[str] = []
    for attempt in range(retries + 1):
        t0 = time.time()
        body = {"model": s.get("claude.model"), "max_tokens": int(s.get("claude.max_tokens", 4096)),
                "messages": messages}
        # Sent only when set: Claude Sonnet 5.5 refused it (400 "`temperature` is deprecated for this model").
        temperature = s.get("claude.temperature")
        if temperature is not None:
            body["temperature"] = float(temperature)
        if system:
            body["system"] = system
        resp = httpx.post(s.get("claude.api_url"), json=body, timeout=float(s.get("claude.timeout_s", 120)),
                          headers={"x-api-key": key, "anthropic-version": s.get("claude.anthropic_version"),
                                   "content-type": "application/json"})
        meta["attempts"] += 1
        meta["seconds"] = round(meta["seconds"] + time.time() - t0, 1)
        if resp.status_code != 200:
            raise ClaudeUnavailable(f"Claude API answered {resp.status_code}: {resp.text[:300]}")
        data = resp.json()
        usage = data.get("usage") or {}
        meta["input_tokens"] += int(usage.get("input_tokens", 0))
        meta["output_tokens"] += int(usage.get("output_tokens", 0))
        text = "".join(part.get("text", "") for part in data.get("content", []) if part.get("type") == "text")
        try:
            obj = _extract_json(text)
            last_errors = schemas.errors(schema_name, obj)
        except (ValueError, json.JSONDecodeError) as exc:
            obj, last_errors = None, [str(exc)]
        if not last_errors:
            return obj, meta
        messages += [{"role": "assistant", "content": text},
                     {"role": "user", "content": "That reply does not match the schema:\n- " + "\n- ".join(last_errors[:12])
                      + "\nAnswer again with only the corrected JSON object."}]
    raise ValueError(f"Claude's {schema_name} JSON still fails its schema: " + "; ".join(last_errors[:6]))
