"""Live E2E: turning the voice assistant on for a chat must work.

This is the regression guard for PR-2274: the turn-callbacks mixin called
``_assistant().voice_assistant_client`` after PR-2260 had removed that re-export
from ``assistant.py``. The voice node died with AttributeError, the service call
never turned the assistant on, and Cerebra showed the generic
"chat service is unavailable" message.

The test turns the real ROS service on for a temporary chat, asks the node for
its state again, then turns it off. It needs no LLM key and starts no turn: it
exercises the state-change path that crashed.
"""

from __future__ import annotations

import json
import os
import time
import uuid
from urllib.parse import urlparse

import pytest
import requests

from robot_address import api_url, robot_base_url

ROBOT_URL = robot_base_url()
API_URL = api_url()
REQUEST_TIMEOUT = int(os.environ.get("PIB_VA_E2E_REQUEST_TIMEOUT_S", "30"))
ROSBRIDGE_TIMEOUT = int(os.environ.get("PIB_E2E_ROSBRIDGE_TIMEOUT_S", "15"))


def _await_service_response(connection, request_id: str, timeout_s: float):
    deadline = time.monotonic() + timeout_s
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        try:
            connection.settimeout(min(remaining, 5))
            frame = connection.recv()
        except Exception:
            continue
        if not frame:
            continue
        try:
            message = json.loads(frame)
        except (TypeError, ValueError):
            continue
        if isinstance(message, dict) and message.get("id") == request_id:
            return message


def _call_service(
    connection,
    service: str,
    service_type: str,
    args: dict,
    timeout_s: float = REQUEST_TIMEOUT,
):
    request_id = f"voice-start-e2e-{uuid.uuid4()}"
    connection.send(
        json.dumps(
            {
                "op": "call_service",
                "id": request_id,
                "service": service,
                "type": service_type,
                "args": args,
            }
        )
    )
    return _await_service_response(connection, request_id, timeout_s)


def _voice_chat_for_test():
    """Return (chat_id, created_by_test). Prefer a temporary chat."""
    try:
        chats = (
            requests.get(f"{API_URL}/voice-assistant/chat", timeout=REQUEST_TIMEOUT)
            .json()
            .get("voiceAssistantChats", [])
        )
    except (requests.RequestException, ValueError) as exc:
        pytest.skip(f"live voice E2E prerequisite absent: chat API unreachable ({exc})")
    if chats:
        return chats[0]["chatId"], False

    try:
        personalities = (
            requests.get(
                f"{API_URL}/voice-assistant/personality", timeout=REQUEST_TIMEOUT
            )
            .json()
            .get("voiceAssistantPersonalities", [])
        )
    except (requests.RequestException, ValueError) as exc:
        pytest.skip(
            f"live voice E2E prerequisite absent: personality API unreachable ({exc})"
        )
    if not personalities:
        pytest.skip(
            "live voice E2E prerequisite absent: no voice-assistant personality"
        )

    created = requests.post(
        f"{API_URL}/voice-assistant/chat",
        json={
            "topic": f"Voice start E2E {uuid.uuid4().hex[:8]}",
            "personalityId": personalities[0]["personalityId"],
        },
        timeout=REQUEST_TIMEOUT,
    )
    created.raise_for_status()
    return created.json()["chatId"], True


def test_voice_assistant_turns_on_and_stays_alive_e2e():
    try:
        import websocket
    except ImportError:
        pytest.skip("websocket-client is not installed")

    chat_id, created_chat = _voice_chat_for_test()
    parsed = urlparse(ROBOT_URL)
    rosbridge_url = os.environ.get(
        "PIB_E2E_ROSBRIDGE_URL", f"ws://{parsed.hostname}:9090"
    )
    try:
        connection = websocket.create_connection(
            rosbridge_url, timeout=ROSBRIDGE_TIMEOUT
        )
    except Exception as exc:
        if created_chat:
            requests.delete(
                f"{API_URL}/voice-assistant/chat/{chat_id}", timeout=REQUEST_TIMEOUT
            )
        pytest.skip(
            f"live voice E2E prerequisite absent: rosbridge unreachable ({exc})"
        )

    try:
        before = _call_service(
            connection,
            "/get_voice_assistant_state",
            "datatypes/srv/GetVoiceAssistantState",
            {},
        )
        assert before is not None and before.get("result") is True, (
            "voice assistant did not answer /get_voice_assistant_state before the "
            f"turn-on: {before}"
        )

        response = _call_service(
            connection,
            "/set_voice_assistant_state",
            "datatypes/srv/SetVoiceAssistantState",
            {
                "voice_assistant_state": {
                    "turned_on": True,
                    "chat_id": chat_id,
                }
            },
        )
        assert response is not None and response.get("result") is True, (
            "setting the voice assistant on failed; the node may have crashed "
            f"(PR-2274): {response}"
        )
        values = response.get("values") or {}
        assert (
            values.get("successful") is True
        ), f"voice assistant refused to turn on for chat {chat_id}: {response}"

        after = _call_service(
            connection,
            "/get_voice_assistant_state",
            "datatypes/srv/GetVoiceAssistantState",
            {},
        )
        assert after is not None and after.get("result") is True, (
            "voice assistant is not answering after turn-on; it likely died during "
            f"update_state (PR-2274): {after}"
        )
        state = (after.get("values") or {}).get("voice_assistant_state") or {}
        assert (
            state.get("turned_on") is True
        ), f"voice assistant did not enter the on state: {after}"
        assert (
            state.get("chat_id") == chat_id
        ), f"voice assistant turned on for a different chat: {after}"
    finally:
        # Always turn the voice assistant off so the robot is not left listening.
        try:
            _call_service(
                connection,
                "/set_voice_assistant_state",
                "datatypes/srv/SetVoiceAssistantState",
                {
                    "voice_assistant_state": {
                        "turned_on": False,
                        "chat_id": chat_id,
                    }
                },
            )
        finally:
            connection.close()
            if created_chat:
                try:
                    requests.delete(
                        f"{API_URL}/voice-assistant/chat/{chat_id}",
                        timeout=REQUEST_TIMEOUT,
                    )
                except requests.RequestException:
                    pass
