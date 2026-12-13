"""PR-2364: an aborted chat turn emits turn_state=failed so Cerebra stops spinning."""

from __future__ import annotations

import json
import sys
from pathlib import Path
from unittest.mock import MagicMock, patch

_UNIT = Path(__file__).resolve().parent
if str(_UNIT) not in sys.path:
    sys.path.insert(0, str(_UNIT))

from test_chat_hermes_routing import (
    chat_module,
    chat_node,
    drive_like_rclpy,
)  # noqa: E402
from voice_assistant.chat_turn import new_turn_id  # noqa: E402


def _turn_state_events(publisher) -> list[dict]:
    events = []
    for call in publisher.publish.call_args_list:
        raw = call[0][0].data
        event = json.loads(raw)
        if event.get("stage") == "turn_state":
            events.append(event)
    return events


def _personality():
    personality = MagicMock()
    personality.message_history = 5
    personality.description = "Du bist pib."
    personality.personality_id = "pers-1"
    personality.channel = "smart"
    personality.voice_mode = "turn_based"
    personality.assistant_model.api_name = "pib-cloud"
    personality.assistant_model.has_image_support = True
    return personality


def test_aborted_turn_emits_turn_state_failed_with_sanitized_reason(
    chat_module, chat_node, monkeypatch
):
    """When a turn aborts on a missing provider key, publish turn_state=failed without secrets."""
    from voice_assistant.chat_turn import STATE_FAILED
    from voice_assistant.direct_tool_loop import DirectToolLoopError

    Chat = chat_module.Chat
    turn_id = new_turn_id()
    goal_handle = MagicMock()
    goal_handle.is_cancel_requested = False
    goal_handle.request = Chat.Goal()
    goal_handle.request.chat_id = "chat-abort-1"
    goal_handle.request.text = "Hallo"
    goal_handle.request.generate_code = False
    goal_handle.request.turn_id = turn_id

    def failing_stream(*_args, **_kwargs):
        raise DirectToolLoopError("No keys are available for provider gemini.")

    chat_node._turn_trace_publisher = MagicMock()
    monkeypatch.setenv("PIB_HERMES_PROFILE_FACTORY", "filesystem")
    monkeypatch.setattr(chat_module.hermes_agent_client, "stream_turn", failing_stream)

    with patch.object(
        chat_module.voice_assistant_client,
        "get_personality_from_chat",
        return_value=(True, _personality()),
    ):
        result = drive_like_rclpy(chat_node.chat(goal_handle))

    goal_handle.abort.assert_called_once()
    assert result.text == ""
    failed = [
        e
        for e in _turn_state_events(chat_node._turn_trace_publisher)
        if e["detail"]["state"] == STATE_FAILED
    ]
    assert len(failed) == 1
    assert failed[0]["chat_id"] == "chat-abort-1"
    assert failed[0]["detail"]["turn_id"] == turn_id
    assert "No keys are available for provider gemini." in failed[0]["detail"]["reason"]


def test_aborted_turn_without_turn_id_still_emits_turn_state_failed_and_redacts_secrets(
    chat_module, chat_node, monkeypatch
):
    """Even when turn_id is empty, chat_id gets a failed event with secrets stripped."""
    from voice_assistant.chat_turn import STATE_FAILED
    from voice_assistant.direct_tool_loop import DirectToolLoopError

    Chat = chat_module.Chat
    secret = "pbc_super_secret_token_9876543210"
    goal_handle = MagicMock()
    goal_handle.is_cancel_requested = False
    goal_handle.request = Chat.Goal()
    goal_handle.request.chat_id = "chat-abort-2"
    goal_handle.request.text = "Hallo"
    goal_handle.request.generate_code = False
    goal_handle.request.turn_id = ""

    def failing_stream(*_args, **_kwargs):
        raise DirectToolLoopError(f"upstream rejected Bearer {secret}")

    chat_node._turn_trace_publisher = MagicMock()
    monkeypatch.setenv("PIB_HERMES_PROFILE_FACTORY", "filesystem")
    monkeypatch.setattr(chat_module.hermes_agent_client, "stream_turn", failing_stream)
    monkeypatch.setattr(chat_module.hermes_agent_client, "run_turn", failing_stream)

    with patch.object(
        chat_module.voice_assistant_client,
        "get_personality_from_chat",
        return_value=(True, _personality()),
    ):
        drive_like_rclpy(chat_node.chat(goal_handle))

    goal_handle.abort.assert_called_once()
    failed = [
        e
        for e in _turn_state_events(chat_node._turn_trace_publisher)
        if e["detail"]["state"] == STATE_FAILED
    ]
    assert len(failed) == 1
    assert failed[0]["chat_id"] == "chat-abort-2"
    assert secret not in json.dumps(failed[0])
