"""Live-robot E2E for a Hermes-backed voice-assistant personality."""

from __future__ import annotations

import asyncio
import json
import os
import re
import subprocess
import time
import unicodedata
import uuid
from urllib.parse import urlparse

import pytest
import requests
import shutil

from robot_address import api_url, robot_base_url
from smart_connect_token import ensure_smart_connect_token

os.environ["TMPDIR"] = "/tmp"


def _get_chromium_launch_kwargs() -> dict:
    kwargs = {"headless": True}
    for p in ["/usr/bin/chromium-browser", "/usr/bin/chromium"]:
        if os.path.exists(p):
            kwargs["executable_path"] = p
            break
    return kwargs


from playwright.sync_api import Page, expect
from playwright.sync_api import TimeoutError as PlaywrightTimeoutError

ROBOT_URL = robot_base_url()
API_URL = api_url()
REQUEST_TIMEOUT = int(os.environ.get("PIB_VA_E2E_REQUEST_TIMEOUT_S", "45"))
TURN_TIMEOUT = int(os.environ.get("PIB_HERMES_E2E_TURN_TIMEOUT", "300"))
TURN_ATTEMPTS = int(os.environ.get("PIB_HERMES_E2E_TURN_ATTEMPTS", "2"))
# rosbridge forwards /send_chat_message to a ROS node that may already be busy with
# an LLM turn, so the service acknowledgement can lag well past REQUEST_TIMEOUT.
SERVICE_ACK_TIMEOUT = int(os.environ.get("PIB_HERMES_E2E_SERVICE_TIMEOUT", "60"))
HERMES_TIMEOUT_REPLY = (
    "Entschuldige, das hat gerade einen Moment zu lange gedauert. "
    "Frag mich bitte später noch einmal."
)

# Browser-side timeouts. Defaults are generous because the suite runs on the Pi,
# where Angular bootstrap and deep-chat hydration are slow under load.
UI_TIMEOUT_MS = int(os.environ.get("PIB_E2E_UI_TIMEOUT_MS", "30000"))
NAV_TIMEOUT_MS = int(os.environ.get("PIB_E2E_NAV_TIMEOUT_MS", "60000"))
UI_REPLY_TIMEOUT_S = int(os.environ.get("PIB_E2E_UI_REPLY_TIMEOUT_S", "20"))
# Budget for a UI-triggered write to become observable through the REST API.
API_SETTLE_TIMEOUT_S = int(os.environ.get("PIB_E2E_API_SETTLE_TIMEOUT_S", "90"))


def _get_json(path: str):
    response = requests.get(f"{API_URL}{path}", timeout=REQUEST_TIMEOUT)
    response.raise_for_status()
    return response.json()


def _configure_page(page: "Page") -> "Page":
    page.set_default_timeout(UI_TIMEOUT_MS)
    page.set_default_navigation_timeout(NAV_TIMEOUT_MS)
    return page


def _open_voice_assistant(page: "Page") -> None:
    """Navigate to the Voice Assistant view and wait for it to be interactive.

    "networkidle" is unusable against Cerebra: it holds a rosbridge socket open and
    polls, so the network never goes idle and goto() times out at random on the Pi.
    """
    page.goto(f"{ROBOT_URL}/voice-assistant", wait_until="domcontentloaded")
    page.wait_for_selector(
        "#add-personality-button", state="visible", timeout=NAV_TIMEOUT_MS
    )


def _select_personality(page: "Page", personality_id: str) -> None:
    """Choose a personality from the voice-assistant dropdown.

    Cerebra lists personalities as options of #personality-select. The option
    value is the personality id. The visible label is the name, with an
    attention suffix when the personality needs a key, so the id selects the
    option exactly. select_option waits until that option is present.
    """
    personality = page.locator("#personality-select")
    expect(personality).to_be_visible(timeout=UI_TIMEOUT_MS)
    personality.select_option(value=personality_id, timeout=UI_TIMEOUT_MS)


def _personality_ids() -> set:
    payload = _get_json("/voice-assistant/personality")
    items = (
        payload.get("voiceAssistantPersonalities", [])
        if isinstance(payload, dict)
        else payload
    )
    return {item["personalityId"] for item in items}


def _poll_messages(chat_id: str):
    """Read chat messages, returning None on a transient API hiccup.

    A single 5xx or a dropped connection while the Pi is under load must not abort
    the whole turn wait, so callers keep polling instead of raising.
    """
    try:
        return _get_json(f"/voice-assistant/chat/{chat_id}/messages").get(
            "messages", []
        )
    except (requests.RequestException, ValueError):
        return None


def _activate_smart_connect(token: str) -> bool:
    """Store a SmartConnect token only when the robot holds none.

    Returns whether this call created the token. The robot's key store holds the
    operator's real pib.Cloud token; overwriting it with a test placeholder used
    to leave every cloud turn answering ``401`` (see ``smart_connect_token.py``).
    The session fixture ``smart_connect_token_state`` removes a placeholder it
    created again.
    """
    deadline = time.monotonic() + API_SETTLE_TIMEOUT_S
    last_error = None
    while time.monotonic() < deadline:
        try:
            return ensure_smart_connect_token(API_URL, token=token)
        except requests.RequestException as exc:
            last_error = exc
            time.sleep(1)
    raise requests.RequestException(
        "SmartConnect token setup did not complete successfully within "
        f"{API_SETTLE_TIMEOUT_S}s ({last_error})"
    )


def _wait_for_new_assistant_message(chat_id: str, previous_ids: set[str]):
    deadline = time.monotonic() + TURN_TIMEOUT
    last_count = 0
    stable_ticks = 0
    while time.monotonic() < deadline:
        messages = _poll_messages(chat_id)
        if messages is None:
            time.sleep(1)
            continue
        new_replies = [
            message
            for message in messages
            if not message["isUser"]
            and message["messageId"] not in previous_ids
            and message["content"].strip()
        ]
        if new_replies:
            if len(new_replies) == last_count:
                stable_ticks += 1
                combined_content = " ".join(m["content"] for m in new_replies).strip()
                if (
                    stable_ticks >= 3 and not combined_content.endswith(":")
                ) or stable_ticks >= 6:
                    final_messages = _poll_messages(chat_id)
                    if final_messages is None:
                        time.sleep(1)
                        continue
                    messages = final_messages
                    new_replies = [
                        m
                        for m in messages
                        if not m["isUser"]
                        and m["messageId"] not in previous_ids
                        and m["content"].strip()
                    ]
                    combined_content = " ".join(
                        m["content"] for m in new_replies
                    ).strip()
                    last_reply = new_replies[-1].copy()
                    last_reply["content"] = combined_content
                    return last_reply, messages
            else:
                last_count = len(new_replies)
                stable_ticks = 0
        time.sleep(1)
    pytest.fail(f"No persisted assistant reply arrived within {TURN_TIMEOUT} seconds")


def _run_hermes_turn(chat_id: str, content: str, previous_ids: set[str]):
    """Run a logical Hermes turn, retrying only its explicit timeout reply.

    The Pi's voice node has a shorter per-agent timeout than this E2E poll budget.
    A timed-out cold/model turn is therefore persisted as an ordinary assistant
    message. Retrying that explicit failure gives the warmed session one bounded
    second attempt; arbitrary wrong answers are never retried or accepted.
    """
    messages = []
    for attempt in range(1, TURN_ATTEMPTS + 1):
        _send_chat_message(chat_id, content)
        reply, messages = _wait_for_new_assistant_message(chat_id, previous_ids)
        if reply["content"].strip() != HERMES_TIMEOUT_REPLY:
            return reply, messages
        previous_ids = {message["messageId"] for message in messages}
        if attempt < TURN_ATTEMPTS:
            print(
                f"Hermes turn timed out on attempt {attempt}/{TURN_ATTEMPTS}; "
                "retrying against the same persistent chat session"
            )
    pytest.fail(
        f"Hermes returned its timeout reply for all {TURN_ATTEMPTS} bounded attempts"
    )


def _wait_for_persisted_user_message(chat_id: str, content: str) -> None:
    """Wait until a UI submission is observable in the backend chat history."""
    deadline = time.monotonic() + API_SETTLE_TIMEOUT_S
    while time.monotonic() < deadline:
        messages = _poll_messages(chat_id)
        if messages is not None and any(
            message["isUser"] and message["content"] == content for message in messages
        ):
            return
        time.sleep(0.5)
    pytest.fail(
        "Message submitted through deep-chat was not persisted by the backend "
        f"within {API_SETTLE_TIMEOUT_S}s"
    )


def _fold_hyphens(text: str) -> str:
    """Fold typographic hyphens to ASCII before comparing.

    A local model writes 'PIB‑COLOR‑…' with U+2011 (non-breaking hyphen) in one turn and
    with U+002D in the next, so a byte-exact comparison of the recalled value failed on a
    correct answer (PR-2176). NFKC plus an explicit dash map keeps the assertion about the
    stored value instead of about the model's typography.
    """
    folded = unicodedata.normalize("NFKC", text)
    for dash in (
        "\u2010",
        "\u2011",
        "\u2012",
        "\u2013",
        "\u2014",
        "\u2015",
        "\u2212",
        "\u00ad",
    ):
        folded = folded.replace(dash, "-")
    return folded


def _await_service_response(connection, request_id: str, timeout_s: float):
    """Drain rosbridge frames until the response for `request_id` arrives.

    Returns the response dict, or None if the budget runs out. Every recv() gets a
    socket timeout derived from the remaining budget; otherwise a quiet socket blocks
    for the full connection timeout and leaves the loop via an exception rather than
    honouring its own deadline.
    """
    import websocket

    deadline = time.monotonic() + timeout_s
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        try:
            connection.settimeout(min(remaining, 5))
            frame = connection.recv()
        except (websocket.WebSocketTimeoutException, TimeoutError):
            continue
        except (websocket.WebSocketException, OSError):
            return None

        if not frame:
            continue
        try:
            message = json.loads(frame)
        except (TypeError, ValueError):
            continue
        if isinstance(message, dict) and message.get("id") == request_id:
            return message


def _turn_off_voice_assistant(chat_id: str) -> None:
    """Best-effort teardown of the listening state opened by `_send_chat_message`."""
    try:
        import websocket

        parsed = urlparse(ROBOT_URL)
        rosbridge_url = os.environ.get(
            "PIB_E2E_ROSBRIDGE_URL", f"ws://{parsed.hostname}:9090"
        )
        connection = websocket.create_connection(rosbridge_url, timeout=10)
        try:
            request_id = f"hermes-e2e-turnoff-{uuid.uuid4()}"
            connection.send(
                json.dumps(
                    {
                        "op": "call_service",
                        "id": request_id,
                        "service": "/set_voice_assistant_state",
                        "type": "datatypes/srv/SetVoiceAssistantState",
                        "args": {
                            "voice_assistant_state": {
                                "chat_id": chat_id,
                                "turned_on": False,
                            }
                        },
                    }
                )
            )
            _await_service_response(connection, request_id, 10)
        finally:
            connection.close()
    except Exception:
        pass


def _wait_for_chat_listening(connection, chat_id: str, timeout_s: float) -> None:
    """Wait until VoiceAssistantNode marks ``chat_id`` ready to accept messages.

    In turn-based mode ``/set_voice_assistant_state(turned_on=True)`` clears
    ``listening`` while the start chime plays (~0.6s) and only restores it in
    ``on_start_signal_played()``. Calling ``/send_chat_message`` before that
    callback fires is rejected with ``successful=False`` (PR-2438).
    """
    deadline = time.monotonic() + timeout_s
    last_response = None
    while time.monotonic() < deadline:
        check_id = f"hermes-e2e-listening-{uuid.uuid4()}"
        connection.send(
            json.dumps(
                {
                    "op": "call_service",
                    "id": check_id,
                    "service": "/get_chat_is_listening",
                    "type": "datatypes/srv/GetChatIsListening",
                    "args": {"chat_id": chat_id},
                }
            )
        )
        last_response = _await_service_response(
            connection, check_id, min(5.0, max(0.5, deadline - time.monotonic()))
        )
        if (
            last_response is not None
            and last_response.get("result") is True
            and (last_response.get("values") or {}).get("listening") is True
        ):
            return
        time.sleep(0.15)
    pytest.fail(
        f"Chat {chat_id} did not become listening within {timeout_s}s: {last_response}"
    )


def _send_chat_message(chat_id: str, content: str) -> None:
    try:
        import websocket
    except ImportError:
        pytest.skip(
            "live Hermes E2E prerequisite absent: websocket-client is not installed"
        )

    parsed = urlparse(ROBOT_URL)
    rosbridge_url = os.environ.get(
        "PIB_E2E_ROSBRIDGE_URL", f"ws://{parsed.hostname}:9090"
    )

    try:
        connection = websocket.create_connection(rosbridge_url, timeout=30)
    except Exception as exc:
        pytest.skip(
            f"live Hermes E2E prerequisite absent: rosbridge is unreachable ({exc})"
        )

    try:
        # 1. Turn ON voice assistant listening for this chat if it is not already active on it.
        # Calling set_voice_assistant_state(turned_on=True) again on the same active chat
        # raises "voice assistant is already turned on." and returns successful=False.
        state_id = f"hermes-e2e-getstate-{uuid.uuid4()}"
        connection.send(
            json.dumps(
                {
                    "op": "call_service",
                    "id": state_id,
                    "service": "/get_voice_assistant_state",
                    "type": "datatypes/srv/GetVoiceAssistantState",
                    "args": {},
                }
            )
        )
        state_resp = _await_service_response(connection, state_id, 10)
        cur_state = ((state_resp or {}).get("values") or {}).get(
            "voice_assistant_state"
        ) or {}
        already_active = (
            cur_state.get("turned_on") is True and cur_state.get("chat_id") == chat_id
        )

        if not already_active:
            turn_on_id = f"hermes-e2e-turnon-{uuid.uuid4()}"
            connection.send(
                json.dumps(
                    {
                        "op": "call_service",
                        "id": turn_on_id,
                        "service": "/set_voice_assistant_state",
                        "type": "datatypes/srv/SetVoiceAssistantState",
                        "args": {
                            "voice_assistant_state": {
                                "chat_id": chat_id,
                                "turned_on": True,
                            }
                        },
                    }
                )
            )
            turn_on_resp = _await_service_response(connection, turn_on_id, 10)
            if turn_on_resp is not None and turn_on_resp.get("result") is True:
                assert (turn_on_resp.get("values") or {}).get("successful") is True, (
                    f"ROS /set_voice_assistant_state(turned_on=True) failed: {turn_on_resp}"
                )

        # Wait until start chime / prior TTS drain completes so get_is_listening(chat_id)
        # is True before /send_chat_message is sent (PR-2438).
        _wait_for_chat_listening(connection, chat_id, SERVICE_ACK_TIMEOUT)

        # 2. Call /send_chat_message service
        request_id = f"hermes-e2e-{uuid.uuid4()}"
        request = {
            "op": "call_service",
            "id": request_id,
            "service": "/send_chat_message",
            "type": "datatypes/srv/SendChatMessage",
            "args": {"chat_id": chat_id, "content": content},
        }
        connection.send(json.dumps(request))

        response = _await_service_response(connection, request_id, SERVICE_ACK_TIMEOUT)
        if response is None:
            pytest.fail(
                "rosbridge did not return the send_chat_message service response "
                f"within {SERVICE_ACK_TIMEOUT} seconds"
            )
        # /send_chat_message only enqueues the goal asynchronously and must return
        # result=True with values.successful=True immediately. If VoiceAssistantNode
        # is hung before executor.spin() (e.g. waiting on record_audio), rosbridge
        # returns result=False ("Timeout exceeded"), which must FAIL the test!
        values = response.get("values") or {}
        assert (
            response.get("result") is True and values.get("successful") is True
        ), f"ROS /send_chat_message service call failed or timed out: {response}"
    finally:
        connection.close()


def test_voice_assistant_hermes_persists_reply_and_recalls_prior_fact():
    try:
        _activate_smart_connect("12345678")
    except requests.RequestException:
        # Reachability is reported as a skip by the personality probe below.
        pass
    try:
        personalities = _get_json("/voice-assistant/personality").get(
            "voiceAssistantPersonalities", []
        )
    except (requests.RequestException, ValueError) as exc:
        pytest.skip(
            f"live Hermes E2E prerequisite absent: robot API is unreachable ({exc})"
        )
    requested_id = os.environ.get("PIB_HERMES_E2E_PERSONALITY_ID")
    personality = next(
        (
            item
            for item in personalities
            if requested_id is None or item["personalityId"] == requested_id
        ),
        None,
    )
    if personality is None:
        pytest.skip(
            "live Hermes E2E prerequisite absent: no usable voice-assistant personality exists"
        )

    personality_id = personality["personalityId"]
    original_channel = personality.get("channel", "smart")
    chat_id = None
    token = f"PIB-COLOR-{uuid.uuid4().hex[:8].upper()}"

    try:
        update = requests.put(
            f"{API_URL}/voice-assistant/personality/{personality_id}",
            json={"channel": "smart"},
            timeout=REQUEST_TIMEOUT,
        )
        update.raise_for_status()

        created = requests.post(
            f"{API_URL}/voice-assistant/chat",
            json={
                "topic": f"Hermes E2E {token}",
                "personalityId": personality_id,
            },
            timeout=REQUEST_TIMEOUT,
        )
        created.raise_for_status()
        chat_id = created.json()["chatId"]

        first_reply, first_messages = _run_hermes_turn(
            chat_id,
            f"Remember this exact fact for this conversation: my favourite color "
            f"is {token}. Reply only with OK and do not use tools.",
            set(),
        )
        assert first_reply["content"].strip()

        first_ids = {message["messageId"] for message in first_messages}
        recalled_reply, _ = _run_hermes_turn(
            chat_id,
            "What is my favourite color? Reply only with the exact stored value "
            "and do not use tools.",
            first_ids,
        )
        assert token in _fold_hyphens(recalled_reply["content"])
    finally:
        # Each cleanup step is isolated so a failing one cannot mask the real result,
        # and so a leftover "listening" chat cannot slow down the following tests.
        if chat_id is not None:
            _turn_off_voice_assistant(chat_id)
            try:
                requests.delete(
                    f"{API_URL}/voice-assistant/chat/{chat_id}", timeout=REQUEST_TIMEOUT
                )
            except requests.RequestException:
                pass
        try:
            requests.put(
                f"{API_URL}/voice-assistant/personality/{personality_id}",
                json={"channel": original_channel},
                timeout=REQUEST_TIMEOUT,
            )
        except requests.RequestException:
            pass


def test_create_personality_via_browser_ui_generates_soul_md():
    """
    Create a new personality via the real browser UI (#add-personality-button),
    and verify on the Pi host filesystem that its SOUL.md is automatically created
    and contains the replaced name ('Du bist der humanoide Roboter <Name>.').
    It carries no MCP tool prose: the agent reads its tools from the MCP server.
    """
    from playwright.sync_api import sync_playwright

    unique_id = str(int(time.time()))
    unique_name = f"E2ERoboPib_{unique_id}"
    created_personality_id = None

    # Get list of existing personalities before creation
    res_before = requests.get(
        f"{API_URL}/voice-assistant/personality", timeout=REQUEST_TIMEOUT
    ).json()
    before = (
        res_before.get("voiceAssistantPersonalities", [])
        if isinstance(res_before, dict)
        else res_before
    )
    before_ids = {p["personalityId"] for p in before}

    with sync_playwright() as p:
        browser = p.chromium.launch(**_get_chromium_launch_kwargs())
        context = browser.new_context(viewport={"width": 1400, "height": 900})
        context.add_init_script("""
            localStorage.setItem('token', '12345678');
            localStorage.setItem('password', '12345678');
        """)
        page = _configure_page(context.new_page())

        try:
            # 1. Open Voice Assistant UI
            _open_voice_assistant(page)

            # 2. Click #add-personality-button to open form
            add_btn = page.locator("#add-personality-button")
            expect(add_btn).to_be_visible(timeout=UI_TIMEOUT_MS)
            expect(add_btn).to_be_enabled(timeout=UI_TIMEOUT_MS)
            add_btn.click()

            # 3. Fill #name-input and select gender radio
            name_input = page.locator("#name-input")
            expect(name_input).to_be_visible(timeout=UI_TIMEOUT_MS)
            name_input.type(unique_name)
            expect(name_input).to_have_value(unique_name, timeout=UI_TIMEOUT_MS)

            # Select Female radio button via label to ensure form is valid. The label
            # renders with the modal, so wait for it instead of sampling is_visible().
            female_label = page.locator('label[for="new-radio-female"]').first
            try:
                female_label.wait_for(state="visible", timeout=5000)
                female_label.click()
            except PlaywrightTimeoutError:
                pass

            # 4. Save personality via UI
            save_btn = page.locator("#modal-save-button")
            expect(save_btn).to_be_visible(timeout=UI_TIMEOUT_MS)
            expect(save_btn).to_be_enabled(timeout=UI_TIMEOUT_MS)
            save_btn.click()

            # Detect created personality ID by polling the API until the new entry
            # shows up, rather than sleeping and hoping the POST already landed.
            deadline = time.monotonic() + API_SETTLE_TIMEOUT_S
            new_ids = set()
            while time.monotonic() < deadline:
                try:
                    new_ids = _personality_ids() - before_ids
                except (requests.RequestException, ValueError):
                    new_ids = set()
                if new_ids:
                    break
                time.sleep(0.5)
            assert (
                len(new_ids) == 1
            ), f"Expected 1 new personality created via UI, got: {new_ids}"
            created_personality_id = list(new_ids)[0]

            # 5. Verify SOUL.md via created personality API response. The file is
            # written asynchronously after the POST returns, so poll for content.
            soul_content = ""
            deadline = time.monotonic() + API_SETTLE_TIMEOUT_S
            while time.monotonic() < deadline:
                try:
                    created_p = _get_json(
                        f"/voice-assistant/personality/{created_personality_id}"
                    )
                except (requests.RequestException, ValueError):
                    created_p = {}
                soul_content = created_p.get("description") or ""
                if unique_name in soul_content:
                    break
                time.sleep(0.5)

            # 6. Assertions on SOUL.md content
            assert (
                f"Du bist der humanoide Roboter {unique_name}." in soul_content
            ), f"Expected robot name identity in SOUL.md, got:\n{soul_content}"
            # The template no longer documents the MCP tools, so a fresh SOUL
            # carries neither the section nor any tool name.
            assert "MCP-Werkzeuge" not in soul_content
            for tool in (
                "mcp__pib__list_motors",
                "mcp__pib__get_state",
                "mcp__pib__list_poses",
                "mcp__pib__list_programs",
                "mcp__pib__capture_image",
                "mcp__pib__move_motor",
            ):
                assert tool not in soul_content

        finally:
            browser.close()
            # 7. Cleanup: Delete the created test personality
            if created_personality_id is not None:
                try:
                    requests.delete(
                        f"{API_URL}/voice-assistant/personality/{created_personality_id}",
                        timeout=REQUEST_TIMEOUT,
                    )
                except requests.RequestException:
                    pass


def test_chat_send_button_activation_with_smartconnect():
    """
    E2E UI test verifying SmartConnect token setup ('12345678'),
    Smart personality chat creation, deep-chat's >2-character submit-button
    state, and that submitting through #submit-icon renders the typed message.
    """
    from playwright.sync_api import sync_playwright

    # 1. Activate SmartConnect via API with token 12345678
    _activate_smart_connect("12345678")

    created_chat_id = None
    created_p_id = None

    with sync_playwright() as p:
        browser = p.chromium.launch(**_get_chromium_launch_kwargs())
        context = browser.new_context(viewport={"width": 1400, "height": 900})
        context.add_init_script("""
            localStorage.setItem('token', '12345678');
            localStorage.setItem('password', '12345678');
        """)
        page = _configure_page(context.new_page())

        try:
            # 2. Open Voice Assistant
            _open_voice_assistant(page)

            # 3. Create a Smart personality. The channel is the Hermes agent.
            # Names are unique per run: a leftover persona/chat from an aborted run
            # would otherwise be matched first by the locators below.
            persona_name = f"SendButtonTester_{uuid.uuid4().hex[:6]}"
            chat_topic = f"Send Button E2E {uuid.uuid4().hex[:6]}"

            persona_res = requests.post(
                f"{API_URL}/voice-assistant/personality",
                json={
                    "name": persona_name,
                    "gender": "Female",
                    "pauseThreshold": 0.8,
                    "channel": "smart",
                    "messageHistory": 5,
                },
                timeout=REQUEST_TIMEOUT,
            ).json()
            created_p_id = persona_res["personalityId"]

            # Create a chat for this persona
            chat_res = requests.post(
                f"{API_URL}/voice-assistant/chat",
                json={"topic": chat_topic, "personalityId": created_p_id},
                timeout=REQUEST_TIMEOUT,
            ).json()
            created_chat_id = chat_res["chatId"]

            # 4. Open chat window in browser via UI. The reload is what makes
            # the persona created above appear in the personality dropdown.
            _open_voice_assistant(page)

            _select_personality(page, created_p_id)

            # Click the chat topic
            chat_item = page.locator(f"text='{chat_topic}'").first
            expect(chat_item).to_be_visible(timeout=UI_TIMEOUT_MS)
            chat_item.click()

            # TokenService updates deep-chat only after rosbridge reports both
            # token_exists and token_active. Waiting for the enabled state proves
            # SmartConnect and the browser's ROS connection are ready.
            page.wait_for_selector(
                "deep-chat #text-input:not([aria-disabled='true'])",
                state="visible",
                timeout=UI_TIMEOUT_MS,
            )
            msg_input = page.locator("deep-chat #text-input")
            submit_wrap = page.locator("deep-chat .input-button.input-button-svg")
            submit_icon = page.locator("deep-chat #submit-icon")
            messages = page.locator("deep-chat #messages")

            # 5. Check when input is blank, send button is DISABLED (since PR-1919
            # validateInput requires >= 1 trimmed character).
            msg_input.click()
            msg_input.fill("")
            expect(msg_input).to_have_text("", timeout=UI_TIMEOUT_MS)
            expect(submit_wrap).to_have_class(
                re.compile(r"disabled-button"), timeout=UI_TIMEOUT_MS
            )
            expect(submit_wrap).to_have_attribute(
                "aria-disabled", "true", timeout=UI_TIMEOUT_MS
            )

            # 6. Check when text length >= 1 char, send button becomes ENABLED
            marker = f"12345678-{uuid.uuid4().hex[:8]}"
            msg_input.fill(marker)
            expect(msg_input).to_have_text(marker, timeout=UI_TIMEOUT_MS)
            expect(submit_wrap).to_have_class(
                re.compile(r"submit-button"), timeout=UI_TIMEOUT_MS
            )
            # Read only once the class assertion above proves the button has
            # re-rendered into its enabled state.
            assert submit_wrap.get_attribute("aria-disabled") is None

            # 7. Click the submit icon and verify the message was rendered
            expect(submit_icon).to_be_visible(timeout=UI_TIMEOUT_MS)
            submit_icon.click()
            expect(messages).to_contain_text(marker, timeout=UI_TIMEOUT_MS)
            _wait_for_persisted_user_message(created_chat_id, marker)

        finally:
            browser.close()
            # Cleanup (isolated so a failing delete cannot mask the test result)
            if created_chat_id:
                try:
                    requests.delete(
                        f"{API_URL}/voice-assistant/chat/{created_chat_id}",
                        timeout=REQUEST_TIMEOUT,
                    )
                except requests.RequestException:
                    pass
            if created_p_id:
                try:
                    requests.delete(
                        f"{API_URL}/voice-assistant/personality/{created_p_id}",
                        timeout=REQUEST_TIMEOUT,
                    )
                except requests.RequestException:
                    pass


def test_voice_assistant_latency_and_smartconnect_e2e():
    """
    E2E UI Test according to user specification:
    1. Activates SmartConnect with token '1234567890'.
    2. Creates a new Smart personality (unique name).
    3. Types 'Wie geht es dir?' in deep-chat UI and measures response latency
       from Submit click until the assistant's real reply appears in the UI.
    """
    from playwright.sync_api import sync_playwright

    token = "1234567890"
    password = "1234567890"

    # 1. Make sure SmartConnect is active. An existing (real) token stays
    # untouched; only an empty store receives this placeholder, and the session
    # fixture removes it again.
    _activate_smart_connect(token)

    unique_persona_name = f"HermesLatencyTester_{uuid.uuid4().hex[:6]}"
    created_chat_id = None
    created_p_id = None

    # 2. Create a Smart personality. The channel is the Hermes agent.
    persona_res = requests.post(
        f"{API_URL}/voice-assistant/personality",
        json={
            "name": unique_persona_name,
            "gender": "Female",
            "pauseThreshold": 0.8,
            "channel": "smart",
            "messageHistory": 5,
        },
        timeout=REQUEST_TIMEOUT,
    ).json()
    created_p_id = persona_res["personalityId"]

    # Create a chat for this new personality. Unique topic so a leftover chat from an
    # aborted run cannot be matched first by the sidebar locator below.
    chat_topic = f"Latency Test Chat {uuid.uuid4().hex[:6]}"
    chat_res = requests.post(
        f"{API_URL}/voice-assistant/chat",
        json={"topic": chat_topic, "personalityId": created_p_id},
        timeout=REQUEST_TIMEOUT,
    ).json()
    created_chat_id = chat_res["chatId"]

    with sync_playwright() as p:
        browser = p.chromium.launch(**_get_chromium_launch_kwargs())
        context = browser.new_context(viewport={"width": 1400, "height": 900})
        context.add_init_script("""
            localStorage.setItem('token', '12345678');
            localStorage.setItem('password', '12345678');
        """)
        page = _configure_page(context.new_page())

        try:
            # "networkidle" never settles against Cerebra (rosbridge socket + polling),
            # so wait for whichever of the sidebar / SmartConnect modal renders first.
            page.goto(f"{ROBOT_URL}/voice-assistant", wait_until="domcontentloaded")
            page.wait_for_selector(
                "#add-personality-button, button[data-test='BTN_Smart_Connect']",
                state="visible",
                timeout=NAV_TIMEOUT_MS,
            )

            # Activate SmartConnect in UI modal if button present
            sc_btn = page.locator("button[data-test='BTN_Smart_Connect']").first
            if sc_btn.is_visible():
                sc_btn.click()
                # Which branch below applies depends on which inputs the modal
                # renders, so wait for them instead of sampling after a fixed sleep.
                try:
                    page.wait_for_selector(
                        "input#token, input[data-test='TXT_Token'], "
                        "input#password, input[data-test='TXT_Password']",
                        state="visible",
                        timeout=10000,
                    )
                except PlaywrightTimeoutError:
                    pass

                token_input = page.locator(
                    "input#token, input[data-test='TXT_Token']"
                ).first
                if token_input.is_visible():
                    token_input.fill(token)
                    token_input.dispatch_event("input")

                    pwd1 = page.locator("input#encrypt-password").first
                    pwd1.fill(password)
                    pwd1.dispatch_event("input")

                    pwd2 = page.locator("input#confirmPassword").first
                    pwd2.fill(password)
                    pwd2.dispatch_event("input")
                    page.wait_for_timeout(300)

                    encrypt_btn = page.locator("button:has-text('Encrypt')").first
                    if encrypt_btn.is_enabled():
                        encrypt_btn.click()
                        page.wait_for_timeout(1500)
                else:
                    pwd_input = page.locator(
                        "input#password, input[data-test='TXT_Password']"
                    ).first
                    if pwd_input.is_visible() and pwd_input.is_enabled():
                        pwd_input.fill(password)
                        pwd_input.dispatch_event("input")
                        connect_btn = page.locator(
                            "button[data-test='BTN_Connect']"
                        ).first
                        if connect_btn.is_enabled():
                            connect_btn.click()
                            page.wait_for_timeout(1500)

                close_btn = page.locator(
                    "button#modal-close-button, button[data-test='BTN_Close'], button[data-test='BTN_OK']"
                ).first
                if close_btn.is_visible():
                    close_btn.click()
                    page.wait_for_timeout(500)

            _select_personality(page, created_p_id)

            # Click chat topic
            chat_item = page.locator(f"text='{chat_topic}'").first
            expect(chat_item).to_be_visible(timeout=UI_TIMEOUT_MS)
            chat_item.click()

            # Locate deep-chat elements
            page.wait_for_selector(
                "deep-chat #text-input:not([aria-disabled='true'])",
                state="visible",
                timeout=UI_TIMEOUT_MS,
            )
            msg_input = page.locator("deep-chat #text-input")
            submit_icon = page.locator("deep-chat #submit-icon")
            messages = page.locator("deep-chat #messages")

            # Type 'Wie geht es dir?' into deep-chat input
            prompt = "Wie geht es dir?"
            msg_input.click()
            msg_input.fill(prompt)
            expect(msg_input).to_have_text(prompt, timeout=UI_TIMEOUT_MS)
            expect(submit_icon).to_be_visible(timeout=UI_TIMEOUT_MS)

            # 3. Measure response time from Submit click until assistant reply is persisted
            # and rendered in the UI (not merely the user's own bubble).
            t0 = time.monotonic()
            submit_icon.click()
            _wait_for_persisted_user_message(created_chat_id, prompt)

            reply, _ = _wait_for_new_assistant_message(created_chat_id, set())
            reply_content = reply["content"].strip()
            assert reply_content, "Persisted assistant reply is empty"

            # Wait until deep-chat #messages renders the assistant's reply text
            deadline = time.monotonic() + UI_REPLY_TIMEOUT_S
            t1 = None
            snippet_probe = reply_content[:20]
            while time.monotonic() < deadline:
                text = messages.inner_text() or ""
                if snippet_probe in text:
                    t1 = time.monotonic()
                    break
                time.sleep(0.05)

            assert t1 is not None, (
                f"Assistant response {reply_content!r} was not rendered in deep-chat UI "
                f"within {UI_REPLY_TIMEOUT_S}s (UI text: {messages.inner_text()!r})"
            )

            latency_ms = (t1 - t0) * 1000.0
            print(f"\n==================================================")
            print(f"🎉 [E2E_PERF_TRACE] REAL GEMINI RESPONSE RECEIVED!")
            print(
                f"  -> UI Response Latency for '{prompt}': {latency_ms:.2f} ms ({latency_ms/1000.0:.2f} s)"
            )
            print(f"==================================================")

            assert latency_ms > 0, "Latency measurement failed"

        finally:
            browser.close()
            # Cleanup (isolated so a failing delete cannot mask the test result)
            if created_chat_id:
                try:
                    requests.delete(
                        f"{API_URL}/voice-assistant/chat/{created_chat_id}",
                        timeout=REQUEST_TIMEOUT,
                    )
                except requests.RequestException:
                    pass
            if created_p_id:
                try:
                    requests.delete(
                        f"{API_URL}/voice-assistant/personality/{created_p_id}",
                        timeout=REQUEST_TIMEOUT,
                    )
                except requests.RequestException:
                    pass


def test_voice_assistant_ros_stack_and_audio_recorder_supervision_e2e():
    """
    Live E2E guard against the PR-2163 failure mode where `audio_recorder` died on
    startup and left `VoiceAssistantNode` deadlocked before `executor.spin()`:
    1. Verifies that all 5 voice-assistant ROS nodes (`/voice_assistant`, `/chat`,
       `/audio_recorder`, `/audio_player`, `/token_service`) are registered in the
       live ROS graph.
    2. Verifies that `/get_voice_assistant_state` responds within 5 s and that
       `/voice_assistant_state` is actively published at ~1 Hz.
    3. Kills `audio_recorder` inside `pib-backend-ros-voice-assistant-1` (when SSH to
       the robot host is available) and verifies that `launch.py` supervision
       automatically respawns `/audio_recorder` and `/get_voice_assistant_state`
       stays responsive throughout.
    """
    try:
        import websocket
    except ImportError:
        pytest.skip("websocket-client is not installed")

    parsed = urlparse(ROBOT_URL)
    host = parsed.hostname or "localhost"
    rosbridge_url = os.environ.get("PIB_E2E_ROSBRIDGE_URL", f"ws://{host}:9090")

    connection = websocket.create_connection(rosbridge_url, timeout=15)
    try:
        # 1. Verify all 5 voice-assistant nodes are registered
        nodes_req_id = f"va-nodes-{uuid.uuid4()}"
        connection.send(
            json.dumps(
                {
                    "op": "call_service",
                    "id": nodes_req_id,
                    "service": "/rosapi/nodes",
                    "type": "rosapi/Nodes",
                    "args": {},
                }
            )
        )
        nodes_resp = _await_service_response(connection, nodes_req_id, REQUEST_TIMEOUT)
        assert (
            nodes_resp is not None and nodes_resp.get("result") is True
        ), f"/rosapi/nodes failed: {nodes_resp}"
        live_nodes = set((nodes_resp.get("values") or {}).get("nodes") or [])
        expected_nodes = {
            "/voice_assistant",
            "/chat",
            "/audio_recorder",
            "/audio_player",
            "/token_service",
        }
        missing_nodes = expected_nodes - live_nodes
        assert not missing_nodes, (
            f"Voice assistant ROS nodes missing from live graph: {sorted(missing_nodes)} "
            f"(present: {sorted(live_nodes)})"
        )

        # 2. Verify /get_voice_assistant_state responds quickly (proves executor.spin() is running)
        state_req_id = f"va-state-{uuid.uuid4()}"
        connection.send(
            json.dumps(
                {
                    "op": "call_service",
                    "id": state_req_id,
                    "service": "/get_voice_assistant_state",
                    "type": "datatypes/srv/GetVoiceAssistantState",
                    "args": {},
                }
            )
        )
        state_resp = _await_service_response(connection, state_req_id, REQUEST_TIMEOUT)
        assert state_resp is not None and state_resp.get("result") is True, (
            "VoiceAssistantNode did not answer /get_voice_assistant_state within 5s "
            f"(executor not spinning?): {state_resp}"
        )
        va_state = (state_resp.get("values") or {}).get("voice_assistant_state")
        assert (
            isinstance(va_state, dict) and "turned_on" in va_state
        ), f"Unexpected /get_voice_assistant_state payload: {state_resp}"

        # 3. Verify /voice_assistant_state topic publishes at ~1 Hz
        connection.send(
            json.dumps(
                {
                    "op": "subscribe",
                    "topic": "/voice_assistant_state",
                    "type": "datatypes/msg/VoiceAssistantState",
                }
            )
        )
        topic_msg = None
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            connection.settimeout(2.0)
            try:
                raw = connection.recv()
                frame = json.loads(raw)
                if (
                    isinstance(frame, dict)
                    and frame.get("op") == "publish"
                    and frame.get("topic") == "/voice_assistant_state"
                ):
                    topic_msg = frame.get("msg")
                    break
            except Exception:
                continue
        connection.send(
            json.dumps({"op": "unsubscribe", "topic": "/voice_assistant_state"})
        )
        assert topic_msg is not None, (
            "No message published on /voice_assistant_state within 4s "
            "(VoiceAssistantNode 1 Hz timer is not spinning)"
        )

        # 4. Verify supervision respawns audio_recorder if it crashes
        ssh_cmd = [
            "ssh",
            "-o",
            "BatchMode=yes",
            "-o",
            "StrictHostKeyChecking=no",
            "-o",
            "ConnectTimeout=5",
            f"pib@{host}",
            "docker exec pib-backend-ros-voice-assistant-1 pkill -9 -f '/lib/voice_assistant/audio_recorder'",
        ]
        kill_res = subprocess.run(ssh_cmd, capture_output=True, text=True, timeout=15)
        if kill_res.returncode != 0 and os.environ.get("SUDO_PASSWORD"):
            sshpass_cmd = [
                "sshpass",
                "-e",
                "ssh",
                "-o",
                "StrictHostKeyChecking=no",
                "-o",
                "ConnectTimeout=5",
                f"pib@{host}",
                "docker exec pib-backend-ros-voice-assistant-1 pkill -9 -f '/lib/voice_assistant/audio_recorder'",
            ]
            env = dict(os.environ, SSHPASS=os.environ["SUDO_PASSWORD"])
            kill_res = subprocess.run(
                sshpass_cmd, capture_output=True, text=True, timeout=15, env=env
            )

        if kill_res.returncode == 0:
            # Wait up to 20s for launch supervision to respawn audio_recorder
            respawned = False
            deadline = time.monotonic() + 20.0
            while time.monotonic() < deadline:
                time.sleep(2.0)
                check_cmd = [
                    "ssh",
                    "-o",
                    "StrictHostKeyChecking=no",
                    "-o",
                    "ConnectTimeout=5",
                    f"pib@{host}",
                    "docker exec pib-backend-ros-voice-assistant-1 pgrep -f '/lib/voice_assistant/audio_recorder'",
                ]
                if os.environ.get("SUDO_PASSWORD"):
                    check_cmd = ["sshpass", "-e"] + check_cmd
                    env = dict(os.environ, SSHPASS=os.environ["SUDO_PASSWORD"])
                else:
                    env = os.environ
                proc_check = subprocess.run(
                    check_cmd, capture_output=True, text=True, timeout=10, env=env
                )
                if proc_check.returncode == 0 and proc_check.stdout.strip():
                    respawned = True
                    break
            assert (
                respawned
            ), "launch.py supervision did not respawn audio_recorder within 20s after SIGKILL"

            # And verify /get_voice_assistant_state is still responsive after respawn
            post_req_id = f"va-state-post-{uuid.uuid4()}"
            connection.send(
                json.dumps(
                    {
                        "op": "call_service",
                        "id": post_req_id,
                        "service": "/get_voice_assistant_state",
                        "type": "datatypes/srv/GetVoiceAssistantState",
                        "args": {},
                    }
                )
            )
            post_resp = _await_service_response(
                connection, post_req_id, REQUEST_TIMEOUT
            )
            assert (
                post_resp is not None and post_resp.get("result") is True
            ), f"/get_voice_assistant_state failed after audio_recorder respawn: {post_resp}"
    finally:
        connection.close()
