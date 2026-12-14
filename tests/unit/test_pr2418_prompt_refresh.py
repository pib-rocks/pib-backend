"""PR-2418: an edited SOUL.md / MEMORY.md reaches the warm Hermes agent.

Hermes builds a session's system prompt from ``SOUL.md`` and
``memories/MEMORY.md`` and then keeps it verbatim, so a warm agent built before
an edit would answer with the old text forever. The daemon now

* fingerprints both files into ``_agent_for_chat``'s cache key, so an edit
  rebuilds only that personality's agent and an unchanged turn keeps hitting the
  cache, and
* records a Hermes prompt-refresh epoch in the profile's store, through the same
  writable persistence handle the agent is built with, so a session continuing
  on an agent that was NOT rebuilt rebuilds its frozen prompt once.

The stand-in agent below speaks the interface Hermes' ``agent/prompt_refresh.py``
uses: it reads ``persistence.sessions.prompt_refresh_epoch(session_id)`` (through
``agent_interface``) and rebuilds its cached prompt when the requested epoch is
newer than the one its prompt was built at. That interface, not an internal, is
what the daemon has to satisfy.
"""

from __future__ import annotations

import pathlib
import sys
import types
from unittest.mock import patch

import pytest

from public_api_client import hermes_daemon as hd

SETTINGS = ("pib,vision", "terminal,file", 4, "model-a", "provider-a", None, True)


class _FakeSessions:
    """``sessions`` repository of a Hermes persistence handle (the verbs PR-2418 uses)."""

    def __init__(self):
        self.profile_epoch = 0
        self.session_epochs: dict[str, int] = {}
        self.requests: list[str | None] = []

    def request_prompt_refresh(self, session_id=None):
        self.profile_epoch += 1
        self.requests.append(session_id)
        if session_id:
            self.session_epochs[session_id] = self.profile_epoch
        return self.profile_epoch

    def prompt_refresh_epoch(self, session_id):
        return max(self.profile_epoch, self.session_epochs.get(session_id, 0))


class _FakeStateMeta:
    def __init__(self):
        self.values: dict[str, str] = {}

    def get(self, key):
        return self.values.get(key)

    def set(self, key, value):
        self.values[key] = value


class _FakePersistence:
    """A writable Hermes store handle: the refresh epoch and the prompt fingerprint."""

    def __init__(self):
        self.sessions = _FakeSessions()
        self.state_meta = _FakeStateMeta()
        self.read_only = False
        self.closed = 0

    def close(self):
        self.closed += 1


def _home(tmp_path, name="pib_one", soul="Du bist der humanoide Roboter Ada.\n"):
    home = tmp_path / name
    (home / "memories").mkdir(parents=True, exist_ok=True)
    if soul is not None:
        (home / "SOUL.md").write_text(soul, encoding="utf-8")
    return str(home)


def _profile_settings(monkeypatch):
    monkeypatch.setattr(
        "public_api_client.hermes_agent_client.profile_hermes_settings",
        lambda *a, **k: (SETTINGS[3], SETTINGS[4], SETTINGS[5], ()),
    )
    monkeypatch.setattr(
        "public_api_client.hermes_agent_client.profile_tool_calling_enabled",
        lambda *a, **k: True,
    )


@pytest.fixture()
def stores(monkeypatch):
    """One fake Hermes store per profile home, handed out by the daemon's opener."""
    by_home: dict[str, _FakePersistence] = {}

    def open_for(home):
        return by_home.setdefault(str(home), _FakePersistence())

    monkeypatch.setattr(hd, "_open_prompt_persistence", open_for)
    monkeypatch.setattr(hd, "_shared_session_db", lambda: _FakeSessionDB())
    hd.clear_agent_cache()
    yield by_home
    hd.clear_agent_cache()
    hd._agent_cache.clear()


class _FakeSessionDB:
    """The daemon's own history store; it carries no prompt_refresh_epoch.

    Mirrors ``hermes_state.SessionDB``: any name it does not carry raises
    ``AttributeError`` rather than answering.
    """

    def __init__(self):
        self.reopened: list[str] = []

    def __getattr__(self, name):
        raise AttributeError(
            f"hermes_state.SessionDB has no attribute {name!r}: it carries only the "
            "methods the plugin guide lists; use the storage interface instead"
        )

    def get_resume_conversations(self, session_id):
        return [], []

    def reopen_session(self, session_id):
        self.reopened.append(session_id)


def test_the_deprecated_session_store_alone_cannot_supply_the_epoch(stores):
    """The regression: the epoch is only readable through the writer handle."""
    store = stores.setdefault("h", _FakePersistence())
    store.sessions.request_prompt_refresh()

    class _AgentWithOnlyTheSessionStore:
        session_id = "pib_chat_x"
        persistence = None
        _session_db = _FakeSessionDB()

    assert hd.prompt_refresh_epoch_for_agent(_AgentWithOnlyTheSessionStore()) == 0

    class _AgentWithTheWriterHandle:
        session_id = "pib_chat_x"
        persistence = store
        _session_db = _FakeSessionDB()

    assert hd.prompt_refresh_epoch_for_agent(_AgentWithTheWriterHandle()) == 1


@pytest.fixture(autouse=True)
def fake_hermes_home_override(monkeypatch):
    """``hermes_home_scope`` needs the override API; these tests run without Hermes."""
    from contextvars import ContextVar

    current = ContextVar("test_hermes_home", default="/tmp/hermes-home")
    module = types.ModuleType("hermes_constants")
    module.get_hermes_home = current.get
    module.set_hermes_home_override = current.set
    module.reset_hermes_home_override = current.reset
    monkeypatch.setitem(sys.modules, "hermes_constants", module)


@pytest.fixture()
def settings(monkeypatch):
    _profile_settings(monkeypatch)


def _agent_cls(home: str, created: list):
    """An agent that rebuilds its frozen prompt when a newer refresh epoch is asked.

    This is the shape of Hermes' ``refresh_warm_prompt``: the epoch comes from
    the store handle the agent was constructed with (``persistence``), and the
    prompt is re-read from the profile's files when the epoch moved.
    """

    class _Agent:
        def __init__(self, **kwargs):
            self.kwargs = kwargs
            self.persistence = kwargs.get("persistence")
            self._session_db = kwargs.get("session_db")
            self.session_id = kwargs.get("session_id")
            self._cached_system_prompt = None
            self._prompt_refresh_epoch = 0
            self.prompts: list[str] = []
            self.closed = False
            created.append(self)

        def reset_session_state(self, **_kwargs):
            pass

        def close(self):
            self.closed = True

        def _soul(self) -> str:
            path = pathlib.Path(home) / "SOUL.md"
            memory = pathlib.Path(home) / "memories" / "MEMORY.md"
            soul = path.read_text(encoding="utf-8") if path.is_file() else ""
            remembered = memory.read_text(encoding="utf-8") if memory.is_file() else ""
            return f"{soul}--memory--\n{remembered}"

        def _requested_epoch(self) -> int:
            handle = self.persistence
            if handle is None or self._session_db is None or not self.session_id:
                return 0
            return handle.sessions.prompt_refresh_epoch(self.session_id)

        def run_conversation(
            self, user_message, conversation_history=None, stream_callback=None
        ):
            epoch = self._requested_epoch()
            if self._cached_system_prompt is None:
                self._cached_system_prompt = self._soul()
                self._prompt_refresh_epoch = epoch
            elif epoch > self._prompt_refresh_epoch:
                # The refresh: current files, the new epoch stamped, once.
                self._cached_system_prompt = self._soul()
                self._prompt_refresh_epoch = epoch
            self.prompts.append(self._cached_system_prompt)
            return {"final_response": self._cached_system_prompt}

    return _Agent


def _build(home: str, created: list, provider_key="key-1"):
    return hd._agent_for_chat(
        "chat-1",
        SETTINGS[0],
        SETTINGS[1],
        SETTINGS[2],
        _agent_cls(home, created),
        provider_key,
    )


# --- fingerprint ---------------------------------------------------------------


def test_fingerprint_is_stable_for_an_unchanged_home(tmp_path):
    home = _home(tmp_path)

    assert hd.prompt_source_fingerprint(home) == hd.prompt_source_fingerprint(home)


def test_fingerprint_changes_when_the_soul_changes_keeping_its_size(tmp_path):
    home = _home(tmp_path, soul="AAAA\n")
    before = hd.prompt_source_fingerprint(home)

    (pathlib.Path(home) / "SOUL.md").write_text("BBBB\n", encoding="utf-8")

    assert hd.prompt_source_fingerprint(home) != before


def test_fingerprint_changes_when_memory_is_created_edited_and_removed(tmp_path):
    home = _home(tmp_path)
    memory = pathlib.Path(home) / "memories" / "MEMORY.md"
    without_memory = hd.prompt_source_fingerprint(home)
    assert hd.prompt_source_fingerprint(home) == without_memory

    memory.write_text("erste Erinnerung\n", encoding="utf-8")
    created = hd.prompt_source_fingerprint(home)
    assert created != without_memory

    memory.write_text("zweite Erinnerung\n", encoding="utf-8")
    edited = hd.prompt_source_fingerprint(home)
    assert edited != created

    memory.unlink()
    assert hd.prompt_source_fingerprint(home) == without_memory


def test_fingerprint_of_a_missing_profile_home_is_stable(tmp_path):
    missing = str(tmp_path / "nope")

    assert hd.prompt_source_fingerprint(missing) == hd.prompt_source_fingerprint(
        missing
    )


# --- cache key -----------------------------------------------------------------


def test_unchanged_turn_hits_the_cache_and_requests_no_refresh(
    tmp_path, monkeypatch, stores, settings
):
    home = _home(tmp_path)
    monkeypatch.setattr(hd, "_current_home_key", lambda: home)
    created: list = []

    first = _build(home, created)
    second = _build(home, created)

    assert second is first
    assert len(created) == 1
    assert stores[home].sessions.requests == []
    assert stores[home].sessions.profile_epoch == 0
    # The first agent records the fingerprint it was built over, so the next
    # unchanged turn has something to compare against.
    assert (
        stores[home].state_meta.get(hd.PROMPT_FINGERPRINT_META_KEY) == first.fingerprint
    )


def test_edited_soul_rebuilds_only_that_personalitys_agent(
    tmp_path, monkeypatch, stores, settings
):
    one = _home(tmp_path, "pib_one")
    two = _home(tmp_path, "pib_two", soul="Du bist der humanoide Roboter Bob.\n")
    created: list = []
    current = {"home": one}
    monkeypatch.setattr(hd, "_current_home_key", lambda: current["home"])

    one_first = _build(one, created)
    current["home"] = two
    two_first = _build(two, created)
    assert (one_first.agent.closed, two_first.agent.closed) == (False, False)

    (pathlib.Path(one) / "SOUL.md").write_text(
        "Du bist der humanoide Roboter Ada. Sei freundlich.\n", encoding="utf-8"
    )
    current["home"] = one
    one_second = _build(one, created)

    assert one_second is not one_first
    assert one_first.agent.closed is True
    assert len(created) == 3
    # Only the edited home asked for a refresh, exactly once.
    assert stores[one].sessions.requests == [None]
    assert stores[two].sessions.requests == []
    # The other personality's warm agent is untouched.
    current["home"] = two
    assert _build(two, created) is two_first
    assert two_first.agent.closed is False


def test_edited_memory_rebuilds_the_agent_and_requests_a_refresh(
    tmp_path, monkeypatch, stores, settings
):
    home = _home(tmp_path)
    monkeypatch.setattr(hd, "_current_home_key", lambda: home)
    created: list = []

    first = _build(home, created)
    (pathlib.Path(home) / "memories" / "MEMORY.md").write_text(
        "Der Nutzer heisst Juergen.\n", encoding="utf-8"
    )
    second = _build(home, created)

    assert second is not first
    assert first.agent.closed is True
    assert stores[home].sessions.requests == [None]


def test_a_model_change_is_not_reported_as_a_prompt_change(
    tmp_path, monkeypatch, stores, settings
):
    """A different runtime rebuilds for its own reason; it is not a prompt refresh."""
    home = _home(tmp_path)
    monkeypatch.setattr(hd, "_current_home_key", lambda: home)
    created: list = []

    _build(home, created)
    models = iter([("model-b", "provider-a", None, ())])
    monkeypatch.setattr(
        "public_api_client.hermes_agent_client.profile_hermes_settings",
        lambda *a, **k: next(models),
    )
    _build(home, created)

    assert len(created) == 2
    assert stores[home].sessions.requests == []


# --- the refresh the daemon requests -------------------------------------------


def test_the_daemon_builds_the_agent_with_the_store_handle_it_refreshes(
    tmp_path, monkeypatch, stores, settings
):
    """Without this handle Hermes' agent_interface sees no epoch (the regression)."""
    home = _home(tmp_path)
    monkeypatch.setattr(hd, "_current_home_key", lambda: home)
    created: list = []

    cached = _build(home, created)

    assert created[0].kwargs["persistence"] is stores[home]
    assert cached.persistence is stores[home]


def test_an_agent_that_survived_the_edit_rebuilds_its_frozen_prompt(
    tmp_path, monkeypatch, stores, settings
):
    """An existing session keeps running on its agent; the epoch must reach it."""
    home = _home(tmp_path)
    monkeypatch.setattr(hd, "_current_home_key", lambda: home)
    created: list = []

    cached = _build(home, created)
    agent = cached.agent
    agent.session_id = hd.session_id_for_chat("chat-existing")
    assert agent.run_conversation("hallo")["final_response"].startswith(
        "Du bist der humanoide Roboter Ada."
    )
    assert hd.prompt_refresh_epoch_for_agent(agent) == 0

    # The edit lands; the agent is NOT rebuilt (a session already holds it).
    (pathlib.Path(home) / "SOUL.md").write_text(
        "Du bist der humanoide Roboter Ada. Sei freundlich.\n", encoding="utf-8"
    )
    epoch = hd.request_prompt_refresh(home, reason="test", handle=stores[home])
    assert epoch == 1

    # The turn after the refresh sees the newer epoch and rebuilds once.
    reply = agent.run_conversation("und weiter")["final_response"]
    assert "Sei freundlich." in reply
    assert hd.prompt_refresh_epoch_for_agent(agent) == epoch
    # Already applied: the next turn reuses the rebuilt prompt verbatim.
    assert agent.run_conversation("noch eins")["final_response"] == reply


def test_prompt_refresh_epoch_is_zero_without_a_store_or_a_session(
    tmp_path, monkeypatch, stores
):
    class _Bare:
        session_id = "pib_chat_x"

    assert hd.prompt_refresh_epoch_for_agent(_Bare()) == 0

    class _NoSession:
        persistence = stores.setdefault("h", _FakePersistence())

    assert hd.prompt_refresh_epoch_for_agent(_NoSession()) == 0


def test_prompt_refresh_epoch_reads_the_writer_handle_beside_the_store(
    tmp_path, stores
):
    """One shape Hermes accepts: a writer's persistence handle beside a store."""
    store = stores.setdefault("h", _FakePersistence())
    store.sessions.request_prompt_refresh()

    class _Agent:
        session_id = "pib_chat_x"
        persistence = store
        _session_db = object()

    assert hd.prompt_refresh_epoch_for_agent(_Agent()) == 1


def test_a_read_only_handle_does_not_supply_the_epoch(stores):
    store = _FakePersistence()
    store.read_only = True
    store.sessions.request_prompt_refresh()

    class _Agent:
        session_id = "pib_chat_x"
        persistence = store
        _session_db = object()

    assert hd.prompt_refresh_epoch_for_agent(_Agent()) == 0


def test_a_failing_refresh_write_does_not_break_the_turn(tmp_path, monkeypatch, stores):
    home = _home(tmp_path)
    store = stores.setdefault(home, _FakePersistence())

    def _refuse(session_id=None):
        raise RuntimeError("database is locked")

    monkeypatch.setattr(store.sessions, "request_prompt_refresh", _refuse)

    assert hd.request_prompt_refresh(home, reason="test", handle=store) == 0


def test_an_edit_while_no_agent_was_warm_is_still_refreshed(
    tmp_path, monkeypatch, stores, settings
):
    """A daemon restart must not hide an edit that landed while it was down."""
    home = _home(tmp_path)
    monkeypatch.setattr(hd, "_current_home_key", lambda: home)
    created: list = []

    _build(home, created)
    stored_fingerprint = stores[home].state_meta.get(hd.PROMPT_FINGERPRINT_META_KEY)
    assert stored_fingerprint

    # A new daemon process: no warm agent, the same profile store.
    hd.clear_agent_cache()
    (pathlib.Path(home) / "SOUL.md").write_text(
        "Du bist der humanoide Roboter Ada. Neu.\n", encoding="utf-8"
    )
    _build(home, created)

    assert stores[home].sessions.requests == [None]
    assert stores[home].state_meta.get(hd.PROMPT_FINGERPRINT_META_KEY) != (
        stored_fingerprint
    )
    # And the refreshed fingerprint makes the following unchanged turn quiet.
    _build(home, created)
    assert stores[home].sessions.requests == [None]


# --- a real turn ---------------------------------------------------------------


def test_a_turn_after_an_edit_answers_with_the_new_soul(
    tmp_path, monkeypatch, stores, settings
):
    """End to end through the daemon's turn path, one warm agent per personality."""
    home = _home(tmp_path)
    monkeypatch.setenv("PIB_HERMES_PROFILE_FACTORY", "filesystem")
    created: list = []
    module = types.ModuleType("run_agent")
    module.AIAgent = _agent_cls(home, created)
    monkeypatch.setattr(hd, "in_process_available", lambda: True)
    monkeypatch.setattr(hd, "ensure_hermes_source_on_path", lambda: None)
    monkeypatch.setattr(hd, "_ensure_mcp_tools_discovered", lambda: None)
    monkeypatch.setattr(
        hd, "_sync_provider_capabilities_to_agent", lambda *a, **k: None
    )
    monkeypatch.setattr(
        hd, "planned_provider_request_fields", lambda *a, **k: frozenset()
    )
    monkeypatch.setattr(
        hd, "_harvest_provider_refusals_from_agent", lambda *a, **k: None
    )
    monkeypatch.setattr(
        "public_api_client.hermes_agent_client.provider_key_for_turn", lambda: "k"
    )
    monkeypatch.setattr(hd, "_current_home_key", lambda: home)
    monkeypatch.setattr(
        "public_api_client.hermes_agent_client.ensure_profile", lambda pid: home
    )

    with patch.dict(sys.modules, {"run_agent": module}):
        first = hd.run_turn_in_process("hallo", "chat-1", personality_id="one")
        (pathlib.Path(home) / "SOUL.md").write_text(
            "Du bist der humanoide Roboter Ada. Nach dem Edit.\n", encoding="utf-8"
        )
        second = hd.run_turn_in_process("und weiter", "chat-1", personality_id="one")

    assert first.startswith("Du bist der humanoide Roboter Ada.")
    assert "Nach dem Edit." in second
    assert len(created) == 2
