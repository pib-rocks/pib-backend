"""SOUL.md materialization tests.

The old template appended a "## Verfuegbare MCP-Werkzeuge (pib_mcp_server)"
section. It is gone, and a stored text that still carries it must not reach the
file: the assertions that pinned the section are replaced by assertions that it
is absent.

PR-2418: the file text comes from ``pib_hermes_config.compose_soul_text``, the
same call ``hermes_daemon.ensure_profile_home`` makes.

PR-2424: a non-empty description is the personality's own identity and reaches
the file verbatim, with the robot body description appended. The templated
``Du bist der humanoide Roboter <name>.`` line is seeded only for a blank text,
so a custom identity is never overridden by a fixed prefix.
"""

import os

import pytest

from pib_hermes_config import (
    MCP_TOOLS,
    MCP_TOOLS_SOUL_SECTION,
    build_default_soul_text,
    compose_soul_text,
    strip_mcp_tools_soul_section,
)
from pib_hermes_config.channel import ROBOT_CONTEXT_INSTRUCTION
from service.soul_service import soul_path_for, write_soul, read_soul

ROBOT_CONTEXT = (
    "Body (centidegrees: 1 = 0.01 degree). Head: turn_head_motor -9000..9000."
)


def _legacy_soul_with_mcp_section(
    personality_name: str, custom_description: str | None = None
) -> str:
    """A SOUL exactly as the template generated it while it advertised the tools."""
    text = build_default_soul_text(personality_name, custom_description)
    return text.rstrip("\n") + "\n\n" + MCP_TOOLS_SOUL_SECTION.strip() + "\n"


def test_soul_path_is_inside_the_personality_profile(tmp_path, monkeypatch):
    monkeypatch.setenv("PIB_HERMES_PROFILES_DIR", str(tmp_path))
    p = soul_path_for("abc-123")
    assert p == os.path.join(str(tmp_path), "pib_abc-123", "SOUL.md")


def test_soul_path_defaults_to_the_shared_mount(monkeypatch):
    monkeypatch.delenv("PIB_HERMES_PROFILES_DIR", raising=False)
    assert soul_path_for("abc-123") == (
        "/home/pib/.hermes/profiles/pib_abc-123/SOUL.md"
    )


def test_write_then_read_roundtrip(tmp_path, monkeypatch):
    monkeypatch.setenv("PIB_HERMES_PROFILES_DIR", str(tmp_path))
    written = write_soul("abc-123", "Du bist pib.", robot_context="")
    # PR-2424: a non-empty description is the personality's own identity, so the
    # file is exactly that text and no fixed robot line is prepended.
    assert written == compose_soul_text(
        soul_text="Du bist pib.", personality_name="pib", robot_context=""
    )
    assert written == "Du bist pib.\n"
    assert "Du bist der humanoide Roboter pib." not in written
    assert written.endswith("Du bist pib.\n")
    assert read_soul("abc-123") == written


def test_a_custom_identity_is_written_verbatim(tmp_path, monkeypatch):
    """The regression: a custom description must not be wrapped in a fixed line.

    ``personality_service`` used to send every description through the template,
    so "Du bist Zaphod." became "Du bist der humanoide Roboter <name>.\\n\\nDu bist
    Zaphod." — the fixed prefix overrode the personality the user had written,
    while the Direct transport passed the same text through unchanged.
    """
    monkeypatch.setenv("PIB_HERMES_PROFILES_DIR", str(tmp_path))
    custom = "Du bist Zaphod, ein humanoider Roboter mit zwei Köpfen."

    written = write_soul("abc-123", custom, personality_name="jb3", robot_context="")

    assert written == custom + "\n"
    assert written.startswith("Du bist Zaphod, ein humanoider Roboter")
    assert "Du bist der humanoide Roboter jb3." not in written
    assert read_soul("abc-123") == written


def test_written_soul_equals_the_daemons_composition_with_robot_context(
    tmp_path, monkeypatch
):
    """The regression: an API edit must not strip what the daemon writes (PR-2418)."""
    monkeypatch.setenv("PIB_HERMES_PROFILES_DIR", str(tmp_path))
    description = build_default_soul_text("Eva", "Sei freundlich.").strip()

    written = write_soul(
        "abc-123",
        description,
        personality_name="Eva",
        robot_context=ROBOT_CONTEXT,
    )

    # Exactly what hermes_daemon.ensure_profile_home writes for the same input.
    daemon_text = compose_soul_text(
        soul_text=description,
        personality_name="Eva",
        robot_context=ROBOT_CONTEXT,
    )
    assert written == daemon_text
    assert written == build_default_soul_text(
        "Eva", "Sei freundlich.", robot_context=ROBOT_CONTEXT
    )
    assert ROBOT_CONTEXT_INSTRUCTION in written
    assert ROBOT_CONTEXT in written
    assert read_soul("abc-123") == written


def test_rewriting_a_composed_soul_does_not_stack_the_robot_context(
    tmp_path, monkeypatch
):
    """The editor hands the whole file back; composing it again must be a no-op."""
    monkeypatch.setenv("PIB_HERMES_PROFILES_DIR", str(tmp_path))
    first = write_soul(
        "abc-123",
        "Sei freundlich.",
        personality_name="Eva",
        robot_context=ROBOT_CONTEXT,
    )
    second = write_soul(
        "abc-123", first, personality_name="Eva", robot_context=ROBOT_CONTEXT
    )

    assert second == first
    assert second.count(ROBOT_CONTEXT_INSTRUCTION) == 1
    assert second.count(ROBOT_CONTEXT) == 1
    # PR-2424: the stored identity stays the custom one; no robot line is added.
    assert second.startswith("Sei freundlich.")
    assert "Du bist der humanoide Roboter Eva." not in second


def test_write_blank_seeds_default_template_and_returns_content(tmp_path, monkeypatch):
    monkeypatch.setenv("PIB_HERMES_PROFILES_DIR", str(tmp_path))
    written = write_soul("abc-123", "", personality_name="Eva", robot_context="")
    expected = build_default_soul_text("Eva")
    assert written == expected
    assert read_soul("abc-123") == expected
    assert "Du bist der humanoide Roboter Eva." in written
    # No tool prose in a seeded SOUL; the agent reads the tools from the MCP
    # server. This replaces an assertion that pinned the removed section.
    assert "MCP-Werkzeuge" not in written
    for tool, _description in MCP_TOOLS:
        assert tool not in written


def test_write_strips_a_stored_text_that_still_carries_the_mcp_section(
    tmp_path, monkeypatch
):
    """A description saved under the old template must come out cleaned."""
    monkeypatch.setenv("PIB_HERMES_PROFILES_DIR", str(tmp_path))
    legacy = _legacy_soul_with_mcp_section("Eva", "Sei freundlich.")

    written = write_soul("abc-123", legacy, personality_name="Eva", robot_context="")

    assert written == build_default_soul_text("Eva", "Sei freundlich.")
    assert read_soul("abc-123") == written
    assert "MCP-Werkzeuge" not in written
    assert MCP_TOOLS_SOUL_SECTION.strip() not in written
    for tool, _description in MCP_TOOLS:
        assert tool not in written
    assert strip_mcp_tools_soul_section(written) == written


def test_robot_context_is_read_from_the_apis_own_motor_table(tmp_path, monkeypatch):
    """Without an explicit context the write uses the API's motion model text."""
    from service import motion_model_service

    monkeypatch.setenv("PIB_HERMES_PROFILES_DIR", str(tmp_path))
    monkeypatch.setattr(
        motion_model_service, "get_motion_model", lambda: {"prompt": ROBOT_CONTEXT}
    )

    written = write_soul("abc-123", "Sei freundlich.", personality_name="Eva")

    assert ROBOT_CONTEXT in written
    assert ROBOT_CONTEXT_INSTRUCTION in written


def test_a_missing_motion_model_still_writes_a_complete_soul(tmp_path, monkeypatch):
    from service import motion_model_service

    monkeypatch.setenv("PIB_HERMES_PROFILES_DIR", str(tmp_path))

    def _broken():
        raise RuntimeError("motor table unavailable")

    monkeypatch.setattr(motion_model_service, "get_motion_model", _broken)

    written = write_soul("abc-123", "Sei freundlich.", personality_name="Eva")

    # PR-2424: a custom identity is written verbatim; the missing robot
    # description only costs the appended motion model, not the identity.
    assert written == "Sei freundlich.\n"
    assert ROBOT_CONTEXT_INSTRUCTION not in written


def test_read_missing_returns_empty(tmp_path, monkeypatch):
    monkeypatch.setenv("PIB_HERMES_PROFILES_DIR", str(tmp_path))
    assert read_soul("nope") == ""
