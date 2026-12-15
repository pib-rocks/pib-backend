"""Shared, dependency-free resolution of the Hermes profiles location.

Two separately deployed processes touch the same files: the Flask API writes a
personality's ``SOUL.md`` and the ROS voice assistant runs the agent that reads
it. They run in different containers, so the directory only lines up when both
resolve it identically and the host directory is bind-mounted into both at that
same path. If the two ever disagree, the API keeps reporting success while the
agent reads a file nobody writes.

``PIB_HERMES_PROFILES_DIR`` and ``DEFAULT_PROFILES_DIR`` must therefore stay in
sync with the bind mounts in ``docker-compose.yaml``.
"""

import logging
import os
import re
from typing import NamedTuple

DEFAULT_PROFILES_DIR = "/home/pib/.hermes/profiles"
PROFILES_DIR_ENV = "PIB_HERMES_PROFILES_DIR"
PROFILE_PREFIX = "pib_"
SOUL_FILENAME = "SOUL.md"
DEFAULT_SOUL = "Du bist pib, ein humanoider Roboter."
PROFILE_DIR_MODE = 0o700
SOUL_FILE_MODE = 0o644
ENV_FILE_MODE = 0o600

# Permanent Hermes LLM pin. Kept in sync with hermes_agent_client and setup-pib.sh.
DEFAULT_HERMES_MODEL = "gemini-3.8-flash"
DEFAULT_HERMES_LITE_MODEL = "gemini-3.5-flash-lite"
DEFAULT_HERMES_PROVIDER = "gemini"
# Seeded into agent.reasoning_effort only when that key is absent and no
# personality value is being applied. Hermes reads the agent block; a
# root-level reasoning_effort is ignored.
# Thinking off by default (PR-2039): Gemini Flash spent 300-1000 thought tokens per
# request in a tool loop, which dominated the turn latency on the robot.
DEFAULT_REASONING_EFFORT = "none"
DEFAULT_MAX_TOKENS = 1024
DEFAULT_TEMPERATURE = 0.3

# PR-2053: Hermes tool_search (tier 1) hides MCP/plugin tools behind tool_search /
# tool_describe / tool_call. Measured on the test robot 2026-10-25: 20 tools deferred
# (~1534 prompt tokens saved) but every tool use then costs an extra model round trip
# (0.6-2.3 s each). Personality profiles therefore pin tool_search off so robot
# tools stay eager; the trade-off is ~1.5k more prompt tokens per turn.
# PR-2103: after tighter MCP schemas and dropping MCP resource/prompt utilities from
# chat, tool_search stays off — one robot tool turn still costs an extra round trip
# and measured 0.6-2.3 s each, which dominates voice latency.
PROFILE_TOOL_SEARCH_ENABLED = "off"
PROFILE_TOOL_SEARCH_CONFIG = {
    "tool_search": {"enabled": PROFILE_TOOL_SEARCH_ENABLED},
}

# PR-2071: bump when the profile writer (_ensure_mcp_servers_pib) changes shape.
# PR-2103: mcp_servers.pib.tools.resources/prompts pinned false for chat prompt size.
PROFILE_CONFIG_VERSION_KEY = "config_version"
PROFILE_CONFIG_VERSION = 2

# Upstream vision wrapper in the pinned Hermes package (not patched from this repo).
# tools/vision_tools.py opens its image prompt with the prefix below; a sky-colour
# question that used the camera measured 1,444 output tokens in 4.2 s and the turn
# hit max_iterations_reached(4/4) after 19.5 s on the test robot 2026-10-25.
HERMES_VISION_TOOLS_MODULE = "tools/vision_tools.py"
HERMES_VISION_ANALYZE_PROMPT_PREFIX = (
    "Fully describe and explain everything about this image"
)
HERMES_VISION_ANALYZE_MEASURED_OUTPUT_TOKENS = 1444

# Closed set Hermes accepts for agent.reasoning_effort.
REASONING_EFFORTS = (
    "none",
    "minimal",
    "low",
    "medium",
    "high",
    "xhigh",
    "max",
    "ultra",
)
REASONING_EFFORT_ERROR = (
    "Reasoning effort must be one of: " + ", ".join(REASONING_EFFORTS) + "."
)
# A new personality starts here. NULL on a stored row means unmanaged:
# the profile's existing agent.reasoning_effort is left as it is.
DEFAULT_PERSONALITY_REASONING_EFFORT = "none"

# --- pib provider name -> Hermes provider mapping -------------------------
#
# Source of every value below:
#   * provider names and model ids: the Flask registry/catalogue
#     (``pib_api/flask/provider_registry.py``).
#   * Hermes provider identifiers and the env var each built-in provider reads:
#     the provider plugins shipped with Hermes
#     (https://hermes-agent.nousresearch.com/docs/integrations/providers).
#   * a user-defined route (pib.Cloud): Hermes declares it under
#     ``providers:`` in config.yaml with a ``base_url`` and an optional
#     ``key_env`` (``hermes_cli/config_providers.py``). The base URL comes from
#     the registry's ``Provider.endpoint_base``.
PIB_PROVIDER_GOOGLE = "Google"
PIB_PROVIDER_OPENAI = "OpenAI"
PIB_PROVIDER_ANTHROPIC = "Anthropic"
PIB_PROVIDER_PIB_CLOUD = "pib.Cloud"

HERMES_PROVIDER_GEMINI = "gemini"
HERMES_PROVIDER_OPENAI = "openai"
HERMES_PROVIDER_ANTHROPIC = "anthropic"
#: Slug of a user-defined ``providers:`` entry for pib.Cloud.
HERMES_PROVIDER_PIB_CLOUD = "pib-cloud"

GEMINI_KEY_ENV_VARS = ("GOOGLE_API_KEY", "GEMINI_API_KEY")
OPENAI_KEY_ENV_VARS = ("OPENAI_API_KEY",)
ANTHROPIC_KEY_ENV_VARS = ("ANTHROPIC_API_KEY",)
#: Env var Hermes reads for the custom pib.Cloud route. Written as the entry's
#: ``key_env`` so a pib.Cloud turn can be keyed from the store.
PIB_CLOUD_KEY_ENV_VARS = ("PIB_CLOUD_API_KEY",)

#: Built-in providers Hermes already understands; no ``providers:`` entry needed.
#: User-defined routes that still have a fixed key env (pib.Cloud) are listed
#: here too so ``env_vars_for_provider`` resolves them without a config entry.
BUILTIN_KEY_ENV_VARS: dict[str, tuple[str, ...]] = {
    HERMES_PROVIDER_GEMINI: GEMINI_KEY_ENV_VARS,
    HERMES_PROVIDER_OPENAI: OPENAI_KEY_ENV_VARS,
    HERMES_PROVIDER_ANTHROPIC: ANTHROPIC_KEY_ENV_VARS,
    HERMES_PROVIDER_PIB_CLOUD: PIB_CLOUD_KEY_ENV_VARS,
}


class ProviderMapping(NamedTuple):
    """Hermes settings for one pib provider.

    ``provider`` is the Hermes provider identifier (a built-in name or the key
    of a ``providers:`` entry). ``env_vars`` are the environment variables
    Hermes reads for that provider; empty means the route needs no key.
    ``base_url`` is the custom-route base URL, or None for a built-in provider.
    """

    provider: str
    env_vars: tuple[str, ...]
    base_url: str | None


def _clean_base_url(endpoint_base: object) -> str | None:
    if isinstance(endpoint_base, str) and endpoint_base.strip():
        return endpoint_base.strip().rstrip("/")
    return None


def _provider_slug(name: str) -> str:
    return _UNSAFE.sub("-", name.strip().lower()).strip("-")


def provider_for_profile(
    provider_name: str | None, endpoint_base: object = None
) -> ProviderMapping:
    """Map a pib provider name to its Hermes provider settings.

    ``provider_name`` is the registry ``Provider.name`` (Google, OpenAI,
    Anthropic, pib.Cloud, Local). The Hermes identifier, the key env var names
    and the custom base URL follow the fixed table documented above. An
    unknown provider with an ``endpoint_base`` becomes its own user-defined
    route; an unknown provider without one falls back to the pinned Gemini
    provider.
    """
    name = (provider_name or "").strip()
    base = _clean_base_url(endpoint_base)

    if name in (PIB_PROVIDER_GOOGLE, HERMES_PROVIDER_GEMINI):
        return ProviderMapping(HERMES_PROVIDER_GEMINI, GEMINI_KEY_ENV_VARS, None)
    if name in (PIB_PROVIDER_OPENAI, HERMES_PROVIDER_OPENAI):
        return ProviderMapping(HERMES_PROVIDER_OPENAI, OPENAI_KEY_ENV_VARS, None)
    if name in (PIB_PROVIDER_ANTHROPIC, HERMES_PROVIDER_ANTHROPIC):
        return ProviderMapping(HERMES_PROVIDER_ANTHROPIC, ANTHROPIC_KEY_ENV_VARS, None)
    if name == PIB_PROVIDER_PIB_CLOUD:
        if base is None:
            base = _clean_base_url(
                os.environ.get("PIB_CLOUD_BASE_URL") or "https://api.pib.rocks/v1"
            )
        return ProviderMapping(HERMES_PROVIDER_PIB_CLOUD, PIB_CLOUD_KEY_ENV_VARS, base)

    slug = _provider_slug(name)
    if slug and base:
        return ProviderMapping(slug, (), base)
    return ProviderMapping(DEFAULT_HERMES_PROVIDER, GEMINI_KEY_ENV_VARS, None)


def env_vars_for_provider(
    hermes_provider: str | None, key_env: object = None
) -> tuple[str, ...]:
    """Env var names to place a provider key under, given a config entry.

    Built-in providers have fixed names; a user-defined route states its own
    via ``key_env``. Empty means the provider needs no key.
    """
    names = list(BUILTIN_KEY_ENV_VARS.get(hermes_provider or "", ()))
    if isinstance(key_env, str) and key_env.strip() and key_env.strip() not in names:
        names.append(key_env.strip())
    return tuple(names)


def provider_needs_key(hermes_provider: str | None, key_env: object = None) -> bool:
    """True when Hermes must receive a key from the store for this provider."""
    return bool(env_vars_for_provider(hermes_provider, key_env))


_UNSAFE = re.compile(r"[^A-Za-z0-9_-]")


def profiles_dir() -> str:
    """Directory holding one Hermes profile per pib personality."""
    return os.environ.get(PROFILES_DIR_ENV) or DEFAULT_PROFILES_DIR


def profile_name_for(personality_id: str) -> str:
    """Name of the Hermes profile that hosts this personality."""
    return PROFILE_PREFIX + _UNSAFE.sub("", (personality_id or "").replace(" ", "_"))


def profile_dir_for(personality_id: str) -> str:
    """Absolute path of one personality's Hermes profile directory."""
    return os.path.join(profiles_dir(), profile_name_for(personality_id))


def soul_path_for(personality_id: str) -> str:
    """Absolute path of the SOUL.md belonging to one personality."""
    return os.path.join(profile_dir_for(personality_id), SOUL_FILENAME)


def align_profile_ownership(profile_dir: str) -> None:
    """Hand a profile to whoever owns the profiles directory. Best effort.

    Both writers run as root inside their container, so everything they create is
    root-owned — unreadable for the ``pib`` user that owns the bind-mounted
    profiles directory on the host, and for any consumer running under a
    different uid, which locks an operator out of inspecting or repairing the
    profile. The intended owner is read off the parent directory rather than
    hardcoded to uid 1000, and every failure here is only logged: a personality
    update or a chat turn must never fail over file ownership.
    """
    parent = profiles_dir()
    try:
        intended = os.stat(parent)
    except OSError as exc:
        logging.debug("cannot stat %s to align profile ownership: %s", parent, exc)
        return

    paths = [profile_dir]
    for root, dirnames, filenames in os.walk(profile_dir):
        paths += [os.path.join(root, name) for name in dirnames + filenames]
    can_chown = True
    for path in paths:
        if can_chown:
            try:
                os.chown(path, intended.st_uid, intended.st_gid)
            except OSError as exc:
                can_chown = False
                logging.debug(
                    "could not chown %s to %s:%s: %s",
                    path,
                    intended.st_uid,
                    intended.st_gid,
                    exc,
                )
        try:
            if os.path.isdir(path):
                os.chmod(path, PROFILE_DIR_MODE)
            elif os.path.basename(path) == ".env":
                os.chmod(path, ENV_FILE_MODE)
            elif os.path.basename(path) == SOUL_FILENAME:
                os.chmod(path, SOUL_FILE_MODE)
        except OSError as exc:
            logging.debug("could not set permissions on %s: %s", path, exc)

    if can_chown:
        logging.debug(
            "hermes profile %s now owned by %s:%s",
            profile_dir,
            intended.st_uid,
            intended.st_gid,
        )

    try:
        os.chmod(profile_dir, PROFILE_DIR_MODE)
    except OSError as exc:
        logging.debug(
            "could not chmod %s to %o: %s", profile_dir, PROFILE_DIR_MODE, exc
        )


# The one callable name per tool, as Hermes builds it in
# tools/mcp_tool.py::mcp_prefixed_tool_name: "mcp__" + server + "__" + tool. The
# double underscores are part of the name; no shorter or single-underscore spelling
# is registered.
MCP_TOOL_NAME_PREFIX = "mcp__pib__"


def _manifest_skill_names(variant: str | None = None) -> tuple[str, ...]:
    """Ordered skill list from one capability manifest (default robot variant)."""
    try:
        from pib_capability.manifest import load_manifest
    except ModuleNotFoundError:
        from pib_hermes_config.mcp_tool_text import MCP_TOOL_DESCRIPTIONS

        return tuple(MCP_TOOL_DESCRIPTIONS.keys())

    manifest = load_manifest(variant)
    return tuple(manifest["skills"])


def mcp_tools_for_manifest(variant: str | None = None) -> tuple[tuple[str, str], ...]:
    """(tool, German description) pairs for every skill in the manifest."""
    from pib_hermes_config.mcp_tool_text import description_for_tool

    return tuple(
        (tool, description_for_tool(tool)) for tool in _manifest_skill_names(variant)
    )


# (tool, German one-line description) for the default variant's manifest skills.
MCP_TOOLS = mcp_tools_for_manifest()


def mcp_tool_name(tool: str) -> str:
    """The exact name a model must emit to call one pib FastMCP tool."""
    return MCP_TOOL_NAME_PREFIX + tool


MCP_TOOL_NAMES = tuple(mcp_tool_name(tool) for tool, _ in MCP_TOOLS)


def _build_mcp_tools_soul_section(variant: str | None = None) -> str:
    """Render the SOUL section that teaches the agent its real tool names.

    Generated from the capability manifest skill list and ``mcp_tool_text``,
    because the failure this prevents is a second spelling creeping into the
    prose. A SOUL that offered both ``mcp__pib__list_poses`` and an
    ``mcp_pib_list_poses`` "alias" made gemini-3.5-flash pick the one Hermes
    never registered, and every such turn died as "Model generated invalid tool
    call" after three retries. Exactly one name per tool can be documented here
    by construction.
    """
    lines = [
        "## Verfügbare MCP-Werkzeuge (pib_mcp_server)",
        "",
        "Nutze diese Werkzeuge, um den Roboter wahrzunehmen und zu steuern.",
        "Jede Überschrift ist der vollständige, exakte Funktionsname: rufe ihn",
        "genau so auf, inklusive der doppelten Unterstriche. Kurzformen wie",
        "`list_poses` oder `pib_list_poses` existieren nicht.",
        "",
    ]
    for tool, description in mcp_tools_for_manifest(variant):
        lines += [f"### {mcp_tool_name(tool)}", description, ""]
    return "\n".join(lines).rstrip() + "\n"


# Default-variant section: used to recognise and strip legacy generated blocks.
MCP_TOOLS_SOUL_SECTION = _build_mcp_tools_soul_section()


# Heading line of that section. The umlaut is matched in both spellings, because
# a copy made through tooling that drops it ("Verfuegbare") names the same block
# and has to be removed just like the generated one.
_MCP_TOOLS_SOUL_HEADING = re.compile(
    r"^##\s+Verf(?:ü|ue)gbare\s+MCP-Werkzeuge\s+\(pib_mcp_server\)\s*$"
)

#: The exact lines the generator writes for the section, used to recognise a
#: stored copy of it line by line.
_MCP_TOOLS_SOUL_SECTION_LINES = tuple(MCP_TOOLS_SOUL_SECTION.rstrip("\n").split("\n"))


def _is_mcp_tools_soul_heading(line: str) -> bool:
    return bool(_MCP_TOOLS_SOUL_HEADING.match(line.strip()))


def _mcp_tools_soul_section_end(lines: list[str], start: int) -> int | None:
    """Exclusive end index of the generated section starting at ``start``.

    None when the lines do not hold the section the generator writes. A block
    that was edited by hand is then left in place instead of being cut by
    guesswork, which is the only safe thing to do with prose we no longer
    produce.
    """
    end = start + len(_MCP_TOOLS_SOUL_SECTION_LINES)
    if end > len(lines):
        return None
    for offset, expected in enumerate(_MCP_TOOLS_SOUL_SECTION_LINES):
        actual = lines[start + offset].strip()
        if offset == 0:
            if not _is_mcp_tools_soul_heading(actual):
                return None
            continue
        if actual != expected.strip():
            return None
    return end


def regenerate_mcp_tools_soul_section(text: str, variant: str | None = None) -> str:
    """Replace a generated MCP tool block with the current manifest-driven section.

    Text after the removed block (for example lessons appended via ``soul_append``)
    is preserved. When no generated block is present, the fresh section is appended
    after the existing prose.
    """
    if not isinstance(text, str):
        return text
    lines = text.split("\n")
    start = None
    for index, line in enumerate(lines):
        if _is_mcp_tools_soul_heading(line):
            start = index
            break
    new_section = _build_mcp_tools_soul_section(variant).rstrip("\n")
    if start is None:
        prefix = text.rstrip("\n")
        if not prefix.strip():
            return new_section + "\n"
        return prefix + "\n\n" + new_section + "\n"
    end = _mcp_tools_soul_section_end(lines, start)
    if end is None:
        return text
    while end < len(lines) and not lines[end].strip():
        end += 1
    prefix = "\n".join(lines[:start]).rstrip("\n")
    tail = "\n".join(lines[end:]).rstrip("\n")
    parts = [part for part in (prefix, new_section, tail) if part]
    return "\n".join(parts) + "\n"


def strip_mcp_tools_soul_section(text: str) -> str:
    """Remove a previously generated MCP tool section from a stored SOUL text.

    ``build_default_soul_text`` no longer appends the section: its tool prose
    made the model talk about its tools or write tool calls as text instead of
    calling them, and the agent reads the real names and schemas from the MCP
    server anyway. Rows written before that change still carry the block, and a
    personality's description is folded into its SOUL.md on the write path, so
    the block is stripped there.

    The block is matched by its own shape - the heading through the last tool's
    description - not by cutting at the first blank line, which would eat a
    custom description sitting in front of it. The blank lines the section
    introduced go with it, surrounding text stays untouched, and a text without
    the section comes back unchanged, so a second pass is a no-op.
    """
    if not isinstance(text, str) or "MCP-Werkzeuge (pib_mcp_server)" not in text:
        return text
    lines = text.split("\n")
    start = None
    for index, line in enumerate(lines):
        if _is_mcp_tools_soul_heading(line):
            start = index
            break
    if start is None:
        return text
    end = _mcp_tools_soul_section_end(lines, start)
    if end is None:
        return text
    while end < len(lines) and not lines[end].strip():
        end += 1
    return "\n".join(lines[:start] + lines[end:])


def _soul_identity_text(
    personality_name: str,
    custom_description: str | None = None,
) -> str:
    """Identity block only: robot line plus optional custom description."""
    name = (personality_name or "").strip() or "pib"
    parts = [f"Du bist der humanoide Roboter {name}."]
    custom = strip_mcp_tools_soul_section(custom_description or "").strip()
    if custom:
        parts.append("")
        parts.append(custom)
    return "\n".join(parts) + "\n"


def compose_soul_text(
    *,
    soul_text: str | None = None,
    personality_name: str | None = None,
    robot_context: str | None = None,
) -> str:
    """The one SOUL.md text a personality gets, whoever writes the file (PR-2418).

    ``personality_service`` writes ``SOUL.md`` from the API and
    ``hermes_daemon.ensure_profile_home`` writes it at provision time; an API edit
    used to drop the identity line and the robot body description that the daemon
    adds. Both now come through here, so for the same personality the two writers
    produce the same bytes.

    A non-empty text is the personality's own identity and is kept verbatim
    (PR-2424): a description that reads "Du bist Zaphod." must not be rewritten to
    "Du bist der humanoide Roboter <name>.\\n\\nDu bist Zaphod." — that fixed prefix
    overrode every custom identity, while the Direct transport already passes the
    same text through unchanged. Only a blank text falls back to the templated
    default identity of ``personality_name``.

    The MCP tool section is stripped either way. A text that already carries the
    robot block is not given a second one: the SOUL editor hands the whole file
    back as the description, and composing it again must leave it as it is rather
    than stack the same ranges twice.
    """
    from pib_hermes_config.channel import (
        ROBOT_CONTEXT_INSTRUCTION,
        personality_system_prompt,
    )

    custom = strip_mcp_tools_soul_section(soul_text or "").strip()
    if ROBOT_CONTEXT_INSTRUCTION in custom:
        robot_context = None
    if custom:
        return personality_system_prompt(
            soul_text=custom,
            robot_context=robot_context,
            trailing_newline=True,
        )
    return personality_system_prompt(
        personality_name=personality_name or "pib",
        custom_description=None,
        robot_context=robot_context,
        trailing_newline=True,
    )


def build_default_soul_text(
    personality_name: str,
    custom_description: str | None = None,
    robot_context: str | None = None,
) -> str:
    """Build the standard SOUL.md: robot identity plus an optional custom text.

    This is the templated default path: it always opens with
    ``Du bist der humanoide Roboter <name>.`` and folds ``custom_description`` in
    underneath. ``compose_soul_text`` no longer uses it for a non-empty identity
    (PR-2424); it stays for callers that explicitly want that prefix.

    No tool section. The tool names live on in ``MCP_TOOLS`` and
    ``MCP_TOOLS_SOUL_SECTION`` so old SOUL rows can still be cleaned, but the
    text handed to the agent no longer advertises them: the agent runtime asks
    the MCP server for its tool list, and a SOUL that named the tools only made
    the model describe them or emit tool calls as text.

    A custom text that still carries the section is stripped first. Every
    caller folds its text in here, including the daemon that rebuilds SOUL.md
    from a personality's stored description, so a stored block cannot come
    back through a path this package does not own.

    When ``robot_context`` is set, the compact motion model is appended the same
    way as on a Direct turn (PR-2067).
    """
    from pib_hermes_config.channel import personality_system_prompt

    return personality_system_prompt(
        personality_name=personality_name,
        custom_description=custom_description,
        robot_context=robot_context,
        trailing_newline=True,
    )
