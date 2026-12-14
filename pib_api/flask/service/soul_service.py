"""Materializes a personality's SOUL text to its Hermes profile SOUL.md.

The Hermes Agent reads the SOUL.md of the profile it runs under (-p) to establish
pib's identity/persona. The authoritative copy lives in the personality.description
DB column; this module mirrors it into the profile directory.

The profile location comes from pib_hermes_config so that this API and the ROS
voice assistant that runs the agent cannot drift apart; see that module and the
profiles bind mount in docker-compose.yaml.

The file text itself comes from ``pib_hermes_config.compose_soul_text``, the same
call the daemon's ``ensure_profile_home`` uses, so an edit made here and a later
provisioning pass write identical bytes (PR-2418). Before that, an API edit wrote
the bare description and dropped the identity line and the robot body description
the daemon adds.
"""

import logging
import os

from pib_hermes_config import (
    DEFAULT_SOUL,
    align_profile_ownership,
    compose_soul_text,
    profile_name_for,
    profiles_dir,
    soul_path_for,
    strip_mcp_tools_soul_section,
)

__all__ = [
    "DEFAULT_SOUL",
    "compose_soul_text",
    "profile_name_for",
    "profiles_dir",
    "robot_context_for_soul",
    "soul_path_for",
    "write_soul",
    "read_soul",
]

logger = logging.getLogger(__name__)


def robot_context_for_soul() -> str:
    """The robot body description the daemon folds into SOUL.md.

    ``hermes_daemon.ensure_profile_home`` asks the API's ``/system/motion-model``
    endpoint for the same compact text; this renders it from the API's own motor
    table, so both writers compose an identical SOUL without the flask image
    needing the client package. Empty when the robot cannot describe itself.
    """
    try:
        from service import motion_model_service

        payload = motion_model_service.get_motion_model()
    except Exception:
        logger.debug("motion model unavailable for SOUL composition", exc_info=True)
        return ""
    if not isinstance(payload, dict):
        return ""
    prompt = payload.get("prompt")
    if not isinstance(prompt, str) or not prompt.strip():
        return ""
    return prompt.strip()


def write_soul(
    personality_id: str,
    text: str,
    personality_name: str = "pib",
    *,
    robot_context: str | None = None,
) -> str:
    """Write the composed SOUL text to the profile, creating parent dirs.

    ``text`` is the personality's stored description. A blank text seeds the
    default identity for ``personality_name``; anything else is folded under the
    identity line the way the daemon does it. A text that is already a composed
    SOUL (it starts with the identity line) is re-rendered as-is, so an append
    cannot stack a second identity.

    ``robot_context`` is the compact motion model. ``None`` reads it from this
    API's motor table, which is what the daemon's provisioning pass gets from the
    ``/system/motion-model`` endpoint.

    A previously generated MCP tool section is stripped either way (see
    ``strip_mcp_tools_soul_section``): that prose is no longer part of a SOUL.

    Returns the full written soul content string.
    """
    path = soul_path_for(personality_id)
    profile_dir = os.path.dirname(path)
    os.makedirs(profile_dir, exist_ok=True)
    if robot_context is None:
        robot_context = robot_context_for_soul()
    soul_content = compose_soul_text(
        soul_text=text,
        personality_name=personality_name,
        robot_context=robot_context,
    )
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(soul_content)
    try:
        os.chmod(path, 0o644)
    except OSError:
        pass
    align_profile_ownership(profile_dir)
    return soul_content


def read_soul(personality_id: str) -> str:
    """Read the full SOUL.md content, or '' when it does not exist yet."""
    path = soul_path_for(personality_id)
    if not os.path.isfile(path):
        return ""
    with open(path, encoding="utf-8") as fh:
        return fh.read()
