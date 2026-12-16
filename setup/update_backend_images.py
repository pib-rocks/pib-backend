#!/usr/bin/env python3
"""Registry pull vs local build for pib-backend compose services (PR-2084).

Dependency-free: imported and executed on the robot host next to update_runner.sh.
"""

from __future__ import annotations

import os
import sys
from typing import Final

# Services that CI publishes and compose names with ghcr.io/pib-rocks/pib-backend-<service>.
BACKEND_REGISTRY_SERVICES: Final[tuple[str, ...]] = (
    "hermes-daemon",
    "pib-blockly-server",
    "flask-app",
    "rosbridge-ws",
    "ros-camera",
    "ros-motors",
    "ros-voice-assistant",
    "ros-programs",
    "ros-display",
    "ros-audio-io",
)

# (compose service name, build context relative to repo root, dockerfile relative to repo root)
BACKEND_IMAGE_BUILD_SPECS: Final[tuple[tuple[str, str, str], ...]] = (
    ("hermes-daemon", ".", "public_api_client/Dockerfile"),
    ("pib-blockly-server", "pib_blockly/pib_blockly_server", "Dockerfile"),
    ("flask-app", ".", "pib_api/flask/Dockerfile"),
    ("rosbridge-ws", "ros_packages", "rosbridge/Dockerfile"),
    ("ros-camera", "ros_packages", "camera/Dockerfile"),
    ("ros-motors", ".", "ros_packages/motors/Dockerfile"),
    ("ros-voice-assistant", ".", "ros_packages/voice_assistant/Dockerfile"),
    ("ros-programs", ".", "ros_packages/programs/Dockerfile"),
    ("ros-display", ".", "ros_packages/display/Dockerfile"),
    ("ros-audio-io", ".", "ros_packages/ros_audio_io/Dockerfile"),
)


def workspace_dockerfile(context: str, dockerfile: str) -> str:
    """Path buildx needs for ``file:`` - always relative to the workspace root.

    Compose resolves ``build.dockerfile`` relative to ``build.context``; ``docker/build-push-action``
    resolves ``file`` relative to the checked-out workspace. For a context that is not the repository
    root the two differ, and handing buildx the context-relative path fails with
    "failed to read dockerfile: open Dockerfile: no such file or directory".
    """
    if context in (".", ""):
        return dockerfile.lstrip("./")
    return f"{context.rstrip('/')}/{dockerfile.lstrip('./')}"


DEFAULT_IMAGE_PREFIX: Final[str] = "ghcr.io/pib-rocks/pib-backend"
DEFAULT_CEREBRA_IMAGE: Final[str] = "ghcr.io/pib-rocks/cerebra"
DEFAULT_IMAGE_TAG: Final[str] = "develop"

# Pull failures that will not change by retrying: the tag was never published (or the
# credentials are wrong), so the local build fallback has to run instead.
MANIFEST_MISSING_MARKERS: Final[tuple[str, ...]] = (
    "manifest unknown",
    "name unknown",
    "pull access denied",
    "requested access to the resource is denied",
    "no such image",
    "not found",
    "status 404",
)

# Failures a second attempt can survive: DNS hiccups, TLS stalls, resets and registry 5xx.
# Checked first, because docker reports a stalled connection as "not found" in some paths.
TRANSIENT_NETWORK_MARKERS: Final[tuple[str, ...]] = (
    "i/o timeout",
    "timeout awaiting response headers",
    "tls handshake timeout",
    "client.timeout exceeded",
    "context deadline exceeded",
    "network is unreachable",
    "temporary failure in name resolution",
    "no such host",
    "connection reset by peer",
    "connection refused",
    "unexpected eof",
    "read: eof",
    ": eof",
    "broken pipe",
    "502 bad gateway",
    "503 service unavailable",
    "504 gateway timeout",
    "server gave http response",
    "too many requests",
    "toomanyrequests",
    "status 429",
    "429 too many requests",
)

PULL_FAILURE_MANIFEST_MISSING: Final[str] = "manifest_missing"
PULL_FAILURE_TRANSIENT_NETWORK: Final[str] = "transient_network"
PULL_FAILURE_UNKNOWN: Final[str] = "unknown"

LOG_PULL_SUCCESS: Final[str] = (
    "Backend service images: pulled from registry (recreate with --no-build)"
)
LOG_BUILD_NO_REGISTRY: Final[str] = (
    "Backend service images: local build (registry pull disabled)"
)
LOG_BUILD_AFTER_PULL_FAILED: Final[str] = (
    "Backend service images: local build (registry pull failed; compose build fallback)"
)

CEREBRA_LOG_PULL_SUCCESS: Final[str] = (
    "Cerebra service image: pulled from registry (recreate with --no-build)"
)
CEREBRA_LOG_BUILD_NO_REGISTRY: Final[str] = (
    "Cerebra service image: local build (registry pull disabled)"
)
CEREBRA_LOG_BUILD_AFTER_PULL_FAILED: Final[str] = (
    "Cerebra service image: local build (registry pull failed; compose build fallback)"
)


def registry_pull_enabled(
    environ: os._Environ[str] | dict[str, str] | None = None,
) -> bool:
    """False when the operator opts out of ghcr.io pulls (offline or unpublished images)."""
    env = os.environ if environ is None else environ
    raw = env.get("PIB_USE_REGISTRY_IMAGES", "1").strip().lower()
    return raw not in {"0", "false", "no", "off"}


def resolve_image_tag(
    app_version: str | None,
    environ: os._Environ[str] | dict[str, str] | None = None,
) -> str:
    """Tag appended to ghcr.io/.../pib-backend-<service> (matches CI channel/version tags)."""
    env = os.environ if environ is None else environ
    explicit = env.get("PIB_IMAGE_TAG", "").strip()
    if explicit:
        return explicit
    if app_version and app_version.strip():
        return app_version.strip()
    return DEFAULT_IMAGE_TAG


def deploy_strategy(
    *,
    registry_enabled: bool,
    pull_succeeded: bool | None,
) -> str:
    """Return ``pull``, ``build``, or ``build_after_pull_failed``."""
    if not registry_enabled:
        return "build"
    if pull_succeeded is True:
        return "pull"
    if pull_succeeded is False:
        return "build_after_pull_failed"
    return "build"


def log_summary_for_strategy(strategy: str, component: str = "backend") -> str:
    if component == "cerebra":
        if strategy == "pull":
            return CEREBRA_LOG_PULL_SUCCESS
        if strategy == "build_after_pull_failed":
            return CEREBRA_LOG_BUILD_AFTER_PULL_FAILED
        return CEREBRA_LOG_BUILD_NO_REGISTRY
    if strategy == "pull":
        return LOG_PULL_SUCCESS
    if strategy == "build_after_pull_failed":
        return LOG_BUILD_AFTER_PULL_FAILED
    return LOG_BUILD_NO_REGISTRY


def image_reference(service: str, prefix: str, tag: str) -> str:
    return f"{prefix}-{service}:{tag}"


def classify_pull_failure(output: str) -> str:
    """``manifest_missing``, ``transient_network`` or ``unknown`` for a pull's output.

    A transient-network wording wins: docker prints "not found" for a stalled TLS
    handshake in some paths, and retrying is the right answer there. Everything that
    matches neither list is ``unknown``, and the caller keeps its previous fallback so
    an unforeseen pull error cannot silently skip the build.
    """
    text = (output or "").lower()
    if any(marker in text for marker in TRANSIENT_NETWORK_MARKERS):
        return PULL_FAILURE_TRANSIENT_NETWORK
    if any(marker in text for marker in MANIFEST_MISSING_MARKERS):
        return PULL_FAILURE_MANIFEST_MISSING
    return PULL_FAILURE_UNKNOWN


def should_fallback_to_build(reason: str, allow_network_fallback: bool = False) -> bool:
    """Whether the local source build should run after a failed registry pull.

    A missing manifest/image is exactly what the build path is for. A network failure
    would only fail again after a 20+ minute build, so it aborts unless the operator
    explicitly asked for the build (PIB_BUILD_ON_NETWORK_PULL_FAILURE=1).
    """
    if reason == PULL_FAILURE_TRANSIENT_NETWORK:
        return allow_network_fallback
    if reason == PULL_FAILURE_MANIFEST_MISSING:
        return True
    return True


def _usage() -> None:
    sys.stderr.write(
        "usage: update_backend_images.py registry-enabled | resolve-tag APP_VERSION\n"
        "       update_backend_images.py log-summary STRATEGY [backend|cerebra]\n"
        "       update_backend_images.py classify-pull [TEXT]\n"
    )


def main(argv: list[str] | None = None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    if not args:
        _usage()
        return 2
    command = args[0]
    if command == "registry-enabled":
        print("true" if registry_pull_enabled() else "false")
        return 0
    if command == "resolve-tag":
        app_version = args[1] if len(args) > 1 else ""
        print(resolve_image_tag(app_version or None))
        return 0
    if command == "log-summary":
        if len(args) < 2:
            _usage()
            return 2
        component = args[2] if len(args) > 2 else "backend"
        print(log_summary_for_strategy(args[1], component))
        return 0
    if command == "classify-pull":
        # No argument: the caller pipes the pull log in (the shell does exactly that).
        text = " ".join(args[1:]) if len(args) > 1 else sys.stdin.read()
        print(classify_pull_failure(text))
        return 0
    _usage()
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
