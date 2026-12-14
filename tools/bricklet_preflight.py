#!/usr/bin/env python3
"""Operator preflight for the Bricklet, SSR and motor-power wiring (PR-2408).

Reads ``GET /bricklet/preflight`` from a running pib-api and prints what it
found. Exit status is 0 only when every configured bricklet is the device
brickd reports, 1 when the wiring is not ready, and 2 when the API could not be
asked at all. Nothing is written and no motor is moved: the report is read-only,
so an operator can run this before a lesson without touching the robot.

Usage:
    python tools/bricklet_preflight.py [--base-url URL] [--json]

The base URL defaults to ``$FLASK_API_BASE_URL`` and then to
``http://localhost:5000``, the same defaults ``pib_api_client`` uses. Only the
standard library is used.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

DEFAULT_BASE_URL = "http://localhost:5000"
PREFLIGHT_PATH = "/bricklet/preflight"
TIMEOUT_SECONDS = 30.0

EXIT_OK = 0
EXIT_NOT_READY = 1
EXIT_UNREACHABLE = 2


def fetch_report(base_url: str, timeout: float = TIMEOUT_SECONDS) -> dict:
    """Return the preflight body, or raise RuntimeError with the server's reason."""
    url = base_url.rstrip("/") + PREFLIGHT_PATH
    request = Request(url, method="GET")
    try:
        with urlopen(request, timeout=timeout) as response:
            body = response.read().decode("utf-8")
    except HTTPError as error:
        detail = ""
        if error.fp is not None:
            detail = error.fp.read().decode("utf-8", errors="replace")[:300]
        raise RuntimeError(
            f"{url} answered {error.code} {error.reason}: {detail}".rstrip(": ")
        ) from error
    except URLError as error:
        raise RuntimeError(f"{url} is unreachable: {error.reason}") from error

    try:
        payload = json.loads(body)
    except ValueError as error:
        raise RuntimeError(f"{url} did not answer JSON: {error}") from error
    if not isinstance(payload, dict):
        raise RuntimeError(
            f"{url} answered {type(payload).__name__}, expected an object"
        )
    return payload


def describe(report: dict) -> str:
    lines = []
    controllers = report.get("controllers") or []
    for entry in controllers:
        uid = entry.get("configuredUid") or "-"
        state = entry.get("state")
        expected = entry.get("expectedType") or "unknown type"
        line = f"controller {entry.get('number')}: {state} ({expected}, uid {uid})"
        connected = entry.get("connected") or {}
        if connected.get("name"):
            line += f" -> {connected['name']} {connected.get('uid')} port {connected.get('port') or '-'}"
        lines.append(line)
        for candidate in entry.get("candidates") or []:
            lines.append(
                f"    candidate: {candidate.get('uid')} ({candidate.get('name')}) "
                f"on port {candidate.get('port') or '-'}"
            )

    motor_power = report.get("motorPower")
    lines.append(
        f"motor power: {motor_power if motor_power is not None else 'unknown'}"
    )

    issues = report.get("issues") or []
    if issues:
        lines.append("issues:")
        for issue in issues:
            controller = issue.get("controller")
            where = f"controller {controller}: " if controller is not None else ""
            lines.append(f"  [{issue.get('code')}] {where}{issue.get('message')}")
    else:
        lines.append("issues: none")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--base-url",
        default=os.environ.get("FLASK_API_BASE_URL") or DEFAULT_BASE_URL,
        help=f"pib-api base URL (default: {DEFAULT_BASE_URL})",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="print the raw JSON report instead of the readable summary",
    )
    arguments = parser.parse_args(argv)

    try:
        report = fetch_report(arguments.base_url)
    except RuntimeError as error:
        print(f"preflight failed: {error}", file=sys.stderr)
        return EXIT_UNREACHABLE

    if arguments.json:
        print(json.dumps(report, indent=2, sort_keys=True))
    else:
        print(describe(report))

    return EXIT_OK if report.get("ok") is True else EXIT_NOT_READY


if __name__ == "__main__":
    sys.exit(main())
