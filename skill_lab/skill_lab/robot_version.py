"""Which pib this is, found without asking the user.

Sources are tried in the order `robot.variant_sources` gives:
  pib_api  the variant pib itself reports (GET /system/hardware-variant, the value Cerebra uses everywhere);
           its own fallback answers ("default", "fallback") do not count as a detection
  env      robot.variant_env (compose passes PIB_HARDWARE_VARIANT through)
  file     robot.variant_file (written by pib's setup script)
then robot.default_variant, marked "default".

The variant (e.g. pib5advanced) is mapped onto one of `robot.versions` through its `variants` list.
"""

from __future__ import annotations

import json
import os
import threading
import time
from pathlib import Path
from urllib.request import Request, urlopen

from .config import settings

_lock = threading.Lock()
_cache: dict = {"at": 0.0, "value": None}


def _from_pib_api(s) -> str:
    base = os.environ.get(s.get("robot.pib_api_env", "FLASK_API_BASE_URL")) or s.get("robot.pib_api_url") or ""
    if not base:
        return ""
    url = base.rstrip("/") + s.get("robot.pib_api_path", "/system/hardware-variant")
    try:
        with urlopen(Request(url, method="GET"), timeout=float(s.get("robot.pib_api_timeout_s", 1.5))) as r:
            data = json.loads(r.read().decode("utf-8"))
    except Exception:
        return ""
    if (data.get("source") or "") in (s.get("robot.pib_api_ignore_sources") or ["default", "fallback"]):
        return ""
    return str(data.get("variant") or "").strip()


def _from_env(s) -> str:
    return (os.environ.get(s.get("robot.variant_env", "PIB_ROBOT_VARIANT")) or "").strip()


def _from_file(s) -> str:
    path = s.get("robot.variant_file")
    if not path:
        return ""
    try:
        return Path(path).read_text(encoding="utf-8").strip()
    except OSError:   # a missing file, or the directory docker makes for a missing bind-mount source
        return ""


_SOURCES = {"pib_api": _from_pib_api, "env": _from_env, "file": _from_file}


def version_for(variant: str) -> dict:
    """The Studio version a hardware variant belongs to ({} when none lists it)."""
    for v in settings().get("robot.versions", []) or []:
        if variant in (v.get("variants") or []) or variant == v.get("id"):
            return v
    return {}


def detect(fresh: bool = False) -> dict:
    s = settings()
    ttl = float(s.get("robot.variant_cache_s", 30))
    with _lock:
        if not fresh and _cache["value"] is not None and time.monotonic() - _cache["at"] < ttl:
            return dict(_cache["value"])
    variant, source = "", "default"
    for name in s.get("robot.variant_sources", ["pib_api", "env", "file"]) or []:
        fn = _SOURCES.get(name)
        variant = fn(s) if fn else ""
        if variant:
            source = name
            break
    if not variant:
        variant = s.get("robot.default_variant", "pib5advanced")
    v = version_for(variant)
    value = {"variant": variant, "variant_source": source, "version": v.get("id", ""),
             "version_label": v.get("label", variant), "version_supported": bool(v) and v.get("supported", True) is not False,
             "servo_mode": str(v.get("servo_mode", s.get("twin.servo_mode", "0")))}
    with _lock:
        _cache.update(at=time.monotonic(), value=value)
    return dict(value)


def motion_policy(fresh: bool = False) -> dict:
    """May "Run on pib" move the motors on this machine? Only on a real machine (a virtual one has no motors) whose
    detected variant is in runner.allow_motion_variants. The API offers runs by it, and robot_run asks again before it
    sends anything, so a job that asks for motion where it is not allowed still runs dry."""
    from .estimates import machine
    s = settings()
    variant = detect(fresh)["variant"]
    vm = bool(machine()["virtual_machine"])
    allowed = variant in (s.get("runner.allow_motion_variants") or []) and not vm
    why = "" if allowed else ("this is a virtual machine: no motors" if vm else
                              f"motion is not allowed for {variant} (runner.allow_motion_variants)")
    return {"motion_allowed": allowed, "dry_run_only": not allowed, "variant": variant, "virtual_machine": vm,
            "reason": why}
