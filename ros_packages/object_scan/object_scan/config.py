"""Settings: the defaults in guide.DEFAULTS, then a YAML (or JSON) file, then command-line overrides."""

from __future__ import annotations

import copy
import json
from pathlib import Path

from .guide import DEFAULTS


def _merge(base: dict, extra: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in (extra or {}).items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else copy.deepcopy(v)
    return out


def load(path: str | None = None, overrides: dict | None = None) -> dict:
    cfg = copy.deepcopy(DEFAULTS)
    if path:
        p = Path(path)
        text = p.read_text(encoding="utf-8")
        try:
            import yaml
            data = yaml.safe_load(text) or {}
        except ImportError:
            data = json.loads(text)
        cfg = _merge(cfg, data)
    return _merge(cfg, overrides or {})
