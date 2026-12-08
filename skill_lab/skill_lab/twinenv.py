"""Make the vendored sim code (../pibsim, ../pibsim_tools) importable and point it at the twin model.

pibsim was written for the laptop folder layout: it reads PIB_WORST once at import (the servo flaw
model) and writes scene files next to model/pib.xml. Here the model lives on the data volume
(read-only is fine), so each process gets a writable mirror of it in the workspace: symlinks to the
model files plus room for scene files. Call prepare() before importing anything from pibsim; every
twin job runs in its own process, so one servo mode per process is enough.
"""

from __future__ import annotations

import importlib
import os
import sys
from pathlib import Path

from .config import SERVICE_DIR, settings

_prepared: dict = {}


def mirror_model(model_dir: Path, workspace: Path) -> Path:
    """workspace/model-<pid>/ with symlinks to every file in model_dir (meshes as one link)."""
    target = workspace / f"model-{os.getpid()}"
    target.mkdir(parents=True, exist_ok=True)
    if not (model_dir / "pib.xml").exists():
        raise FileNotFoundError(
            f"No twin model in {model_dir}: install the Skill Lab data (pib.xml and meshes/) first")
    for entry in model_dir.iterdir():
        if entry.name.startswith("scene_"):
            continue                      # scene files are written per process, never shared
        link = target / entry.name
        if not link.exists() and not link.is_symlink():
            link.symlink_to(entry.resolve())
    return target


def prepare(servo_mode: str | None = None) -> Path:
    """Set PIB_WORST, extend sys.path, mirror the model and patch pibsim's MODEL_DIR. Idempotent."""
    s = settings()
    mode = str(servo_mode if servo_mode is not None else s.get("twin.servo_mode", "0"))
    if _prepared:
        if _prepared["mode"] != mode:
            raise RuntimeError(f"this process already runs servo mode {_prepared['mode']}, not {mode}")
        return _prepared["model"]
    os.environ["PIB_WORST"] = mode
    for var in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ.setdefault(var, "1")
    for p in (SERVICE_DIR / "pibsim_tools", SERVICE_DIR):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))
    s.workspace_dir.mkdir(parents=True, exist_ok=True)
    model = mirror_model(s.model_dir, s.workspace_dir)
    import pibsim  # noqa: F401  (vendored package)
    for name in ("scene", "sort", "drinks", "jenga", "transfer", "pour", "skills", "robot"):
        try:
            mod = importlib.import_module(f"pibsim.{name}")
        except Exception:                 # a module with an optional dependency missing
            continue
        if hasattr(mod, "MODEL_DIR"):
            mod.MODEL_DIR = str(model)
    _prepared.update(mode=mode, model=model)
    return model


def is_prepared() -> bool:
    return bool(_prepared)


def servo_mode() -> str:
    return _prepared.get("mode", os.environ.get("PIB_WORST", "0"))
