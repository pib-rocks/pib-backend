"""Configuration: skill_lab.yaml plus the files it names, with overrides from a second YAML file and
from environment variables (SKILL_LAB__SECTION__KEY=value).

Nothing else in the service hard-codes a number that someone may want to change; it reads it here.
"""

from __future__ import annotations

import copy
import os
import threading
from pathlib import Path
from typing import Any

import yaml

PACKAGE_DIR = Path(__file__).resolve().parent
SERVICE_DIR = PACKAGE_DIR.parent
DEFAULT_CONFIG_DIR = SERVICE_DIR / "config"
ENV_PREFIX = "SKILL_LAB__"

_lock = threading.Lock()
_settings: "Settings | None" = None


def _deep_merge(base: dict, extra: dict) -> dict:
    out = copy.deepcopy(base)
    for key, value in (extra or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _deep_merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


def _env_overrides(environ: dict) -> dict:
    """SKILL_LAB__TWIN__TEST_LAYOUTS=10 -> {"twin": {"test_layouts": 10}} (values parsed as YAML)."""
    out: dict = {}
    for name, raw in environ.items():
        if not name.startswith(ENV_PREFIX):
            continue
        keys = [k.lower() for k in name[len(ENV_PREFIX):].split("__") if k]
        if not keys:
            continue
        try:
            value = yaml.safe_load(raw)
        except yaml.YAMLError:
            value = raw
        node = out
        for k in keys[:-1]:
            node = node.setdefault(k, {})
        node[keys[-1]] = value
    return out


def _load_yaml(path: Path) -> dict:
    with open(path, encoding="utf-8") as fh:
        data = yaml.safe_load(fh) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{path} must hold a mapping")
    return data


class Settings:
    """Read-only view of the merged configuration and the files it names."""

    def __init__(self, config_dir: Path, environ: dict | None = None):
        environ = dict(os.environ if environ is None else environ)
        self.config_dir = Path(config_dir)
        raw = _load_yaml(self.config_dir / "skill_lab.yaml")
        override = environ.get("SKILL_LAB_CONFIG_OVERRIDE")
        if override:
            raw = _deep_merge(raw, _load_yaml(Path(override)))
        raw = _deep_merge(raw, _env_overrides(environ))
        self.raw = raw
        files = raw.get("files", {})
        self.blocks = _load_yaml(self.config_dir / files.get("blocks", "blocks.yaml"))
        self.scenes = _load_yaml(self.config_dir / files.get("scenes", "scenes.yaml"))
        self.library = _load_yaml(self.config_dir / files.get("library", "library.yaml"))
        self.ui = _load_yaml(self.config_dir / files.get("ui", "ui.yaml"))
        self.objects = _load_yaml(self.config_dir / files.get("objects", "objects.yaml"))   # pib's own objects
        self.prompts_dir = self.config_dir / files.get("prompts_dir", "prompts")
        self.schemas_dir = self.config_dir / files.get("schemas_dir", "schemas")
        self.train_templates_dir = self.config_dir / files.get("train_templates_dir", "train_templates")
        self.docs_dir = self.config_dir / files.get("docs_dir", "docs")

    # ---- access -------------------------------------------------------------------------------
    def get(self, dotted: str, default: Any = None) -> Any:
        node: Any = self.raw
        for key in dotted.split("."):
            if not isinstance(node, dict) or key not in node:
                return default
            node = node[key]
        return node

    def section(self, name: str) -> dict:
        value = self.raw.get(name, {})
        return copy.deepcopy(value) if isinstance(value, dict) else {}

    # ---- paths --------------------------------------------------------------------------------
    @property
    def data_dir(self) -> Path:
        return Path(self.get("paths.data_dir"))

    @property
    def assets_dir(self) -> Path:
        return Path(self.get("paths.assets_dir"))

    @property
    def workspace_dir(self) -> Path:
        return Path(self.get("paths.workspace_dir"))

    @property
    def skills_dir(self) -> Path:
        return self.data_dir / "skills"

    @property
    def jobs_dir(self) -> Path:
        return self.data_dir / "jobs"

    @property
    def runs_dir(self) -> Path:
        return self.data_dir / "runs"

    @property
    def model_dir(self) -> Path:
        return self.assets_dir / "model"

    @property
    def networks_dir(self) -> Path:
        return self.assets_dir / "networks"

    @property
    def videos_dir(self) -> Path:
        return self.assets_dir / "videos"

    def ensure_dirs(self) -> None:
        for p in (self.data_dir, self.skills_dir, self.jobs_dir, self.runs_dir, self.workspace_dir):
            p.mkdir(parents=True, exist_ok=True)

    # ---- helpers ------------------------------------------------------------------------------
    def prompt(self, name: str) -> str:
        return (self.prompts_dir / f"{name}.md").read_text(encoding="utf-8")

    def train_template(self, name: str) -> dict:
        import json

        with open(self.train_templates_dir / f"{name}.json", encoding="utf-8") as fh:
            return json.load(fh)

    def workers(self) -> int:
        value = self.get("training.workers", "auto")
        if value in (None, "auto"):
            return max(1, (os.cpu_count() or 2) - 1)
        return max(1, int(value))

    def torch_threads(self) -> int:
        value = self.get("training.torch_threads", "auto")
        if value in (None, "auto"):
            return max(1, os.cpu_count() or 1)
        return max(1, int(value))


def config_dir_from_env() -> Path:
    return Path(os.environ.get("SKILL_LAB_CONFIG_DIR", str(DEFAULT_CONFIG_DIR)))


def settings(reload: bool = False) -> Settings:
    """The process-wide settings; `reload=True` rereads every file (POST /config/reload)."""
    global _settings
    with _lock:
        if _settings is None or reload:
            _settings = Settings(config_dir_from_env())
        return _settings
