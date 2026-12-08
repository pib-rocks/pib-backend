"""Skill folders on the data volume.

A skill is one folder, <data_dir>/skills/<id>/:
    skill.json      index: name, status, request, which file is current, results, history
    plan.json       Claude job 1
    teacher.json    Claude job 2 (fixes are written as teacher_r1.json, teacher_r2.json, ...)
    train.json      the training recipe (a copy of a template)
    policy.onnx     the trained network, policy.json how to feed it
    tests.json      test results on new layouts
    runs/           replays and reports of teacher tests and twin runs (ids point to <data_dir>/runs)
Nothing is ever overwritten: a changed file gets a new name and skill.json points at it.
"""

from __future__ import annotations

import datetime as _dt
import json
import os
import re
import tempfile
import threading
from pathlib import Path
from typing import Any

from .config import settings

_lock = threading.RLock()
_SLUG = re.compile(r"[^a-z0-9]+")


def now_iso() -> str:
    return _dt.datetime.now(_dt.timezone.utc).replace(microsecond=0).isoformat()


def slug(text: str, limit: int = 40) -> str:
    s = _SLUG.sub("-", text.lower()).strip("-")
    return (s[:limit].rstrip("-") or "skill")


def write_json(path: Path, data: Any) -> None:
    """Atomic write (temp file + rename), so a reader never sees half a file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=str(path.parent), prefix=".tmp-", suffix=".json")
    with os.fdopen(fd, "w", encoding="utf-8") as fh:
        json.dump(data, fh, indent=1, ensure_ascii=False, default=str)
    os.replace(tmp, path)


def read_json(path: Path, default: Any = None) -> Any:
    try:
        with open(path, encoding="utf-8") as fh:
            return json.load(fh)
    except FileNotFoundError:
        return default


def new_name(folder: Path, stem: str, suffix: str = ".json") -> Path:
    """stem.json if free, else stem_r1.json, stem_r2.json, ... (never overwrite)."""
    candidate = folder / f"{stem}{suffix}"
    k = 1
    while candidate.exists():
        candidate = folder / f"{stem}_r{k}{suffix}"
        k += 1
    return candidate


class SkillStore:
    def __init__(self, root: Path | None = None):
        self.root = Path(root) if root else settings().skills_dir
        self.root.mkdir(parents=True, exist_ok=True)

    # ---- ids ------------------------------------------------------------------------------------
    def new_id(self, name: str) -> str:
        with _lock:
            base = f"{slug(name)}-{_dt.date.today().strftime('%Y%m%d')}"
            sid, k = base, 2
            while (self.root / sid).exists():
                sid = f"{base}-{k}"
                k += 1
            (self.root / sid).mkdir(parents=True)
            return sid

    def folder(self, skill_id: str) -> Path:
        if not re.fullmatch(r"[a-z0-9][a-z0-9_-]{2,80}", skill_id or ""):
            raise KeyError(skill_id)
        path = self.root / skill_id
        if not path.is_dir():
            raise KeyError(skill_id)
        return path

    # ---- skill.json -----------------------------------------------------------------------------
    def create(self, name: str, request: dict, origin: str = "studio", skill_id: str | None = None,
               **extra) -> dict:
        with _lock:
            sid = skill_id or self.new_id(name)
            (self.root / sid).mkdir(parents=True, exist_ok=True)
            doc = {"id": sid, "name": name, "status": "requested", "origin": origin,
                   "created_at": now_iso(), "updated_at": now_iso(), "request": request,
                   "files": {}, "results": {}, "history": [{"at": now_iso(), "status": "requested"}]}
            doc.update(extra)
            write_json(self.root / sid / "skill.json", doc)
            return doc

    def get(self, skill_id: str) -> dict:
        doc = read_json(self.folder(skill_id) / "skill.json")
        if doc is None:
            raise KeyError(skill_id)
        return doc

    def exists(self, skill_id: str) -> bool:
        try:
            self.get(skill_id)
            return True
        except KeyError:
            return False

    def update(self, skill_id: str, status: str | None = None, note: str | None = None, **fields) -> dict:
        with _lock:
            doc = self.get(skill_id)
            for key, value in fields.items():
                if key == "files" and isinstance(value, dict):
                    doc.setdefault("files", {}).update(value)
                elif key == "results" and isinstance(value, dict):
                    doc.setdefault("results", {}).update(value)
                else:
                    doc[key] = value
            if status and status != doc.get("status"):
                doc["status"] = status
                entry = {"at": now_iso(), "status": status}
                if note:
                    entry["note"] = note
                doc.setdefault("history", []).append(entry)
            elif note:
                doc.setdefault("history", []).append({"at": now_iso(), "note": note})
            doc["updated_at"] = now_iso()
            write_json(self.folder(skill_id) / "skill.json", doc)
            return doc

    def list(self) -> list[dict]:
        out = []
        for path in sorted(self.root.iterdir()):
            doc = read_json(path / "skill.json") if path.is_dir() else None
            if doc:
                out.append(doc)
        out.sort(key=lambda d: d.get("updated_at", ""), reverse=True)
        return out

    # ---- versioned files ------------------------------------------------------------------------
    def save_file(self, skill_id: str, role: str, data: Any, stem: str | None = None) -> str:
        """Write a new file for `role` (plan, teacher, train, ...) and make it current."""
        with _lock:
            folder = self.folder(skill_id)
            path = new_name(folder, stem or role)
            write_json(path, data)
            self.update(skill_id, files={role: path.name})
            return path.name

    def load_file(self, skill_id: str, role: str) -> Any:
        doc = self.get(skill_id)
        name = (doc.get("files") or {}).get(role)
        if not name:
            return None
        return read_json(self.folder(skill_id) / name)

    def path_of(self, skill_id: str, role: str) -> Path | None:
        doc = self.get(skill_id)
        name = (doc.get("files") or {}).get(role)
        return (self.folder(skill_id) / name) if name else None
