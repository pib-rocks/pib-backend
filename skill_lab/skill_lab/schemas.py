"""JSON-schema checks for everything Claude writes and every file a skill folder holds."""

from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path

from jsonschema import Draft202012Validator

from .config import settings


@lru_cache(maxsize=32)
def _validator(schemas_dir: str, name: str) -> Draft202012Validator:
    path = Path(schemas_dir) / f"{name}.schema.json"
    with open(path, encoding="utf-8") as fh:
        schema = json.load(fh)
    Draft202012Validator.check_schema(schema)
    return Draft202012Validator(schema)


def schema_text(name: str) -> str:
    path = settings().schemas_dir / f"{name}.schema.json"
    return path.read_text(encoding="utf-8")


def errors(name: str, document) -> list[str]:
    """Readable schema errors ([] when the document is valid)."""
    validator = _validator(str(settings().schemas_dir), name)
    out = []
    for err in sorted(validator.iter_errors(document), key=lambda e: list(e.path)):
        where = "/".join(str(p) for p in err.path) or "(top level)"
        out.append(f"{where}: {_say(err)}")
    return out


def _say(err) -> str:
    """Counts instead of jsonschema's "[...] is too long", which repeats the whole list and does not say by how
    much: Claude's corrected plan still had 9 reused blocks against at most 8."""
    n, limit = err.instance, err.validator_value
    if err.validator in ("maxItems", "minItems") and isinstance(n, list):
        bound = "at most" if err.validator == "maxItems" else "at least"
        return f"{len(n)} items, {bound} {limit} allowed"
    if err.validator in ("maxLength", "minLength") and isinstance(n, str):
        bound = "at most" if err.validator == "maxLength" else "at least"
        return f"{len(n)} characters, {bound} {limit} allowed"
    return err.message


def check(name: str, document) -> None:
    problems = errors(name, document)
    if problems:
        raise ValueError(f"{name}.json does not match its schema: " + "; ".join(problems[:8]))
