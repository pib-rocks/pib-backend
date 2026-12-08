"""The block catalogue (blocks.yaml) and the scenes (scenes.yaml): what a teacher program may use,
and the check every program passes before anything runs."""

from __future__ import annotations

import copy
import importlib
import json
from dataclasses import dataclass, field

from . import schemas
from .config import settings


@dataclass
class Issue:
    step: int | None          # 1-based step number, None for the program as a whole
    kind: str                 # schema / unknown_scene / scene_not_built / unknown_block / needs_developer /
                              # unknown_param / bad_value / out_of_range / unknown_object / unknown_place / bad_success
    message: str
    block: str | None = None

    def as_dict(self) -> dict:
        return {"step": self.step, "kind": self.kind, "message": self.message, "block": self.block}


@dataclass
class CheckResult:
    ok: bool
    issues: list[Issue] = field(default_factory=list)
    program: dict | None = None          # the program with defaults filled in
    needs_developer: list[str] = field(default_factory=list)

    def as_dict(self) -> dict:
        return {"ok": self.ok, "issues": [i.as_dict() for i in self.issues],
                "needs_developer": self.needs_developer,
                "summary": summary_line(self)}


def summary_line(res: CheckResult) -> str:
    if res.program is None:
        return "The program does not match teacher.schema.json."
    n = len(res.program.get("steps", []))
    if res.ok:
        return f"Interpreter check: {n} of {n} blocks exist, every parameter in range, no new code."
    bad = len({i.step for i in res.issues if i.step})
    msg = f"Interpreter check: {n - bad} of {n} steps pass"
    if res.needs_developer:
        msg += "; needs a developer: " + ", ".join(sorted(set(res.needs_developer)))
    return msg + "."


def blocks() -> dict:
    return settings().blocks.get("blocks", {})


def grasp_types() -> dict:
    return settings().blocks.get("grasp_types", {})


def scenes() -> dict:
    """scenes.yaml plus every scene generated from a description (scene_spec, <data_dir>/scenes)."""
    out = dict(settings().scenes.get("scenes", {}))
    try:
        from . import scene_spec
        scene_spec.ensure_builtin()
        out.update(scene_spec.entries())
    except Exception:                    # a broken scenes folder must not hide the built-in scenes
        pass
    return out


def is_generic(scene_id: str) -> bool:
    return (scenes().get(scene_id) or {}).get("kind") == "generic"


def observations() -> dict:
    return settings().scenes.get("observations", {})


def scene(scene_id: str) -> dict:
    sc = scenes().get(scene_id)
    if sc is None:
        raise KeyError(scene_id)
    return sc


def resolve(dotted: str):
    """'pkg.module:function' (or 'pkg.module:Class.method') -> the function."""
    module, _, name = dotted.partition(":")
    obj = importlib.import_module(module)
    for part in name.split("."):
        obj = getattr(obj, part)
    return obj


def block_impl(block: dict, scene_id: str) -> str | None:
    """The function that runs this block in this scene: `impl_generic` in described scenes, `impl` in the
    scenes.yaml scenes the block lists; None where it does not run."""
    if is_generic(scene_id):
        return block.get("impl_generic")
    return block.get("impl") if scene_id in (block.get("scenes") or []) else None


def block_runs_in(block: dict, scene_id: str) -> bool:
    return bool(block_impl(block, scene_id))


def grasp_runs_in(gt: dict, scene_id: str) -> bool:
    return bool(gt.get("generic")) if is_generic(scene_id) else scene_id in (gt.get("scenes") or [])


def _check_value(spec: dict, value, sc: dict) -> tuple[str | None, str]:
    """(issue kind or None, message)."""
    t = spec.get("type", "number")
    if value is None:
        if "default" in spec and spec["default"] is None:
            return None, ""                    # null means "automatic" for this parameter
        return "bad_value", "must not be null"
    if t in ("number", "integer"):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return "bad_value", f"expected a number, got {json.dumps(value)}"
        if t == "integer" and int(value) != value:
            return "bad_value", f"expected a whole number, got {value}"
        lo, hi = spec.get("min"), spec.get("max")
        if (lo is not None and value < lo) or (hi is not None and value > hi):
            unit = f" {spec['unit']}" if spec.get("unit") else ""
            return "out_of_range", f"{value}{unit} is outside {lo}..{hi}{unit}"
        return None, ""
    if t == "enum":
        if value not in spec.get("values", []):
            return "bad_value", f"{json.dumps(value)} is not one of {spec.get('values')}"
        return None, ""
    if t == "boolean":
        return (None, "") if isinstance(value, bool) else ("bad_value", "expected true or false")
    if t == "object":
        return (None, "") if value in (sc.get("objects") or {}) else (
            "unknown_object", f"{json.dumps(value)} is not an object of this scene ({', '.join(sc.get('objects') or {})})")
    if t == "place":
        return (None, "") if value in (sc.get("places") or {}) else (
            "unknown_place", f"{json.dumps(value)} is not a place of this scene ({', '.join(sc.get('places') or {})})")
    return None, ""


def check_program(program) -> CheckResult:
    """Schema, scene, every block and parameter, objects and places, the success test."""
    issues: list[Issue] = []
    for msg in schemas.errors("teacher", program):
        issues.append(Issue(None, "schema", msg))
    if issues:
        return CheckResult(False, issues, None)
    prog = copy.deepcopy(program)
    sc = scenes().get(prog["scene"])
    if sc is None:
        return CheckResult(False, [Issue(None, "unknown_scene", f"no scene {prog['scene']!r}")], prog)
    if not sc.get("builder"):
        issues.append(Issue(None, "scene_not_built", f"scene {prog['scene']!r} is not wired into the twin yet"))
    needs_dev: list[str] = list(prog.get("needs_new_blocks") or [])
    cat = blocks()
    for i, step in enumerate(prog["steps"], start=1):
        name = step.get("block")
        block = cat.get(name)
        if block is None:
            issues.append(Issue(i, "unknown_block", f"no block {name!r} in the catalogue", name))
            needs_dev.append(name)
            continue
        if not block_runs_in(block, prog["scene"]):
            why = ("has no implementation yet" if not (block.get("impl") or block.get("impl_generic"))
                   else f"does not run in scene {prog['scene']!r}")
            issues.append(Issue(i, "needs_developer", f"block {name!r} {why}", name))
            needs_dev.append(name)
        params = block.get("params") or {}
        for key in step:
            if key in ("block", "note"):
                continue
            if key not in params:
                issues.append(Issue(i, "unknown_param", f"{name} has no parameter {key!r}", name))
        for key, spec in params.items():
            if key not in step:
                step[key] = spec.get("default")
                if step[key] is None and spec.get("type") in ("object", "place") and "default" not in spec:
                    issues.append(Issue(i, "bad_value", f"{name}.{key} must be given", name))
                continue
            kind, msg = _check_value(spec, step[key], sc)
            if kind:
                issues.append(Issue(i, kind, f"{name}.{key}: {msg}", name))
        if "grasp" in step and step.get("grasp") in grasp_types():
            gt = grasp_types()[step["grasp"]]
            if not grasp_runs_in(gt, prog["scene"]):
                issues.append(Issue(i, "needs_developer", f"grasp {step['grasp']!r} is not available in scene {prog['scene']!r}", name))
                needs_dev.append(f"grasp:{step['grasp']}")
    # target and success test
    tgt = prog.get("target") or {}
    if tgt.get("object") not in (sc.get("objects") or {}):
        issues.append(Issue(None, "unknown_object", f"target.object {tgt.get('object')!r} is not in the scene"))
    if tgt.get("place") is not None and tgt.get("place") not in (sc.get("places") or {}):
        issues.append(Issue(None, "unknown_place", f"target.place {tgt.get('place')!r} is not in the scene"))
    tests = sc.get("success_tests") or {}
    success = prog.get("success") or {}
    for k, part in enumerate([success] + list(success.get("also") or [])):
        where = "success" if k == 0 else f"success.also[{k}]"
        test = part.get("test") if isinstance(part, dict) else None
        if test not in tests:
            issues.append(Issue(None, "bad_success", f"{where}.test {test!r} is not one of {list(tests)}"))
            continue
        for key, typ in (tests[test].get("params") or {}).items():
            val = part.get(key)
            spec = {"type": typ}
            kind, msg = _check_value(spec, val, sc) if val is not None else ("bad_value", "missing")
            if kind:
                issues.append(Issue(None, "bad_success", f"{where}.{key}: {msg}"))
    ok = not issues
    return CheckResult(ok, issues, prog, sorted(set(needs_dev)))


# ---- text for Claude's prompts --------------------------------------------------------------------
def blocks_text(scene_id: str | None = None) -> str:
    lines = []
    gtypes = grasp_types()
    lines.append("Grasp types (the `grasp` parameter): " + "; ".join(
        f"{k} = {v.get('label')} ({v.get('description')}) [scenes: "
        f"{', '.join((v.get('scenes') or []) + (['described scenes'] if v.get('generic') else [])) or 'none yet'}]"
        for k, v in gtypes.items()))
    for bid, b in blocks().items():
        where = (list(b.get("scenes") or []) if b.get("impl") else []) + (["described scenes"] if b.get("impl_generic") else [])
        runs = ", ".join(where) if where else "not implemented yet"
        if scene_id and not block_runs_in(b, scene_id):
            runs += f" (not in {scene_id})"
        params = []
        for pk, ps in (b.get("params") or {}).items():
            t = ps.get("type", "number")
            if t in ("number", "integer"):
                rng = f"{ps.get('min')}..{ps.get('max')}" + (f" {ps['unit']}" if ps.get("unit") else "")
                params.append(f"{pk}: {t} {rng}, default {ps.get('default')}")
            elif t == "enum":
                params.append(f"{pk}: one of {ps.get('values')}, default {ps.get('default')}")
            else:
                params.append(f"{pk}: {t}" + (f", default {ps.get('default')}" if "default" in ps else ""))
        lines.append(f"- {bid} [{b.get('group')}; runs in: {runs}]: {b.get('description', '').strip()} "
                     f"Params: {'; '.join(params) or 'none'}.")
    return "\n".join(lines)


def scenes_text(only: list[str] | None = None, generated_max: int = 8) -> str:
    """Every scenes.yaml scene and the newest described scenes (or exactly the ids in `only`)."""
    lines = []
    allsc = scenes()
    gen = sorted((k for k, v in allsc.items() if v.get("generated") and v.get("source") != "speed_test"),
                 key=lambda k: allsc[k].get("created_at") or "")          # the speed test's mug is not a table to offer
    builtin = {k for k, v in allsc.items() if v.get("generated") and v.get("source") == "builtin"}
    keep = set(only) if only is not None else (
        {k for k, v in allsc.items() if not v.get("generated") and v.get("claude", True)}     # claude: false stays out
        | builtin | set(gen[-generated_max:]))
    for sid, sc in allsc.items():
        if sid not in keep:
            continue
        wired = "twin ready" if sc.get("builder") else "not wired yet"
        train = "training wired" if (sc.get("training") or {}).get("wired") else "training not wired"
        objs = ", ".join(f"{k} ({v.get('label')})" for k, v in (sc.get("objects") or {}).items()) or "none"
        places = ", ".join(f"{k} ({v.get('label')})" for k, v in (sc.get("places") or {}).items()) or "none"
        tests = "; ".join(f"{k}: {v.get('description')} (params {v.get('params')})"
                          for k, v in (sc.get("success_tests") or {}).items()) or "none"
        lines.append(f"- {sid} [{wired}; {train}; arms {sc.get('arms')}]: {str(sc.get('description', '')).strip()}\n"
                     f"  objects: {objs}\n  places: {places}\n  success tests: {tests}")
    return "\n".join(lines)


def ui_catalogue() -> dict:
    """What the tab shows under "Building blocks"."""
    groups = settings().blocks.get("groups", [])
    out = []
    for g in groups:
        items = []
        if g["id"] == "grasps":
            items = [{"id": k, "label": v.get("label"), "description": v.get("description"),
                      "ready": bool(v.get("scenes") or v.get("generic"))} for k, v in grasp_types().items()]
        else:
            items = [{"id": k, "label": b.get("label", k), "description": b.get("description"),
                      "ready": bool(b.get("impl") or b.get("impl_generic")),
                      "scenes": (b.get("scenes") or []) + (["described"] if b.get("impl_generic") else [])}
                     for k, b in blocks().items() if b.get("group") == g["id"]]
        out.append({"id": g["id"], "label": g["label"], "items": items})
    sc = [{"id": k, "label": v.get("label"), "description": v.get("description"),
           "ready": bool(v.get("builder")), "training": bool((v.get("training") or {}).get("wired")),
           "generated": bool(v.get("generated"))}
          for k, v in scenes().items()]
    return {"groups": out, "scenes": sc}
