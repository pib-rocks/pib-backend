"""Claude's three bounded jobs, each answered as schema-checked JSON:
1. plan(request)            -> plan.json
2. teacher(request, plan)   -> teacher.json, checked by the interpreter (one retry with the issues)
3. fix(program, report)     -> parameter changes only, at most claude.fix_rounds_max rounds
The prompts are files in config/prompts; nothing here is a prompt."""

from __future__ import annotations

import copy
import json

from . import catalogue, claude_client, schemas
from .config import settings


def _fill(template: str, **values) -> str:
    out = template
    for key, value in values.items():
        out = out.replace("{{" + key + "}}", value if isinstance(value, str) else json.dumps(value, indent=1))
    return out


def request_text(req: dict) -> str:
    lines = [f"What pib should learn: {req.get('ask', '').strip()}"]
    if req.get("objects"):
        lines.append(f"Objects: {req['objects']}")
    if req.get("version"):
        label = req.get("version_label") or req["version"]
        lines.append(f"pib version: {label}" + (f" (hardware variant {req['variant']})" if req.get("variant") else ""))
    if req.get("success"):
        lines.append(f"Success means: {req['success']}")
    scan = req.get("object_scan") or {}
    if scan.get("summary") and scan.get("kind") == "pib":
        lines.append(f"pib's own object '{scan.get('name', '')}' (Skill Lab networks were trained with it): "
                     f"{scan['summary']}")
    elif scan.get("summary") and scan.get("source") == "mesh upload":
        lines.append(f"Measured from a 3D model file (object '{scan.get('name', '')}', id {scan.get('id')}): "
                     f"{scan['summary']}")
    elif scan.get("summary"):
        lines.append(f"Measured by pib's camera (object scan '{scan.get('name', '')}'): {scan['summary']}")
    if req.get("photos") or scan.get("photos"):
        lines.append(f"Photos of the object are attached ({len(req.get('photos') or []) + len(scan.get('photos') or [])}).")
    return "\n".join(lines)


def scene_limits_text() -> str:
    """What a described scene can hold, from the numbers scene_spec checks against."""
    from . import scene_spec as SS
    (x0, y0), (x1, y1) = SS.PICK_AREA
    return "\n".join([
        f"- up to 6 objects: box, cylinder, sphere, cup or bowl (cups and bowls are open containers), "
        f"{SS.SIZE_CM[0]:.0f}-{SS.SIZE_CM[1]:.0f} cm per side, at most {SS.MASS_MAX * 1000:.0f} g each; an object may start "
        f"upright, upside down, on its side or on top of another, or be `fixed` (part of the table setup)",
        f"- up to 4 places: pad, coaster, on top of an object, inside a cup or bowl; pads, coasters and fixed objects "
        f"take the {SS.MAX_FIXTURES} spots pib reaches beside its work area",
        f"- the objects start in pib's reach, about {abs(x1 - x0) * 100:.0f} x {abs(y1 - y0) * 100:.0f} cm in front of its "
        f"right arm, with room for the fingers between them (positions and headings change per demonstration)",
        f"- pib's hand holds objects {SS.PINCH_WIDTH[0] * 100:.1f}-{SS.PINCH_WIDTH[1] * 100:.1f} cm across from above "
        f"(pinch) and upright cups, bottles and tall boxes {SS.POWER_WIDTH[0] * 100:.1f}-{SS.POWER_WIDTH[1] * 100:.1f} cm "
        f"across and at least {SS.POWER_HEIGHT * 100:.0f} cm tall from the side (power grip); others can only be pushed",
        "- success tests in a described scene: " + "; ".join(
            f"{k} ({', '.join(f'{p}: {t}' for p, t in (v.get('params') or {}).items())}): {v.get('description')}"
            for k, v in ((settings().scenes.get("generic") or {}).get("success_tests") or {}).items())
        + "; `success.also` adds more that must all pass",
    ])


def plan(req: dict, images: list[tuple[str, str]] | None = None, correction: str | None = None) -> tuple[dict, dict]:
    s = settings()
    prompt = _fill(s.prompt("plan"), PIB_FACTS=s.prompt("pib_facts"), SCENES=catalogue.scenes_text(),
                   SCENE_LIMITS=scene_limits_text(), SCENE_SCHEMA=schemas.schema_text("scene"),
                   BLOCKS=catalogue.blocks_text(), SCHEMA=schemas.schema_text("plan"), REQUEST=request_text(req))
    if correction:
        prompt += "\n\n# Your previous plan was rejected\n" + correction + "\nWrite the plan again."
    return claude_client.ask_json(prompt, "plan", images=images)


def wants_new_scene(plan_doc: dict) -> bool:
    return bool(plan_doc.get("new_scene")) and plan_doc.get("scene") not in catalogue.scenes()


def _merge_meta(a: dict, b: dict) -> dict:
    return {**b, "attempts": a.get("attempts", 0) + b.get("attempts", 0),
            "input_tokens": a.get("input_tokens", 0) + b.get("input_tokens", 0),
            "output_tokens": a.get("output_tokens", 0) + b.get("output_tokens", 0),
            "seconds": round(a.get("seconds", 0) + b.get("seconds", 0), 1)}


def resolve_scene(req: dict, plan_doc: dict, meta: dict, images=None, source: str = "plan"):
    """A plan that describes its own table: check and register the scene, so the plan names its id. A
    description the check rejects goes back to Claude once with the problems. Returns
    (plan, meta, registration or None, problem text or None)."""
    from . import scene_spec

    def unresolved(doc: dict) -> bool:
        return doc.get("feasible") != "no" and (wants_new_scene(doc) or doc.get("scene") not in catalogue.scenes())

    if not unresolved(plan_doc):
        return plan_doc, meta, None, None
    for attempt in range(2):
        try:
            if not plan_doc.get("new_scene"):
                raise scene_spec.SceneError(f"`scene` is {plan_doc.get('scene')!r}, which is neither a listed scene nor "
                                            f"described in `new_scene`")
            reg = scene_spec.register(plan_doc["new_scene"], source=source)
            return {**plan_doc, "scene": reg["id"]}, meta, reg, None
        except scene_spec.SceneError as exc:
            if attempt == 1:
                return plan_doc, meta, None, str(exc)
            plan2, meta2 = plan(req, images, correction=(
                f"The scene check rejected `new_scene`: {exc}. Describe a table pib can work on, or answer "
                f"feasible \"no\" if the request needs more than pib's table holds."))
            meta = _merge_meta(meta, meta2)
            plan_doc = plan2
            if not unresolved(plan_doc):
                return plan_doc, meta, None, None
    return plan_doc, meta, None, None


def not_feasible_note(plan_doc: dict) -> str:
    """What the page says when Claude answers feasible "no": its own reason, then what is missing."""
    note = (plan_doc.get("feasibility_note") or "").strip()
    out = f"Claude: {note}" if note else "Claude says this cannot be done here yet."
    needs = [n.strip() for n in plan_doc.get("needs_new_blocks") or [] if n and n.strip()]
    if needs:
        out += " Needed first: " + "; ".join(needs) + "."
    return out


def _in_plan_scene(program: dict, scene_id: str | None) -> dict:
    """The plan decides the scene: a program naming another (or "new") runs in the plan's scene."""
    if scene_id and scene_id in catalogue.scenes() and isinstance(program, dict):
        program = {**program, "scene": scene_id}
    return program


def teacher(req: dict, plan_doc: dict) -> tuple[dict, dict, catalogue.CheckResult]:
    s = settings()
    scene_id = plan_doc.get("scene")
    known = scene_id in catalogue.scenes()
    prompt = _fill(s.prompt("teacher"), SCENES=catalogue.scenes_text(only=[scene_id] if known else None),
                   BLOCKS=catalogue.blocks_text(scene_id), SCHEMA=schemas.schema_text("teacher"),
                   PLAN=json.dumps({k: v for k, v in plan_doc.items() if k != "new_scene"}, indent=1),
                   REQUEST=request_text(req))
    program, meta = claude_client.ask_json(prompt, "teacher")
    program = _in_plan_scene(program, scene_id)
    check = catalogue.check_program(program)
    fixable = [i for i in check.issues if i.kind not in ("needs_developer", "unknown_block", "scene_not_built")]
    if fixable:                                   # one more try with the interpreter's own words
        prompt2 = prompt + "\n\n# The interpreter rejected your first program\n" + "\n".join(
            f"- step {i.step}: {i.message}" if i.step else f"- {i.message}" for i in check.issues) + \
            "\nWrite the program again so that it passes."
        program2, meta2 = claude_client.ask_json(prompt2, "teacher")
        program2 = _in_plan_scene(program2, scene_id)
        check2 = catalogue.check_program(program2)
        meta = {**meta2, "attempts": meta["attempts"] + meta2["attempts"],
                "input_tokens": meta["input_tokens"] + meta2["input_tokens"],
                "output_tokens": meta["output_tokens"] + meta2["output_tokens"],
                "seconds": round(meta["seconds"] + meta2["seconds"], 1), "rewritten_after_check": True}
        if len(check2.issues) <= len(check.issues):
            program, check = program2, check2
    return program, meta, check


def apply_fix(program: dict, fix_doc: dict) -> tuple[dict, list[str]]:
    """Apply parameter changes; refuse anything that is not a parameter of an existing step."""
    out = copy.deepcopy(program)
    refused = []
    blocks = catalogue.blocks()
    for ch in fix_doc.get("changes", []):
        k = int(ch["step"]) - 1
        if not 0 <= k < len(out["steps"]):
            refused.append(f"step {ch['step']} does not exist")
            continue
        step = out["steps"][k]
        params = (blocks.get(step["block"]) or {}).get("params") or {}
        if ch["param"] not in params or ch["param"] in ("block",):
            refused.append(f"{step['block']} has no parameter {ch['param']}")
            continue
        step[ch["param"]] = ch["value"]
    return out, refused


def fix(program: dict, report: dict, history: list[dict]) -> tuple[dict, dict]:
    s = settings()
    rows = []
    for lay in report.get("layouts", []):
        if lay.get("passed"):
            rows.append({"layout": lay.get("replay"), "seed": lay.get("seed"), "passed": True})
        else:
            failed = next((st for st in lay.get("steps", []) if not st.get("ok")), None)
            rows.append({"layout": lay.get("replay"), "seed": lay.get("seed"), "passed": False,
                         "reason": lay.get("reason"), "failed_step": failed,
                         "success": lay.get("success"), "others_moved_cm": lay.get("others_moved_cm")})
    numbered = {"scene": program["scene"], "target": program["target"], "success": program["success"],
                "steps": [{"n": i + 1, **st} for i, st in enumerate(program["steps"])]}
    prompt = _fill(s.prompt("fix"), BLOCKS=catalogue.blocks_text(program["scene"]), PROGRAM=json.dumps(numbered, indent=1),
                   REPORT=json.dumps(rows, indent=1), HISTORY=json.dumps(history, indent=1) if history else "none",
                   SCHEMA=schemas.schema_text("fix"))
    return claude_client.ask_json(prompt, "fix")
