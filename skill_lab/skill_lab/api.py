"""HTTP API of the Skill Lab service (FastAPI). Cerebra's nginx forwards /api/skill-lab/* here.

Long work never runs inside a request: Claude calls run in a background thread (the skill's status
says where it is) and everything that touches the twin, training or the robot is a job (jobs.py).
"""

from __future__ import annotations

import base64
import gzip
import threading
from pathlib import Path

from fastapi import Body, FastAPI, HTTPException, Query
from fastapi.middleware.cors import CORSMiddleware
from fastapi.middleware.gzip import GZipMiddleware
from fastapi.responses import FileResponse, Response

from . import __version__, catalogue, estimates, object_scans, planner, robot_version, twin_assets
from .config import settings
from .jobs import JobManager
from .store import SkillStore, now_iso, read_json

app = FastAPI(title="pib Skill Lab", version=__version__)
app.add_middleware(GZipMiddleware, minimum_size=2048)
_state: dict = {}


def jobs() -> JobManager:
    return _state["jobs"]


def store() -> SkillStore:
    return SkillStore()


@app.on_event("startup")
def _startup() -> None:
    s = settings()
    s.ensure_dirs()
    # the twin's physics and the built-in skills' networks ship with this service: copied into the assets
    # folder on the first start (an installation from the Skill Lab data zip is left as it is)
    if s.get("assets.assemble_on_start", True):
        _quietly(twin_assets.ensure_shipped)
    _state["jobs"] = JobManager()
    _state["jobs"].on_done.append(_after_job)
    # install the built-in skills once (and again when a network in the assets changed)
    if s.networks_dir.exists() and not any(j["kind"] == "install_library" and j["status"] in ("queued", "running")
                                           for j in _state["jobs"].list(20)):
        need = [e for e in s.library.get("skills", []) if e.get("network")
                and not (s.skills_dir / e["id"] / "policy.onnx").exists() and (s.networks_dir / e["network"]).exists()]
        if need:
            _state["jobs"].submit("install_library", {}, "Install the built-in skills")
    # the twin's display meshes (made from pib's robot model) and the viewer's meshes, in the background
    threading.Thread(target=_twin_look, daemon=True).start()
    # pib first: watch pib's skill runner and motors (rosbridge) for the jobs' pauses
    g = s.get("pib_guard") or {}
    if g.get("enabled", True) and g.get("watch_robot", True):
        from . import pibguard
        _state["monitor"] = pibguard.Monitor().start()


def _twin_look() -> None:
    """Display meshes once pib's robot model is there, the viewer's meshes once per model, a new robot model
    (pib-backend bumped its pin) noticed within assets.display_recheck_s."""
    import time
    from . import twin_model
    s = settings()
    managed = bool(s.get("assets.assemble_on_start", True))
    prebuild = bool(s.get("viewer_model.prebuild_on_start", True))
    if managed:
        _quietly(twin_assets.wait_for_display)
    if prebuild and (s.model_dir / "pib.xml").exists():
        _quietly(twin_model.ensure)
    recheck = float(s.get("assets.display_recheck_s", 3600) or 0)
    while managed and recheck > 0:
        time.sleep(recheck)
        _quietly(twin_assets.ensure_display)
        if prebuild:
            _quietly(twin_model.ensure)


def _quietly(fn) -> None:
    try:
        fn()
    except Exception:                       # the endpoint reports the problem when it is asked
        pass


@app.on_event("shutdown")
def _shutdown() -> None:
    if "jobs" in _state:
        _state["jobs"].stop()
    if "monitor" in _state:
        _state["monitor"].stop()


def _cors() -> None:
    origins = settings().get("service.cors_origins") or []
    if origins:
        app.add_middleware(CORSMiddleware, allow_origins=origins, allow_methods=["*"], allow_headers=["*"])


_cors()


# ---- status and settings --------------------------------------------------------------------------------
@app.get("/health")
def health() -> dict:
    return {"ok": True, "version": __version__}


@app.get("/ui")
def ui() -> dict:
    s = settings()
    templates = []
    for p in sorted(s.train_templates_dir.glob("*.json")):
        t = read_json(p, {})
        templates.append({"id": p.stem, "label": t.get("label", p.stem), "description": t.get("description", ""),
                          "observation": t.get("observation")})
    return {**s.ui, "versions": s.get("robot.versions", []), "train_templates": templates,
            "default_template": s.get("training.default_template"), "catalogue": catalogue.ui_catalogue(),
            "robot_model_url": s.get("paths.robot_model_url"), "test_layouts": s.get("twin.test_layouts"),
            "fix_rounds_max": s.get("claude.fix_rounds_max"), "photos_max": s.get("studio.photos_max", 4),
            "object_scan_source": s.get("object_scan.source", "rosbridge")}


@app.get("/status")
def status() -> dict:
    from . import claude_client
    s = settings()
    det = robot_version.detect()
    m = estimates.machine()
    mp = robot_version.motion_policy()
    return {"claude": claude_client.status(), "machine": m,
            "runner": {"dry_run_default": bool(s.get("runner.dry_run_default", True))},
            "robot": {**{k: det[k] for k in ("variant", "variant_source", "version", "version_label",
                                              "version_supported")},
                      "motion_allowed": mp["motion_allowed"], "dry_run_only": mp["dry_run_only"]},
            "benchmark": estimates.benchmark(), "assets": {"model": (s.model_dir / "pib.xml").exists(),
                                                           "networks": s.networks_dir.exists(),
                                                           "twin_files": twin_assets.status()},
            "busy": {"interactive": jobs().busy("interactive"), "training": jobs().busy("training")}}


@app.post("/config/reload")
def reload_config() -> dict:
    settings(reload=True)
    return {"ok": True}


@app.get("/twin-model/{path:path}")
def twin_model_file(path: str) -> FileResponse:
    """The twin's own robot meshes for the replay viewer (model.json + meshes/<body>.glb)."""
    from . import twin_model
    try:
        root = twin_model.ensure().resolve()
    except Exception as exc:
        raise HTTPException(404, f"twin model not available: {type(exc).__name__}: {exc}")
    f = (root / path).resolve()
    if root not in f.parents or not f.is_file():
        raise HTTPException(404, "no such file")
    media = "model/gltf-binary" if f.suffix == ".glb" else "application/json"
    return FileResponse(f, media_type=media, headers={"Cache-Control": "public, max-age=86400"})


@app.get("/catalogue")
def get_catalogue() -> dict:
    return catalogue.ui_catalogue()


# ---- skills ----------------------------------------------------------------------------------------------
def _summary(doc: dict) -> dict:
    keys = ("id", "name", "status", "origin", "created_at", "updated_at", "scene", "version", "description",
            "available", "results", "results_display", "library", "request", "fix_rounds")
    out = {k: doc.get(k) for k in keys if k in doc}
    out["robot_offer"] = robot_offer(doc)
    return out


def robot_offer(doc: dict) -> dict:
    """Whether "Run on pib" is offered for this skill, and why not (shown under the button)."""
    s = settings()
    try:
        pol = store().load_file(doc["id"], "policy") or {}
    except KeyError:
        pol = {}
    obs, supported = pol.get("observation"), list(s.get("runner.observations", ["cube_cam"]) or [])
    if obs and obs not in supported:                 # the more telling reason first
        return {"offered": False, "reason": str(s.get("runner.observation_text", "")).format(
            supported=", ".join(supported), observation=obs)}
    if ((doc.get("library") or {}).get("robot") or {}).get("offered") is False:
        return {"offered": False, "reason": s.get("runner.not_offered_text", "")}
    scene_id = (doc.get("plan") or {}).get("scene")
    if scene_id and (catalogue.scenes().get(scene_id) or {}).get("layout") == "anywhere":
        return {"offered": False, "reason": s.get("runner.anywhere_text", "")}   # the pads move: pib cannot find them yet
    return {"offered": True, "reason": ""}


@app.get("/skills")
def list_skills(origin: str | None = None) -> list[dict]:
    return [_summary(d) for d in store().list() if origin is None or d.get("origin") == origin]


@app.get("/skills/{skill_id}")
def get_skill(skill_id: str) -> dict:
    st = store()
    try:
        doc = st.get(skill_id)
    except KeyError:
        raise HTTPException(404, f"no skill {skill_id}")
    out = dict(doc)
    # The newest note (e.g. why planning failed): the store keeps notes only in the history.
    out["note"] = next((h["note"] for h in reversed(doc.get("history") or []) if h.get("note")), None)
    out["robot_offer"] = robot_offer(doc)
    out["plan"] = st.load_file(skill_id, "plan")
    program = st.load_file(skill_id, "teacher")
    out["teacher"] = program
    out["check"] = catalogue.check_program(program).as_dict() if program else None
    out["train"] = st.load_file(skill_id, "train")
    pol = st.load_file(skill_id, "policy")
    if pol:
        out["policy"] = {k: pol.get(k) for k in ("file", "sha256", "observation", "control_hz", "call_seconds", "params", "check")}
        out["policy"]["input"] = {k: pol["input"].get(k) for k in ("size", "frame_size", "history_frames", "history_stride_ticks")}
        out["policy"]["output"] = {k: pol["output"].get(k) for k in ("chunk", "act_dim")}
    preview_run = (doc.get("files") or {}).get("preview")
    pv = read_json(settings().runs_dir / preview_run / "report.json") if preview_run else None
    out["preview"] = ({k: pv.get(k) for k in ("run_id", "seed", "scene", "scene_only", "passed", "reason", "wall_s",
                                              "duration_s", "created_at")} if pv else None)
    out["preview_job"] = next(({k: j.get(k) for k in ("id", "status", "progress")} for j in jobs().list(30)
                               if j["kind"] == "preview" and j.get("skill_id") == skill_id
                               and j["status"] in ("queued", "running")), None)
    test_run = (doc.get("files") or {}).get("teacher_test")
    out["teacher_test"] = read_json(settings().runs_dir / test_run / "report.json") if test_run else None
    if out["teacher_test"]:
        for lay in out["teacher_test"].get("layouts", []):
            lay.pop("steps_detail", None)
    scene_id = (program or {}).get("scene") or doc.get("scene")
    sc = catalogue.scenes().get(scene_id) if scene_id else None
    if (out.get("plan") or {}).get("feasible") == "no":
        sc = None                # the closest scene of a request that stops is not the table it would work on
    if sc:                       # what the page shows about the table: objects, places, a described scene's warnings
        out["scene_info"] = {"id": scene_id, "label": sc.get("label"), "description": sc.get("description"),
                             "objects": sc.get("objects") or {}, "places": sc.get("places") or {},
                             "generated": bool(sc.get("generated")), "warnings": sc.get("warnings") or [],
                             "training": bool((sc.get("training") or {}).get("wired"))}
    if scene_id and catalogue.scenes().get(scene_id, {}).get("training", {}).get("wired"):
        recipe = out["train"] or settings().train_template(settings().get("training.default_template"))
        out["estimate"] = estimates.estimate(scene_id, recipe, skill=doc)
    return out


def _plan_worker(skill_id: str) -> None:
    st = store()
    try:
        req = st.get(skill_id)["request"]
        st.update(skill_id, status="planning", note="Claude job 1: plan")
        images = _request_images(skill_id, req)
        plan_doc, meta1 = planner.plan(req, images=images)
        if planner.wants_new_scene(plan_doc) or plan_doc.get("scene") not in catalogue.scenes():
            st.update(skill_id, note="Checking the scene Claude described")
        plan_doc, meta1, reg, scene_problem = planner.resolve_scene(req, plan_doc, meta1, images, source=f"plan:{skill_id}")
        st.save_file(skill_id, "plan", plan_doc)
        if scene_problem and plan_doc.get("feasible") != "no":
            st.update(skill_id, status="not_feasible", name=plan_doc.get("name") or st.get(skill_id)["name"],
                      note=f"The scene Claude described cannot be built: {scene_problem}", claude={"plan": meta1})
            return
        if reg:
            st.update(skill_id, scene_generated={"id": reg["id"], "warnings": reg["warnings"]})
        if plan_doc.get("feasible") == "no":
            # Claude says it cannot be done here: stop and say what is missing; no teacher program, no test.
            st.update(skill_id, status="not_feasible", name=plan_doc.get("name") or st.get(skill_id)["name"],
                      scene=plan_doc.get("scene"), note=planner.not_feasible_note(plan_doc), claude={"plan": meta1})
            if reg:                  # the table Claude described for it, pib standing still
                _preview(skill_id, scene_only=True, scene=reg["id"])
            return
        st.update(skill_id, name=plan_doc.get("name") or st.get(skill_id)["name"], scene=plan_doc.get("scene"),
                  note="Claude job 2: teacher program", claude={"plan": meta1})
        program, meta2, check = planner.teacher(req, plan_doc)
        st.save_file(skill_id, "teacher", program)
        status = "plan_ready" if check.ok else ("needs_developer" if check.needs_developer else "teacher_failed")
        doc = st.get(skill_id)
        st.update(skill_id, status=status, note=check.as_dict()["summary"],
                  claude={**(doc.get("claude") or {}), "teacher": meta2})
        _preview(skill_id, scene_only=not check.ok, scene=plan_doc.get("scene"))
    except Exception as exc:
        st.update(skill_id, status="failed", note=f"{type(exc).__name__}: {exc}")


def _preview(skill_id: str, scene_only: bool = False, scene: str | None = None) -> dict | None:
    """The plan card's quick try (pipeline/preview.py); never in the way of the plan itself."""
    if not settings().get("twin.preview_after_plan", True):
        return None
    try:
        name = store().get(skill_id)["name"]
        spec = {"scene_only": True, "scene": scene} if scene_only else {}
        return jobs().submit("preview", spec, f"Quick try · {name}", skill_id)
    except Exception:
        return None


@app.post("/skills")
def create_skill(req: dict = Body(...)) -> dict:
    ask = (req.get("ask") or "").strip()
    if len(ask) < 4:
        raise HTTPException(400, "describe the skill (ask)")
    request = {k: req.get(k) for k in ("ask", "objects", "success")}
    photos = _decode_photos(req.get("photos") or [])
    scan_id = (req.get("object_scan") or "").strip() if isinstance(req.get("object_scan"), str) else ""
    if scan_id:
        scan = object_scans.object_summary(scan_id)
        if scan is None:
            raise HTTPException(400, f"no object scan {scan_id}")
        request["object_scan"] = {k: scan.get(k) for k in ("id", "name", "shape", "summary", "size_mm", "colour_rgb",
                                                            "photos", "twin", "kind", "source")}
    # The pib version is detected here, not asked; a caller may still name one (scripts, tests).
    det = robot_version.detect()
    picked = robot_version.version_for(req["version"]) if req.get("version") else {}
    if req.get("version") and not picked:
        raise HTTPException(400, f"unknown pib version {req['version']!r}")
    request.update(version=picked.get("id") or det["version"], variant=det["variant"],
                   variant_source=det["variant_source"],
                   version_label=picked.get("label") or det["version_label"])
    supported = picked.get("supported", True) is not False if picked else det["version_supported"]
    if not supported:
        raise HTTPException(409, f"{settings().get('robot.unsupported_message')} ({request['version_label']}, "
                                 f"{det['variant'] if not picked else 'named in the request'})")
    request["template"] = req.get("template") or settings().get("training.default_template")
    doc = store().create(ask[:60], request)
    if photos:
        folder = store().folder(doc["id"]) / "request"
        folder.mkdir(parents=True, exist_ok=True)
        names = []
        for i, (ext, data) in enumerate(photos, 1):
            name = f"photo_{i:02d}.{ext}"
            (folder / name).write_bytes(data)
            names.append(name)
        request["photos"] = names
        store().update(doc["id"], request=request)
    threading.Thread(target=_plan_worker, args=(doc["id"],), daemon=True).start()
    return _summary(store().get(doc["id"]))


def _decode_photos(items: list) -> list[tuple[str, bytes]]:
    """data:image/...;base64,... strings from the Studio -> (extension, bytes). Limits from skill_lab.yaml."""
    s = settings()
    limit, max_bytes = int(s.get("studio.photos_max", 4)), int(s.get("studio.photo_max_bytes", 3_000_000))
    if len(items) > limit:
        raise HTTPException(400, f"at most {limit} photos")
    out = []
    for item in items:
        if not isinstance(item, str) or not item.startswith("data:image/") or ";base64," not in item:
            raise HTTPException(400, "photos must be data:image/...;base64 strings")
        head, b64 = item.split(";base64,", 1)
        ext = {"image/jpeg": "jpg", "image/png": "png", "image/webp": "webp"}.get(head[5:])
        if not ext:
            raise HTTPException(400, f"photo type {head[5:]} not supported (JPEG, PNG or WebP)")
        try:
            data = base64.b64decode(b64, validate=True)
        except ValueError:
            raise HTTPException(400, "a photo is not valid base64")
        if len(data) > max_bytes:
            raise HTTPException(400, f"a photo is larger than {max_bytes // 1_000_000} MB")
        out.append((ext, data))
    return out


@app.get("/skills/{skill_id}/photos/{name}")
def skill_photo(skill_id: str, name: str) -> FileResponse:
    try:
        folder = (store().folder(skill_id) / "request").resolve()
    except KeyError:
        raise HTTPException(404, f"no skill {skill_id}")
    f = (folder / name).resolve()
    if folder not in f.parents or not f.is_file():
        raise HTTPException(404, "no such photo")
    return FileResponse(f)


def _request_images(skill_id: str, req: dict) -> list[tuple[str, str]]:
    """The photos Claude sees with the plan: the request's own, then the object scan's views."""
    limit = int(settings().get("claude.max_images", 4))
    out = []
    folder = store().folder(skill_id) / "request"
    for name in req.get("photos") or []:
        f = folder / name
        if f.is_file():
            mt = {"jpg": "image/jpeg", "png": "image/png", "webp": "image/webp"}[name.rsplit(".", 1)[-1]]
            out.append((mt, base64.b64encode(f.read_bytes()).decode()))
    scan = req.get("object_scan") or {}
    if scan.get("id") and len(out) < limit:
        out += object_scans.photos_for_claude(scan["id"], limit - len(out))
    return out[:limit]


# ---- objects: saved scans and one live guided scan -------------------------------------------------------
@app.get("/objects")
def list_objects() -> list[dict]:
    """pib's own objects, then the saved scans and 3D models (newest first; duplicates name what they repeat)."""
    return object_scans.studio_list()


@app.post("/objects/mesh")
def upload_mesh(body: dict = Body(...)) -> dict:
    """A 3D model file (STL, OBJ, PLY, GLB, glTF, OFF) as an object: {name, filename, data: base64 or a data URL,
    units: auto|mm|cm|m, up: auto|x|y|z}. Measured and saved like a scan, in a new folder."""
    import binascii
    from .object_meshes import MeshError
    raw = str(body.get("data") or "")
    if raw.startswith("data:"):
        raw = raw.split(",", 1)[-1]
    try:
        data = base64.b64decode(raw, validate=True)
    except (binascii.Error, ValueError):
        raise HTTPException(400, "data must be the file as base64")
    try:
        return object_scans.save_mesh(str(body.get("name") or ""), str(body.get("filename") or ""), data,
                                      str(body.get("units") or "auto"), str(body.get("up") or "auto"))
    except MeshError as exc:
        raise HTTPException(400, str(exc))


@app.get("/objects/scan")
def scan_state() -> dict:
    sess = object_scans.current()
    if sess is None:
        raise HTTPException(404, "no scan running")
    return sess.state()


@app.post("/objects/scan")
def scan_start(body: dict = Body(default={})) -> dict:
    try:
        return object_scans.start(str(body.get("name") or ""), body.get("source"))
    except RuntimeError as exc:
        raise HTTPException(409, str(exc))
    except Exception as exc:
        raise HTTPException(503, f"the scan could not start: {type(exc).__name__}: {exc}")


@app.get("/objects/scan/frame.jpg")
def scan_frame() -> Response:
    sess = object_scans.current()
    if sess is None or not sess.guide.overlay_jpg:
        raise HTTPException(404, "no picture yet")
    return Response(sess.guide.overlay_jpg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


@app.post("/objects/scan/action")
def scan_action(body: dict = Body(...)) -> dict:
    sess = object_scans.current()
    if sess is None:
        raise HTTPException(404, "no scan running")
    sess.guide.action(str(body.get("name", "")), body.get("value"))
    return sess.state()


@app.delete("/objects/scan")
def scan_stop() -> dict:
    object_scans.stop()
    return {"ok": True}


@app.get("/objects/{scan_id}/{path:path}")
def object_file(scan_id: str, path: str) -> FileResponse:
    f = object_scans.scan_file(scan_id, path)
    if f is None:
        raise HTTPException(404, "no such file")
    return FileResponse(f)


@app.put("/skills/{skill_id}/teacher")
def put_teacher(skill_id: str, program: dict = Body(...)) -> dict:
    """A person edits the teacher program: checked, saved as a new revision, never overwriting."""
    check = catalogue.check_program(program)
    if check.program is None:
        raise HTTPException(400, check.as_dict()["summary"] + " " + "; ".join(i.message for i in check.issues[:5]))
    name = store().save_file(skill_id, "teacher", program, stem="teacher_edit")
    status = "plan_ready" if check.ok else ("needs_developer" if check.needs_developer else "teacher_failed")
    store().update(skill_id, status=status, note=f"teacher program edited by hand ({name})")
    return {"file": name, "check": check.as_dict()}


@app.post("/skills/{skill_id}/preview")
def preview_skill(skill_id: str) -> dict:
    """The plan card's quick try again (also for skills planned before it existed)."""
    doc = store().get(skill_id)
    program = store().load_file(skill_id, "teacher")
    if program and catalogue.check_program(program).ok:
        return jobs().submit("preview", {}, f"Quick try · {doc['name']}", skill_id)
    scene = (doc.get("scene_generated") or {}).get("id") if doc.get("status") == "not_feasible" else \
        ((program or {}).get("scene") or doc.get("scene"))
    if not scene or scene not in catalogue.scenes():
        raise HTTPException(409, "nothing to show yet: no teacher program and no table")
    return jobs().submit("preview", {"scene_only": True, "scene": scene}, f"Quick try · {doc['name']}", skill_id)


@app.post("/skills/{skill_id}/test")
def test_teacher(skill_id: str, layouts: int | None = Query(None)) -> dict:
    doc = store().get(skill_id)
    if not store().load_file(skill_id, "teacher"):
        raise HTTPException(409, "no teacher program yet")
    n = layouts or settings().get("twin.test_layouts", 5)
    return jobs().submit("teacher_test", {"layouts": n}, f"Teacher test · {doc['name']}", skill_id)


def _fix_worker(skill_id: str, report: dict) -> None:
    st = store()
    s = settings()
    doc = st.get(skill_id)
    rounds = doc.get("fix_rounds") or []
    try:
        program = st.load_file(skill_id, "teacher")
        history = [{"round": r["round"], "diagnosis": r["diagnosis"], "changes": r["changes"], "result": r.get("result")}
                   for r in rounds]
        fix_doc, meta = planner.fix(program, report, history)
        entry = {"round": len(rounds) + 1, "at": now_iso(), "diagnosis": fix_doc.get("diagnosis", ""),
                 "changes": fix_doc.get("changes", []), "give_up": bool(fix_doc.get("give_up")), "claude": meta}
        if fix_doc.get("give_up") or not fix_doc.get("changes"):
            st.update(skill_id, fix_rounds=rounds + [entry], note=f"Claude gave up after round {entry['round']}")
            return
        new_prog, refused = planner.apply_fix(program, fix_doc)
        entry["refused"] = refused
        check = catalogue.check_program(new_prog)
        if not check.ok:
            entry["check"] = check.as_dict()
            st.update(skill_id, fix_rounds=rounds + [entry], note="Claude's fix failed the interpreter check")
            return
        name = st.save_file(skill_id, "teacher", new_prog, stem="teacher")
        entry["teacher_file"] = name
        st.update(skill_id, fix_rounds=rounds + [entry], status="building_teacher",
                  note=f"Claude round {entry['round']}: {len(fix_doc['changes'])} parameter(s) changed ({name})")
        jobs().submit("teacher_test", {"layouts": s.get("twin.test_layouts", 5), "fix_round": entry["round"]},
                      f"Teacher test after fix {entry['round']} · {doc['name']}", skill_id)
    except Exception as exc:
        st.update(skill_id, note=f"fix round failed: {type(exc).__name__}: {exc}")


def _after_job(job: dict) -> None:
    """Teacher test failed -> Claude parameter fix (bounded). Results of the fix land in skill.json."""
    s = settings()
    if job["status"] in ("failed", "interrupted") and job.get("skill_id") and job["kind"] in ("train", "teacher_test"):
        try:
            store().update(job["skill_id"], status="failed", note=f"{job['title']}: {job.get('error') or job['status']}")
        except KeyError:
            pass
        return
    # A training or teacher test stopped while it ran left the skill at its last stage ("generating_data"), and
    # training could not start again (21 Nov, VM: 409 after the 6-object trial was stopped for a fix).
    if job["status"] == "cancelled" and job.get("skill_id") and job["kind"] in ("train", "teacher_test"):
        try:
            store().update(job["skill_id"], status="cancelled", note=f"{job['title']}: stopped")
        except KeyError:
            pass
        return
    if job["kind"] == "teacher_test" and job["status"] == "done" and job.get("skill_id"):
        res = job.get("result") or {}
        doc = store().get(job["skill_id"])
        rounds = doc.get("fix_rounds") or []
        if rounds and (job.get("spec") or {}).get("fix_round") == rounds[-1]["round"]:
            rounds[-1]["result"] = f"{res.get('passed')}/{res.get('total')}"     # the rerun after this fix
            rounds[-1]["passed"] = bool(res.get("ok"))
            store().update(job["skill_id"], fix_rounds=rounds)
        if res.get("ok") or not s.get("claude.auto_fix", True):
            return
        if len(rounds) >= int(s.get("claude.fix_rounds_max", 3)) or (rounds and rounds[-1].get("give_up")):
            return
        report = read_json(s.runs_dir / res["run_id"] / "report.json") if res.get("run_id") else None
        if report:
            threading.Thread(target=_fix_worker, args=(job["skill_id"], report), daemon=True).start()


@app.post("/skills/{skill_id}/fix")
def fix_teacher(skill_id: str) -> dict:
    doc = store().get(skill_id)
    run_id = (doc.get("files") or {}).get("teacher_test")
    report = read_json(settings().runs_dir / run_id / "report.json") if run_id else None
    if not report:
        raise HTTPException(409, "run the teacher test first")
    threading.Thread(target=_fix_worker, args=(skill_id, report), daemon=True).start()
    return {"ok": True}


@app.get("/skills/{skill_id}/estimate")
def get_estimate(skill_id: str, template: str | None = None) -> dict:
    s = settings()
    program = store().load_file(skill_id, "teacher")
    recipe = s.train_template(template) if template else (store().load_file(skill_id, "train") or
                                                         s.train_template(s.get("training.default_template")))
    return estimates.estimate((program or {}).get("scene") or "cube_table", recipe, skill=store().get(skill_id))


@app.post("/skills/{skill_id}/train")
def start_training(skill_id: str, body: dict = Body(default={})) -> dict:
    s = settings()
    doc = store().get(skill_id)
    program = store().load_file(skill_id, "teacher")
    if not program:
        raise HTTPException(409, "no teacher program")
    sc = catalogue.scene(program["scene"])
    if not (sc.get("training") or {}).get("wired"):
        raise HTTPException(409, f"training is not wired for scene {program['scene']} yet: {(sc.get('training') or {}).get('note', '')}")
    if doc["status"] not in ("teacher_ready", "done", "failed", "cancelled") and not body.get("force"):
        raise HTTPException(409, f"the teacher is not ready (status {doc['status']}): run the teacher test first")
    # "failed" also follows a failed teacher test: training trained a cube program for "flip a cup" after 3 of 5.
    test_run = (doc.get("files") or {}).get("teacher_test")
    report = read_json(s.runs_dir / test_run / "report.json") if test_run else None
    if not (report or {}).get("ok") and not body.get("force"):
        got = f"{report.get('passed')} of {report.get('total')} layouts" if report else "no teacher test yet"
        raise HTTPException(409, f"the teacher has not passed its test ({got}; "
                                 f"{round(float(s.get('twin.test_pass_ratio', 0.8)) * 100)} % needed)")
    template = body.get("template") or (doc.get("request") or {}).get("template") or s.get("training.default_template")
    recipe = s.train_template(template)
    # New trainings build their samples per batch (training.loader, 8 Dec 2026) unless the template names a loader;
    # the train.json of trainings that already ran stays as it is.
    recipe.setdefault("training", {}).setdefault("loader", s.get("training.loader", "windowed"))
    store().save_file(skill_id, "train", recipe)
    est = estimates.estimate(program["scene"], recipe, skill=doc)
    return jobs().submit("train", {"template": template, "estimate": est}, f"Training · {doc['name']}", skill_id)


@app.post("/skills/{skill_id}/run")
def run_skill(skill_id: str, body: dict = Body(default={})) -> dict:
    s = settings()
    doc = store().get(skill_id)
    target = body.get("target", "twin")
    if not (store().folder(skill_id) / "policy.json").exists() and not store().load_file(skill_id, "policy"):
        raise HTTPException(409, "this skill has no trained network here")
    if target == "twin":
        return jobs().submit("twin_run", {"seed": body.get("seed")}, f"Run in twin · {doc['name']}", skill_id)
    if target == "robot":
        offer = robot_offer(doc)
        if not offer["offered"]:
            raise HTTPException(409, offer["reason"])
        st = status()
        dry = bool(body.get("dry_run", s.get("runner.dry_run_default", True))) or st["robot"]["dry_run_only"]
        return jobs().submit("robot_run", {"dry_run": dry, "seconds": body.get("seconds")},
                             f"Run on pib{' (dry run)' if dry else ''} · {doc['name']}", skill_id)
    raise HTTPException(400, "target must be twin or robot")


# ---- runs and replays ---------------------------------------------------------------------------------------
@app.get("/runs/{run_id}")
def get_run(run_id: str) -> dict:
    rep = read_json(settings().runs_dir / Path(run_id).name / "report.json")
    if rep is None:
        raise HTTPException(404, "no such run")
    return rep


@app.get("/runs/{run_id}/replay/{layout}")
def get_replay(run_id: str, layout: str) -> Response:
    path = settings().runs_dir / Path(run_id).name / f"{Path(layout).name}.json.gz"
    if not path.exists():
        raise HTTPException(404, "no such replay")
    return Response(content=path.read_bytes(), media_type="application/json",
                    headers={"Content-Encoding": "gzip", "Cache-Control": "public, max-age=86400"})


# ---- jobs -----------------------------------------------------------------------------------------------------
@app.get("/jobs")
def list_jobs(limit: int = 50) -> list[dict]:
    return jobs().list(limit)


@app.get("/jobs/{job_id}")
def get_job(job_id: str, log: int = 30) -> dict:
    try:
        job = jobs().get(job_id)
    except KeyError:
        raise HTTPException(404, "no such job")
    job["log"] = jobs().log_tail(job_id, log)
    return job


@app.post("/jobs/{job_id}/cancel")
def cancel_job(job_id: str) -> dict:
    return jobs().cancel(job_id)


@app.post("/jobs/{job_id}/pause")
def pause_job(job_id: str) -> dict:
    jobs().pause(job_id)
    return jobs().get(job_id)


@app.post("/jobs/{job_id}/resume")
def resume_job(job_id: str) -> dict:
    jobs().resume(job_id)
    return jobs().get(job_id)


@app.post("/benchmark")
def run_benchmark() -> dict:
    return jobs().submit("benchmark", {}, "Speed test for time estimates")


# ---- docs, results, videos --------------------------------------------------------------------------------------
@app.get("/docs-pages")
def list_docs() -> list[dict]:
    out = []
    for p in sorted(settings().docs_dir.glob("*.md")):
        first = p.read_text(encoding="utf-8").splitlines()[0].lstrip("# ").strip() if p.stat().st_size else p.stem
        out.append({"id": p.stem, "title": first})
    return out


@app.get("/docs-pages/{doc_id}")
def get_doc(doc_id: str) -> dict:
    p = settings().docs_dir / f"{Path(doc_id).name}.md"
    if not p.exists():
        raise HTTPException(404, "no such page")
    return {"id": doc_id, "markdown": p.read_text(encoding="utf-8")}


@app.get("/results")
def results() -> dict:
    s = settings()
    vids = sorted(p.name for p in s.videos_dir.glob("*.mp4")) if s.videos_dir.exists() else []
    skills = []
    for d in store().list():
        skills.append({"id": d["id"], "name": d["name"], "origin": d.get("origin"), "status": d.get("status"),
                       "results_display": d.get("results_display"), "results": d.get("results"),
                       "video": (d.get("library") or {}).get("video")})
    return {"skills": skills, "videos": vids}


@app.get("/videos/{name}")
def video(name: str) -> FileResponse:
    p = settings().videos_dir / Path(name).name
    if not p.exists():
        raise HTTPException(404, "no such video")
    return FileResponse(p, media_type="video/mp4")


def _gz(data: bytes) -> bytes:
    return gzip.compress(data)
