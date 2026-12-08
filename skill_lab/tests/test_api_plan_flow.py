"""The Studio flow through the HTTP API with mock Claude answers (no key, no network)."""

import time

import pytest
from fastapi.testclient import TestClient


@pytest.fixture
def client(lab_env, monkeypatch, tmp_path):
    # no built-in networks in this data folder -> the startup does not start an install job
    monkeypatch.setenv("SKILL_LAB__PATHS__ASSETS_DIR", str(tmp_path / "no-assets"))
    from skill_lab.config import settings
    settings(reload=True).ensure_dirs()
    from skill_lab import api
    with TestClient(api.app) as c:
        yield c


def wait_status(c, sid, done=("plan_ready", "needs_developer", "teacher_failed", "failed"), timeout=20):
    t0 = time.time()
    while time.time() - t0 < timeout:
        doc = c.get(f"/skills/{sid}").json()
        if doc["status"] in done:
            return doc
        time.sleep(0.1)
    raise AssertionError(f"still {doc['status']}")


def test_health_ui_catalogue(client):
    assert client.get("/health").json()["ok"]
    ui = client.get("/ui").json()
    assert ui["title"] and ui["statuses"] and "catalogue" in ui
    assert {"groups", "scenes"} <= set(client.get("/catalogue").json())


def test_request_to_plan_ready(client):
    r = client.post("/skills", json={"ask": "Put the red cube on top of the blue cube"})
    assert r.status_code == 200
    sid = r.json()["id"]
    doc = wait_status(client, sid)
    assert doc["status"] == "plan_ready", doc.get("note")
    assert doc["plan"]["scene"] == "cube_table"
    assert doc["teacher"]["steps"][0]["block"] == "look"
    assert doc["check"]["ok"]
    assert doc["estimate"]["total_min"] > 0 and doc["estimate"]["layouts"] > 0


def test_hand_edit_is_a_new_revision(client):
    sid = client.post("/skills", json={"ask": "Put the red cube on top of the blue cube"}).json()["id"]
    doc = wait_status(client, sid)
    prog = doc["teacher"]
    prog["steps"][1]["lift_cm"] = 12
    r = client.put(f"/skills/{sid}/teacher", json=prog)
    assert r.status_code == 200 and r.json()["file"].startswith("teacher_edit")
    assert client.get(f"/skills/{sid}").json()["teacher"]["steps"][1]["lift_cm"] == 12


def test_too_short_request_is_refused(client):
    assert client.post("/skills", json={"ask": "go"}).status_code == 400


def test_version_is_detected_not_asked(client, monkeypatch):
    from skill_lab import robot_version
    st = client.get("/status").json()["robot"]
    assert (st["variant"], st["variant_source"], st["version"], st["version_supported"]) == \
        ("pib5advanced", "default", "advanced", True)
    sid = client.post("/skills", json={"ask": "Put the red cube on top of the blue cube"}).json()["id"]
    req = client.get(f"/skills/{sid}").json()["request"]
    assert (req["version"], req["variant"], req["variant_source"]) == ("advanced", "pib5advanced", "default")
    wait_status(client, sid)
    # a pib edu is refused with a clear reason
    monkeypatch.setenv("PIB_ROBOT_VARIANT", "pib5edu")
    robot_version._cache.update(at=0.0, value=None)
    assert client.get("/status").json()["robot"]["version_supported"] is False
    r = client.post("/skills", json={"ask": "Put the red cube on top of the blue cube"})
    assert r.status_code == 409 and "pib advanced only" in r.json()["detail"]
    assert client.post("/skills", json={"ask": "Put the red cube on the blue one", "version": "nope"}).status_code == 400


def _jpeg_data_url(colour=(30, 30, 200)) -> str:
    import base64

    import cv2
    import numpy as np
    img = np.zeros((60, 80, 3), np.uint8)
    img[:] = colour
    ok, buf = cv2.imencode(".jpg", img)
    return "data:image/jpeg;base64," + base64.b64encode(buf.tobytes()).decode()


def test_photos_go_with_the_request_and_to_claude(client, monkeypatch):
    from skill_lab import claude_client
    seen = {}
    real = claude_client.ask_json

    def spy(prompt, schema_name, system=None, images=None):
        if schema_name == "plan":
            seen["images"], seen["prompt"] = images, prompt
        return real(prompt, schema_name, system=system, images=images)

    monkeypatch.setattr(claude_client, "ask_json", spy)
    r = client.post("/skills", json={"ask": "Put the red cube on top of the blue cube",
                                     "photos": [_jpeg_data_url(), _jpeg_data_url((200, 30, 30))]})
    assert r.status_code == 200, r.text
    sid = r.json()["id"]
    wait_status(client, sid)
    doc = client.get(f"/skills/{sid}").json()
    assert doc["request"]["photos"] == ["photo_01.jpg", "photo_02.jpg"]
    assert client.get(f"/skills/{sid}/photos/photo_01.jpg").content[:2] == b"\xff\xd8"
    assert client.get(f"/skills/{sid}/photos/../skill.json").status_code == 404
    assert len(seen["images"]) == 2 and seen["images"][0][0] == "image/jpeg"
    assert "Photos of the object are attached (2)" in seen["prompt"]
    too_many = [_jpeg_data_url()] * 5
    assert client.post("/skills", json={"ask": "Stack the cubes", "photos": too_many}).status_code == 400
    assert client.post("/skills", json={"ask": "Stack the cubes", "photos": ["data:text/plain;base64,aGk="]}).status_code == 400


def test_object_scan_in_the_service_with_the_rendered_camera(client, monkeypatch):
    """A scan through the API (rendered scene, fast clock not available: a short scan with 2 views)."""
    import time
    monkeypatch.setenv("SKILL_LAB__OBJECT_SCAN__OVERRIDES", "{scan: {views: 2, noise_frames: 4, still_s: 0.5}}")
    from skill_lab.config import settings
    settings(reload=True)
    st = client.post("/objects/scan", json={"name": "test cube", "source": "synthetic"}).json()
    assert st["step"] == "table" and st["source"] == "synthetic"
    assert client.post("/objects/scan", json={"name": "again", "source": "synthetic"}).status_code == 409
    deadline = time.time() + 120
    while time.time() < deadline:
        st = client.get("/objects/scan").json()
        if st["step"] == "done":
            break
        time.sleep(0.5)
    assert st["step"] == "done", st
    assert client.get("/objects/scan/frame.jpg").content[:2] == b"\xff\xd8"
    scans = [o for o in client.get("/objects").json() if o["kind"] == "scan"]      # pib's own objects come first
    assert scans and scans[0]["id"] == st["scan_id"] and scans[0]["shape"] == "box"
    assert "box" in scans[0]["summary"] and scans[0]["photos"]
    assert client.get(f"/objects/{st['scan_id']}/{scans[0]['photos'][0]}").content[:2] == b"\xff\xd8"
    client.delete("/objects/scan")
    # the scan goes with a request: its size into the prompt, its views to Claude
    r = client.post("/skills", json={"ask": "Put the red cube on top of the blue cube", "object_scan": st["scan_id"]})
    sid = r.json()["id"]
    req = client.get(f"/skills/{sid}").json()["request"]
    assert req["object_scan"]["id"] == st["scan_id"] and req["object_scan"]["shape"] == "box"
    assert client.post("/skills", json={"ask": "Stack them", "object_scan": "nope"}).status_code == 400


def test_run_on_pib_only_where_the_runner_can(client):
    """A two-arm network (hand_over_cam) or a library skill marked twin-only: no 'Run on pib', with the reason;
    a cube_cam network: offered."""
    from skill_lab.store import SkillStore
    st = SkillStore()
    both = st.create("Pass the cube", {"ask": "pass it"}, origin="built-in", skill_id="pass-test")
    st.save_file(both["id"], "policy", {"format": "onnx", "file": "policy.onnx", "observation": "hand_over_cam",
                                         "input": {"frame_size": 27}, "output": {"chunk": 10, "act_dim": 14}})
    one = st.create("Sort", {"ask": "sort"}, origin="built-in", skill_id="sort-test")
    st.save_file(one["id"], "policy", {"format": "onnx", "file": "policy.onnx", "observation": "cube_cam",
                                        "input": {"frame_size": 14}, "output": {"chunk": 10, "act_dim": 7}})
    twin_only = st.create("Jenga", {"ask": "jenga"}, origin="built-in", skill_id="jenga-test")
    st.update(twin_only["id"], library={"robot": {"offered": False}})
    offers = {s["id"]: s["robot_offer"] for s in client.get("/skills").json()}
    assert offers["sort-test"] == {"offered": True, "reason": ""}
    assert offers["pass-test"]["offered"] is False and "hand_over_cam" in offers["pass-test"]["reason"]
    assert offers["jenga-test"]["offered"] is False and offers["jenga-test"]["reason"]
    assert client.get("/skills/pass-test").json()["robot_offer"]["offered"] is False
    r = client.post("/skills/pass-test/run", json={"target": "robot", "dry_run": True})
    assert r.status_code == 409 and "hand_over_cam" in r.json()["detail"]


def test_object_scan_stops_after_the_time_limit(client, monkeypatch):
    """A scan that is not done in object_scan.max_minutes stops and says why (it kept a CPU busy for hours)."""
    import time
    monkeypatch.setenv("SKILL_LAB__OBJECT_SCAN__MAX_MINUTES", "0.001")
    from skill_lab.config import settings
    settings(reload=True)
    client.post("/objects/scan", json={"name": "slow", "source": "synthetic"})
    deadline, st = time.time() + 30, {}
    while time.time() < deadline:
        st = client.get("/objects/scan").json()
        if not st.get("running"):
            break
        time.sleep(0.2)
    assert not st["running"] and "minutes" in (st.get("error") or ""), st
    client.delete("/objects/scan")


def test_failed_plan_says_why(client, monkeypatch):
    # Cerebra showed an endless spinner for a failed plan: the reason was only in the history.
    from skill_lab import claude_client

    def refuse(*args, **kwargs):
        raise claude_client.ClaudeUnavailable("Claude API answered 400: temperature is deprecated for this model")

    monkeypatch.setattr(claude_client, "ask_json", refuse)
    sid = client.post("/skills", json={"ask": "Put the red cube on top of the blue cube"}).json()["id"]
    doc = wait_status(client, sid)
    assert doc["status"] == "failed"
    assert "temperature is deprecated" in doc["note"]


def test_not_feasible_stops_after_the_plan(client, monkeypatch):
    # "flip a cup" came back feasible "no", yet the service wrote a teacher program and ran a test on cubes.
    import json
    from conftest import MOCK
    from skill_lab import claude_client

    plan = json.loads((MOCK / "plan.json").read_text())
    plan.update(feasible="no", feasibility_note="No scene has a cup and there is no flip block.",
                needs_new_blocks=["cup scene", "flip block"])
    asked = []

    def answer(prompt, schema_name, **kwargs):
        asked.append(schema_name)
        if schema_name != "plan":
            raise AssertionError("no teacher program for a request Claude calls not feasible")
        return plan, {"model": "mock", "attempts": 1, "input_tokens": 0, "output_tokens": 0, "seconds": 0.0}

    monkeypatch.setattr(claude_client, "ask_json", answer)
    sid = client.post("/skills", json={"ask": "flip a cup to be on its back"}).json()["id"]
    doc = wait_status(client, sid, done=("not_feasible", "plan_ready", "failed"))
    assert doc["status"] == "not_feasible", doc.get("note")
    assert asked == ["plan"] and doc["teacher"] is None
    assert doc["note"].startswith("Claude: No scene has a cup") and "Needed first: cup scene; flip block." in doc["note"]
    assert client.post(f"/skills/{sid}/test").status_code == 409
    assert client.get("/ui").json()["statuses"]["not_feasible"]["label"] == "Not possible yet"


def test_training_only_after_the_teacher_passed(client):
    # A request whose teacher test failed (3 of 5) had status "failed", which also let training start.
    from skill_lab.config import settings
    from skill_lab.store import write_json
    from skill_lab.api import store
    sid = client.post("/skills", json={"ask": "Put the red cube on top of the blue cube"}).json()["id"]
    assert wait_status(client, sid)["status"] == "plan_ready"
    r = client.post(f"/skills/{sid}/train", json={})
    assert r.status_code == 409 and "run the teacher test first" in r.json()["detail"]
    run = settings().runs_dir / "test-run-3-of-5"
    run.mkdir(parents=True, exist_ok=True)
    write_json(run / "report.json", {"ok": False, "passed": 3, "total": 5})
    store().update(sid, status="failed", files={"teacher_test": "test-run-3-of-5"})
    r = client.post(f"/skills/{sid}/train", json={})
    assert r.status_code == 409 and "3 of 5 layouts" in r.json()["detail"] and "80 % needed" in r.json()["detail"]


def test_a_stopped_training_can_start_again(client):
    """21 Nov, VM: the 6-object trial was stopped while it recorded demonstrations; the skill stayed at
    "generating_data" and training again was refused (409). A stopped training or teacher test now leaves the
    skill "cancelled", from which training may start (the teacher still has to have passed its test)."""
    from skill_lab.api import _after_job, store
    sid = client.post("/skills", json={"ask": "Put the red cube on top of the blue cube"}).json()["id"]
    assert wait_status(client, sid)["status"] == "plan_ready"
    store().update(sid, status="generating_data")
    _after_job({"id": "j1", "kind": "train", "status": "cancelled", "skill_id": sid, "title": "Training · x"})
    doc = store().get(sid)
    assert doc["status"] == "cancelled" and "stopped" in doc["history"][-1]["note"]
    r = client.post(f"/skills/{sid}/train", json={})
    assert r.status_code == 409 and "has not passed its test" in r.json()["detail"]   # the teacher, not the status


def test_a_quick_try_follows_the_plan(client):
    """22 Nov: right after plan_ready the plan card gets a quick try in the twin (a preview job in the interactive
    lane); it can be asked for again. Without a program or a table there is nothing to show."""
    from skill_lab.api import jobs, store
    sid = client.post("/skills", json={"ask": "Put the red cube on top of the blue cube"}).json()["id"]
    assert wait_status(client, sid)["status"] == "plan_ready"
    kinds = [(j["kind"], j["skill_id"]) for j in jobs().list(20)]
    assert ("preview", sid) in kinds
    doc = client.get(f"/skills/{sid}").json()
    assert "preview" in doc and "preview_job" in doc
    r = client.post(f"/skills/{sid}/preview")
    assert r.status_code == 200 and r.json()["kind"] == "preview" and not r.json()["spec"].get("scene_only")
    empty = store().create("nothing", {"ask": "nothing yet"})
    assert client.post(f"/skills/{empty['id']}/preview").status_code == 409
