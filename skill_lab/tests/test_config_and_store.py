import json

import yaml

from skill_lab.config import Settings, config_dir_from_env
from skill_lab.store import SkillStore


def test_env_and_file_overrides(tmp_path):
    over = tmp_path / "over.yaml"
    over.write_text(yaml.safe_dump({"twin": {"test_layouts": 7}, "claude": {"model": "from-file"}}))
    s = Settings(config_dir_from_env(), environ={"SKILL_LAB_CONFIG_OVERRIDE": str(over),
                                                 "SKILL_LAB__CLAUDE__MODEL": "from-env",
                                                 "SKILL_LAB__TRAINING__WORKERS": "3"})
    assert s.get("twin.test_layouts") == 7                 # file beats the defaults
    assert s.get("claude.model") == "from-env"             # env beats the file
    assert s.workers() == 3                                # parsed as YAML: an int
    assert s.get("service.port") == 8090                   # untouched defaults stay


def test_every_named_file_exists():
    s = Settings(config_dir_from_env(), environ={})
    for name in ("plan", "teacher", "fix", "pib_facts"):
        assert s.prompt(name).strip()
    tpl = s.train_template(s.get("training.default_template"))
    assert tpl["data"] and tpl["network"] and tpl["training"]
    assert s.library.get("skills") and s.blocks.get("blocks") and s.scenes.get("scenes")


def test_store_never_overwrites(lab_env):
    st = SkillStore()
    doc = st.create("stack red on blue", {"ask": "stack red on blue"})
    a = st.save_file(doc["id"], "teacher", {"v": 1})
    b = st.save_file(doc["id"], "teacher", {"v": 2})
    c = st.save_file(doc["id"], "teacher", {"v": 3}, stem="teacher_edit")
    assert a != b and len({a, b, c}) == 3
    folder = st.folder(doc["id"])
    assert json.loads((folder / a).read_text()) == {"v": 1}
    assert st.load_file(doc["id"], "teacher") == {"v": 3}  # the newest revision is the current one
    st.update(doc["id"], status="planning", note="x")
    st.update(doc["id"], status="plan_ready", note="y")
    hist = [h["status"] for h in st.get(doc["id"])["history"]]
    assert hist[-2:] == ["planning", "plan_ready"]


# ---- pib version detection (robot_version) -------------------------------------------------------------
def _fresh_settings(monkeypatch, **robot):
    from skill_lab import config, robot_version
    for k, v in robot.items():
        monkeypatch.setenv(f"SKILL_LAB__ROBOT__{k.upper()}", str(v))
    config.settings(reload=True)
    robot_version._cache.update(at=0.0, value=None)
    return robot_version


def test_variant_from_file_maps_to_version(monkeypatch, tmp_path):
    f = tmp_path / "pib_hardware_variant"
    f.write_text("pib4advanced\n")
    monkeypatch.delenv("PIB_ROBOT_VARIANT", raising=False)
    rv = _fresh_settings(monkeypatch, variant_sources="[env, file]", variant_file=f)
    d = rv.detect(fresh=True)
    assert (d["variant"], d["variant_source"], d["version"], d["version_supported"]) == \
        ("pib4advanced", "file", "advanced", True)


def test_env_wins_over_file_and_edu_is_not_supported(monkeypatch, tmp_path):
    f = tmp_path / "pib_hardware_variant"
    f.write_text("pib5advanced")
    monkeypatch.setenv("PIB_ROBOT_VARIANT", "pib5edu")
    rv = _fresh_settings(monkeypatch, variant_sources="[env, file]", variant_file=f)
    d = rv.detect(fresh=True)
    assert (d["variant"], d["variant_source"], d["version"], d["version_supported"]) == \
        ("pib5edu", "env", "edu", False)


def test_pib_api_answer_and_its_fallback(monkeypatch, tmp_path):
    import json
    import threading
    from http.server import BaseHTTPRequestHandler, HTTPServer

    answer = {"variant": "pib4advanced", "source": "command"}

    class H(BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802
            body = json.dumps(answer).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass

    srv = HTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        monkeypatch.setenv("FLASK_API_BASE_URL", f"http://127.0.0.1:{srv.server_port}")
        monkeypatch.delenv("PIB_ROBOT_VARIANT", raising=False)
        rv = _fresh_settings(monkeypatch, variant_sources="[pib_api, env, file]",
                             variant_file=tmp_path / "missing")
        d = rv.detect(fresh=True)
        assert (d["variant"], d["variant_source"], d["version"]) == ("pib4advanced", "pib_api", "advanced")
        answer.update(variant="pib5edu", source="default")       # pib's own fallback is no detection
        d = rv.detect(fresh=True)
        assert (d["variant"], d["variant_source"], d["version"]) == ("pib5advanced", "default", "advanced")
    finally:
        srv.shutdown()


def test_unreachable_pib_api_is_quick(monkeypatch, tmp_path):
    import time
    monkeypatch.setenv("FLASK_API_BASE_URL", "http://127.0.0.1:9")   # nothing listens there
    monkeypatch.delenv("PIB_ROBOT_VARIANT", raising=False)
    rv = _fresh_settings(monkeypatch, variant_sources="[pib_api]", pib_api_timeout_s=0.5)
    t = time.monotonic()
    d = rv.detect(fresh=True)
    assert d["variant_source"] == "default" and time.monotonic() - t < 2


def _square_or_die(x):
    import os
    if x == 7:
        os._exit(9)                       # a worker killed (as the kernel does when memory runs out)
    return x * x


def _boom(x):
    if x == 3:
        raise ValueError("bad item")
    return x


def test_a_dead_worker_does_not_hang_the_pool():
    """21 Nov, cloud: a demonstration worker was killed for memory and multiprocessing.Pool waited forever for
    its task (499 of 500 demonstrations). The pool now restarts its workers, hands the unfinished items out
    again, and leaves out an item that was running when workers died twice."""
    from skill_lab.pipeline import common
    with common.pool(2, None, ()) as p:
        got = sorted(p.imap_unordered(_square_or_die, range(12), chunksize=1))
    assert got == [x * x for x in range(12) if x != 7] and p.skipped == [7]


def test_an_error_in_the_work_still_stops_the_pool():
    import pytest
    from skill_lab.pipeline import common
    with pytest.raises(ValueError):
        with common.pool(2, None, ()) as p:
            list(p.imap_unordered(_boom, range(6), chunksize=1))


def test_a_job_script_gets_what_the_api_asked_for(tmp_path):
    """21 Nov, VM: a teacher test asked for 20 layouts ran 5. The API keeps the request under job.json's "spec"
    (JobManager.submit); the scripts read the top level only. job_request puts the request on top of id, kind and
    skill_id (teacher test, twin run, run on pib)."""
    from skill_lab.pipeline import common
    job = {"id": "20261121-000000-teacher_test-abc123", "kind": "teacher_test", "lane": "interactive",
           "title": "Teacher test", "skill_id": "some-skill", "status": "queued", "created_at": "2026-11-21T00:00:00Z",
           "spec": {"layouts": 20, "seed0": 330500, "skill_id": "some-skill", "dry_run": False}}
    (tmp_path / "job.json").write_text(json.dumps(job))
    req = common.job_request(tmp_path)
    assert req["layouts"] == 20 and req["seed0"] == 330500
    assert req["skill_id"] == "some-skill" and req["kind"] == "teacher_test" and req["id"] == job["id"]
    assert req["dry_run"] is False and common.job_spec(tmp_path).get("dry_run") is None
    assert common.job_request(tmp_path / "missing") == {}


def test_each_pool_item_is_followed_by_a_collection(monkeypatch):
    """21 Nov, VM: demonstration workers grew to 1.7-1.9 GB each; each layout's twin sits in reference cycles that
    Python's collector reached too rarely. The pool now collects after every item (cloud: ~300 MB flat)."""
    import gc
    from skill_lab.pipeline import common
    calls = []
    monkeypatch.setattr(gc, "collect", lambda *a: calls.append(1) or 0)
    assert common._then_collect(lambda x: x + 1, 41) == 42 and calls == [1]
    import pytest
    with pytest.raises(ValueError):
        common._then_collect(_boom, 3)
    assert calls == [1, 1]


def _motion_here(monkeypatch, variant: str, virtual: bool):
    from skill_lab import estimates, robot_version
    monkeypatch.setattr(robot_version, "detect", lambda fresh=False: {"variant": variant})
    monkeypatch.setattr(estimates, "machine", lambda: {"virtual_machine": virtual})


def test_a_run_on_pib_moves_only_when_asked_and_allowed(monkeypatch):
    """22 Nov: robot_run read job.json's top level, so every run on pib was dry whatever was asked. It now reads the
    request, and moves the motors only when the request asks for motion and this machine allows it: a real pib of a
    variant in runner.allow_motion_variants, never a virtual machine (VirtualBox: always dry)."""
    from skill_lab import robot_version
    from skill_lab.pipeline.robot_run import dry_run_for
    _motion_here(monkeypatch, "pib5advanced", virtual=False)
    assert robot_version.motion_policy()["motion_allowed"] is True
    assert dry_run_for({"dry_run": False}) == (False, "")
    assert dry_run_for({"dry_run": True}) == (True, "")
    assert dry_run_for({})[0] is True                                   # runner.dry_run_default: true
    _motion_here(monkeypatch, "pib5advanced", virtual=True)
    dry, why = dry_run_for({"dry_run": False})
    assert dry is True and "virtual machine" in why
    _motion_here(monkeypatch, "pib3", virtual=False)
    dry, why = dry_run_for({"dry_run": False})
    assert dry is True and "pib3" in why
    assert robot_version.motion_policy()["dry_run_only"] is True


def test_robot_run_reads_the_request(tmp_path, monkeypatch):
    """The job script hands run() the API's request (dry_run, seconds) on top of job.json's top level."""
    import sys
    from skill_lab.pipeline import robot_run
    job = {"id": "20261122-000000-robot_run-abc123", "kind": "robot_run", "skill_id": "some-skill",
           "spec": {"dry_run": False, "seconds": 7}}
    (tmp_path / "job.json").write_text(json.dumps(job))
    seen = {}
    monkeypatch.setattr(robot_run, "run", lambda job_dir, spec: seen.update(spec) or {"ok": True})
    monkeypatch.setattr(sys, "argv", ["robot_run", "--job", str(tmp_path)])
    robot_run.main()
    assert seen["dry_run"] is False and seen["seconds"] == 7 and seen["skill_id"] == "some-skill"
