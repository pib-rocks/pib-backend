"""Library: "Run on pib" - hand the skill to the ROS skill runner (ros_packages/skill_runner) through
rosbridge and follow it until it finishes. Messages are std_msgs/String JSON on the two topics named
in skill_lab.yaml (runner.command_topic / runner.status_topic); the runner itself drives the motors
only through /apply_joint_trajectory, and only when the run is not a dry run."""

from __future__ import annotations

import json
import time
from pathlib import Path
from urllib.parse import urlparse

from .. import robot_version
from ..config import settings
from ..store import SkillStore, now_iso, read_json, write_json
from . import common

FINAL = ("done", "failed", "stopped")


def dry_run_for(spec: dict) -> tuple[bool, str]:
    """The run is dry unless the request asks for motion (runner.dry_run_default otherwise) and this machine allows
    it (robot_version.motion_policy: a real pib of an allowed variant, never a virtual machine). Returns (dry, why a
    request for motion runs dry anyway, or "")."""
    asked = bool(spec.get("dry_run", settings().get("runner.dry_run_default", True)))
    if asked:
        return True, ""
    mp = robot_version.motion_policy(fresh=True)
    return (True, mp["reason"]) if mp["dry_run_only"] else (False, "")


def run(job_dir: Path, spec: dict) -> dict:
    import roslibpy

    s = settings()
    store = SkillStore()
    skill_id = spec["skill_id"]
    pspec = read_json(store.folder(skill_id) / "policy.json") or {}
    run_id = spec.get("run_id") or f"{skill_id}-robot-{time.strftime('%Y%m%d-%H%M%S')}"
    seconds = float(spec.get("seconds") or pspec.get("call_seconds") or 9.0)
    dry, forced = dry_run_for(spec)
    prog = common.Progress(job_dir, {"robot": ("Run on pib" + (" (dry run)" if dry else ""), 1.0)})
    if forced:
        common.log(f"motion was asked for; this run is dry: {forced}")
    url = urlparse(s.get("runner.rosbridge_url"))
    prog.update("robot", 0.02, f"connecting to rosbridge at {url.hostname}:{url.port}")
    ros = roslibpy.Ros(host=url.hostname, port=url.port or 9090)
    try:
        ros.run(timeout=8)
    except Exception as exc:
        raise RuntimeError(f"robot not reachable: rosbridge at {s.get('runner.rosbridge_url')} did not answer ({exc})")
    updates: list[dict] = []
    status_topic = roslibpy.Topic(ros, s.get("runner.status_topic"), "std_msgs/String")
    status_topic.subscribe(lambda msg: updates.append(json.loads(msg["data"])))
    cmd_topic = roslibpy.Topic(ros, s.get("runner.command_topic"), "std_msgs/String")
    program = store.load_file(skill_id, "teacher") or {}
    base = {"cmd": "run", "skill_id": skill_id, "skill_dir": str(Path(s.get("runner.skills_dir_in_runner")) / skill_id),
            "policy": (store.get(skill_id).get("files") or {}).get("policy", "policy.json"),
            "dry_run": dry}
    # a skill trained in a described scene runs once per segment (object, place); others in one call
    calls = [{"run_id": run_id, "target": program.get("target"), "seconds": seconds, "place_xy": None}]
    if pspec.get("segments"):
        from pibsim.skills import Q_READY_R
        from .. import objects_cam as OC
        ends = [sg["ends_at_ready"] for sg in OC.program_segments(program)] if program.get("steps") else []
        calls = [{"run_id": f"{run_id}-{k + 1}", "target": {"object": sg["object"], "place": sg.get("place")},
                  "seconds": float(spec.get("seconds") or sg.get("seconds") or 9.0),
                  "place_xy": _fixture_xy(program.get("scene"), sg.get("place"))} for k, sg in enumerate(pspec["segments"])]
        for k, (call, sg) in enumerate(zip(calls, pspec["segments"])):
            if sg.get("ends_at_ready", ends[k] if k < len(ends) else False):     # as in the twin (objects_cam)
                call["stop_at_ready"] = {"q": [round(float(v), 6) for v in Q_READY_R], "deg": OC.READY_DEG}
    margin = float(s.get("runner.result_margin_s", 45))
    answer_s = float(s.get("runner.answer_timeout_s", 10))
    finals, final = [], None
    time.sleep(0.5)
    for k, call in enumerate(calls):
        cmd = {**base, **call}
        cmd_topic.publish(roslibpy.Message({"data": json.dumps(cmd)}))
        t0, final = time.time(), None
        label = f"part {k + 1} of {len(calls)}: " if len(calls) > 1 else ""
        while time.time() - t0 < call["seconds"] + margin:
            mine = [u for u in updates if u.get("run_id") == call["run_id"]]
            if mine:
                last = mine[-1]
                frac = (k + min(0.98, float(last.get("fraction", 0.0)))) / len(calls)
                prog.update("robot", frac, label + last.get("message", last.get("state", "")), runner=last)
                if last.get("state") in FINAL:
                    final = last
                    break
            elif time.time() - t0 > answer_s:
                raise RuntimeError("the skill runner did not answer: is the ros-skill-runner container running?")
            time.sleep(0.2)
        if final is None:
            cmd_topic.publish(roslibpy.Message({"data": json.dumps({"cmd": "stop", "run_id": call["run_id"]})}))
            raise RuntimeError(f"no result from the runner after {call['seconds'] + margin:.0f} s; sent stop")
        finals.append(final)
        if final.get("state") != "done":
            break
    cmd = {**base, **calls[0]}
    status_topic.unsubscribe()
    ros.terminate()
    ids = {c["run_id"] for c in calls}
    report = {"run_id": run_id, "skill_id": skill_id, "kind": "robot_run", "created_at": now_iso(),
              "dry_run": cmd["dry_run"], "dry_run_forced": forced or None, "final": final, "parts": finals,
              "updates": [u for u in updates if u.get("run_id") in ids][-50:]}
    write_json(s.runs_dir / run_id / "report.json", report)
    ok = final.get("state") == "done"
    store.update(skill_id, note=f"robot run ({'dry' if cmd['dry_run'] else 'motors'}): {final.get('state')}",
                 results={"last_robot_run": {"run_id": run_id, "state": final.get("state"), "dry_run": cmd["dry_run"]}})
    prog.update("robot", 1.0, final.get("message", final.get("state", "")))
    return {"ok": ok, "run_id": run_id, "state": final.get("state"), "message": final.get("message", ""),
            "dry_run": cmd["dry_run"], "sent": final.get("sent"), "warnings": final.get("warnings") or [],
            "first_trajectory": final.get("first_trajectory")}


def _fixture_xy(scene_id: str | None, place_id: str | None):
    """A described scene's pad or coaster position (the runner's place_xy); None for other places."""
    if not scene_id or not place_id:
        return None
    from .. import catalogue
    p = ((catalogue.scenes().get(scene_id) or {}).get("places") or {}).get(place_id) or {}
    return p.get("xy")


def main():
    args = common.parse("Run a skill on pib through the ROS skill runner")
    out = run(Path(args.job), common.job_request(Path(args.job)))
    common.save_json(Path(args.job) / "result.json", out)


if __name__ == "__main__":
    main()
