"""Install the built-in skills (library.yaml): export each network to policy.onnx, check it against
the original, write policy.json and skill.json. Skills already installed with the same network are
left alone (nothing is overwritten); a changed network is installed as a new version folder."""

from __future__ import annotations

from pathlib import Path

from ..config import settings
from ..store import SkillStore, now_iso, read_json, write_json
from . import common


def install(progress: common.Progress | None = None, only: list[str] | None = None) -> dict:
    from .. import twinenv
    twinenv.prepare(settings().get("twin.servo_mode", "0"))
    from .. import onnx_policy, policy_spec

    s = settings()
    store = SkillStore()
    entries = [e for e in s.library.get("skills", []) if not only or e["id"] in only]
    report = {}
    for k, e in enumerate(entries):
        if progress:
            progress.update("install", k / max(1, len(entries)), f"{e['name']}")
        npz = s.networks_dir / e["network"] if e.get("network") else None
        folder = s.skills_dir / e["id"]
        doc = read_json(folder / "skill.json")
        meta = {"description": e.get("description", ""), "scene": e.get("scene"),
                "version": e.get("version"), "library": {k2: e.get(k2) for k2 in ("twin", "robot", "video", "trained")},
                "results_display": e.get("results", [])}
        if npz is None or not npz.exists():
            if doc is None:
                store.create(e["name"], {"source": "library.yaml"}, origin="built-in", skill_id=e["id"], **meta)
            store.update(e["id"], status="done", note=None, available="laptop_only", name=e["name"], **meta)
            report[e["id"]] = "listed (network not in the assets)"
            continue
        sha = onnx_policy.sha256(npz)
        if doc and (doc.get("source") or {}).get("npz_sha256") == sha and (folder / "policy.onnx").exists():
            store.update(e["id"], available="ready", name=e["name"], **meta)
            report[e["id"]] = "already installed"
            continue
        if doc is None:
            store.create(e["name"], {"source": "library.yaml"}, origin="built-in", skill_id=e["id"], **meta)
        onnx_path = folder / "policy.onnx"
        if onnx_path.exists():                        # another network: keep the old export beside it
            onnx_path.rename(folder / f"policy_{now_iso().replace(':', '')}.onnx")
        check = onnx_policy.export(npz, onnx_path)
        twin = e.get("twin") or {}
        info = read_json(npz.with_suffix(".json"), {}) or {}
        spec = policy_spec.build(onnx_path, e.get("observation") or "cube_cam", check,
                                 check, {"npz": npz.name, "npz_sha256": sha, "trained": e.get("trained"),
                                         "train_info": {k2: info.get(k2) for k2 in ("params", "width", "depth", "minutes", "epochs", "data") if k2 in info}},
                                 call_seconds=float(twin.get("call_seconds", 9.0)),
                                 grip="pinch_tuck" if e.get("observation") == "hand_over_cam" else "pinch")
        write_json(folder / "policy.json", spec)
        store.update(e["id"], status="done", available="ready", files={"policy": "policy.json", "onnx": "policy.onnx"},
                     source={"npz": npz.name, "npz_sha256": sha}, export_check=spec["check"], name=e["name"], **meta)
        report[e["id"]] = f"installed, export check max diff {check['max_abs_diff']:.1e}"
        common.log(e["id"], report[e["id"]])
    if progress:
        progress.update("install", 1.0, "done")
    return report


def main():
    args = common.parse("Install the built-in skills")
    prog = common.Progress(Path(args.job), {"install": ("Installing built-in skills", 1.0)})
    rep = install(prog)
    prog.result({"ok": True, "report": rep})


if __name__ == "__main__":
    main()
