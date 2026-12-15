"""Serve the installed pib-3d web asset bundle from the model root.

The root holds one bundle directory per hardware variant (``<root>/<variant>``). The
directory of the variant this robot is set to is served; the root itself is served when
it carries a bundle from an install that predates the variant layout, so an existing
installation keeps working.

``mapping.json`` is optional: the native model already names its joints the way the joint
catalogue does, and the manifest falls back to the catalogue for the joint sets.
"""

from __future__ import annotations

import hashlib
import json
import logging
import os
import re
from typing import Any

from config import Config

logger = logging.getLogger(__name__)

_MESH_NAME = re.compile(r"^[A-Za-z0-9._-]+\.glb$")

_manifest_cache: dict[tuple[Any, ...], dict[str, Any]] = {}

#: The release catalogue ships beside this package, so it is found from the module and
#: not from the working directory.
_CATALOGUE_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "joint_catalogue.json"
)


def model_root() -> str:
    """The directory that holds the installed bundles, one per variant."""
    return os.getenv("ROBOT_MODEL_DIR", Config.ROBOT_MODEL_DIR)


def active_variant() -> str | None:
    """The hardware variant this robot is set to, or None outside an app context.

    The stored system property is the authority. Without an app context (an installer
    run, a script) there is no answer, and the caller falls back to the legacy root.
    """
    try:
        from flask import has_app_context

        if not has_app_context():
            return None
        from service.system_property_service import get_variant

        return get_variant() or None
    except Exception:
        # First boot: no app context, or the property table does not exist yet.
        logger.debug("active hardware variant unknown; serving the legacy model root")
        return None


def robot_model_dir(variant: str | None = None) -> str:
    """The bundle directory to serve.

    An explicit ``variant`` names its directory. Without one the directory of the
    active hardware variant is used when it holds a bundle; otherwise the root itself
    is served, which is where an install from before the variant layout lives.
    """
    root = model_root()
    if variant:
        return os.path.join(root, variant)
    active = active_variant()
    if active:
        candidate = os.path.join(root, active)
        if _bundle_present(candidate):
            return candidate
    return root


def installed_variants() -> list[str]:
    """The variant directories of the model root that hold a complete bundle."""
    root = model_root()
    if not os.path.isdir(root):
        return []
    return sorted(
        name
        for name in os.listdir(root)
        if not name.startswith(".") and _bundle_present(os.path.join(root, name))
    )


def served_variant(base: str | None = None) -> str | None:
    """The variant whose directory a bundle lives in, or None for a legacy root."""
    root = os.path.realpath(model_root())
    directory = os.path.realpath(base if base is not None else robot_model_dir())
    if directory == root or os.path.dirname(directory) != root:
        return None
    return os.path.basename(directory)


def clear_manifest_cache() -> None:
    _manifest_cache.clear()


def _required_paths(base: str) -> tuple[str, str, str]:
    return (
        os.path.join(base, "version.json"),
        os.path.join(base, "model.json"),
        os.path.join(base, "meshes"),
    )


def _mapping_path(base: str) -> str:
    return os.path.join(base, "mapping.json")


def _bundle_present(base: str) -> bool:
    """version.json, model.json and meshes/ - the mapping is optional."""
    version_path, model_path, meshes_dir = _required_paths(base)
    return (
        os.path.isfile(version_path)
        and os.path.isfile(model_path)
        and os.path.isdir(meshes_dir)
    )


def is_installed(base: str | None = None, *, variant: str | None = None) -> bool:
    root = base if base is not None else robot_model_dir(variant)
    return _bundle_present(root)


def installed_version(
    base: str | None = None, *, variant: str | None = None
) -> str | None:
    root = base if base is not None else robot_model_dir(variant)
    version_path = os.path.join(root, "version.json")
    if not os.path.isfile(version_path):
        return None
    with open(version_path, encoding="utf-8") as fh:
        data = json.load(fh)
    version = data.get("version")
    return str(version) if version is not None else None


def _read_json_object(path: str) -> dict[str, Any] | None:
    """The JSON object in ``path``, or None when it is missing or unreadable."""
    try:
        with open(path, encoding="utf-8") as fh:
            document = json.load(fh)
    except (OSError, json.JSONDecodeError):
        return None
    return document if isinstance(document, dict) else None


def _cache_token(value: Any) -> str | None:
    """A usable cache token: only a non-empty string names a release."""
    if isinstance(value, str) and value.strip():
        return value
    return None


def installed_model_build(
    base: str | None = None, *, variant: str | None = None
) -> str | None:
    """The model build id a viewer appends as ``?v=`` to the asset URLs.

    The build id is what ``@pib/robot-view`` puts in the query (``model.json["build"]``),
    not the release version, so it is the token a cached mesh actually carries. A bundle
    from a recent install records it in ``version.json``; an older one only has the build
    in ``model.json``, so that file is the fallback.
    """
    root = base if base is not None else robot_model_dir(variant)
    version_doc = _read_json_object(os.path.join(root, "version.json"))
    if version_doc is not None:
        build = _cache_token(version_doc.get("modelBuild"))
        if build:
            return build
    model_doc = _read_json_object(os.path.join(root, "model.json"))
    if model_doc is not None:
        return _cache_token(model_doc.get("build"))
    return None


def _release_driven_joints() -> list[tuple[str, str]]:
    """The stable key and the model joint name of the 26 driven joints, in order."""
    try:
        with open(_CATALOGUE_PATH, encoding="utf-8") as fh:
            document = json.load(fh)
    except (OSError, json.JSONDecodeError):
        logger.warning("joint catalogue %s cannot be read", _CATALOGUE_PATH)
        return []
    pairs: list[tuple[str, str]] = []
    for entry in document.get("joints") or []:
        key, urdf_joint = entry.get("key"), entry.get("urdfJoint")
        if key and urdf_joint:
            pairs.append((str(key), str(urdf_joint)))
    return pairs


def _model_joint_count(model_doc: dict[str, Any]) -> int:
    joints = model_doc.get("joints")
    if isinstance(joints, list):
        return len(joints)
    stats = model_doc.get("stats") or {}
    return int(stats.get("joints", 0))


def load_manifest(
    base: str | None = None, *, variant: str | None = None
) -> dict[str, Any] | None:
    root = base if base is not None else robot_model_dir(variant)
    if not _bundle_present(root):
        return None

    version_path, model_path, meshes_dir = _required_paths(root)
    mapping_path = _mapping_path(root)
    mapping_present = os.path.isfile(mapping_path)
    cache_key = (
        os.path.realpath(root),
        os.path.getmtime(version_path),
        os.path.getmtime(model_path),
        os.path.getmtime(mapping_path) if mapping_present else 0.0,
    )
    cached = _manifest_cache.get(cache_key)
    if cached is not None:
        return cached

    with open(version_path, encoding="utf-8") as fh:
        version_doc = json.load(fh)
    with open(model_path, encoding="utf-8") as fh:
        model_doc = json.load(fh)

    version = str(version_doc.get("version", ""))
    model_build = str(model_doc.get("build", ""))
    links = model_doc.get("links")
    if isinstance(links, list):
        link_count = len(links)
    else:
        stats = model_doc.get("stats") or {}
        link_count = int(stats.get("links", 0))

    model_joint_count = _model_joint_count(model_doc)
    if mapping_present:
        # A bundle that still ships a mapping describes its joints there.
        with open(mapping_path, encoding="utf-8") as fh:
            mapping_doc = json.load(fh)
        joint_entries = mapping_doc.get("joints")
        if not isinstance(joint_entries, list):
            joint_entries = model_doc.get("joints") or []
        joint_count = len(joint_entries)
        joint_names = [
            str(e.get("urdfJoint", "")) for e in joint_entries if e.get("urdfJoint")
        ]
        joint_keys = sorted(
            str(e["motor"])
            for e in joint_entries
            if e.get("class") == "driven" and e.get("motor")
        )
        motor_names = joint_keys
    else:
        # The native model needs no mapping: the release catalogue names the driven
        # joints the robot actually has.
        driven = _release_driven_joints()
        joint_count = model_joint_count
        if driven:
            joint_keys = [key for key, _urdf_joint in driven]
            joint_names = [urdf_joint for _key, urdf_joint in driven]
        else:
            joint_keys = []
            joint_names = [
                str(entry.get("name"))
                for entry in model_doc.get("joints") or []
                if entry.get("name")
            ]
        motor_names = sorted(joint_keys)

    mesh_entries = []
    for name in sorted(os.listdir(meshes_dir)):
        if not name.endswith(".glb"):
            continue
        path = os.path.join(meshes_dir, name)
        if not os.path.isfile(path):
            continue
        mesh_entries.append(
            {
                "name": name,
                "size": os.path.getsize(path),
                "url": f"/robot-model/meshes/{name}",
            }
        )

    manifest: dict[str, Any] = {
        "version": version,
        "variant": served_variant(root),
        "modelBuild": model_build,
        "links": link_count,
        "joints": joint_count,
        # The count in the model itself, also when the mapping reports fewer entries.
        "modelJoints": model_joint_count,
        # The sets, not just the counts: a viewer must be able to see whether the model it
        # loaded describes the robot in front of it (PR-2151).
        "jointNames": joint_names,
        # The stable keys the joint definition and the calibration are stored under.
        "jointKeys": joint_keys,
        "motors": motor_names,
        "mappingSha256": (version_doc.get("sha256") or {}).get("mapping.json"),
        "integrity": _integrity(
            version_doc, model_path, mapping_path if mapping_present else None
        ),
        "files": {
            "model": "/robot-model/model.json",
            "mapping": "/robot-model/mapping.json" if mapping_present else None,
        },
        "meshes": mesh_entries,
    }
    _manifest_cache.clear()
    _manifest_cache[cache_key] = manifest
    return manifest


def _sha256(path: str) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _integrity(
    version_doc: dict[str, Any], model_path: str, mapping_path: str | None
) -> str:
    """Compare the files against the hashes recorded at install time.

    A half-updated directory (old model, new mapping) would otherwise be served happily and the
    viewer would show a robot that does not exist.
    """
    expected = version_doc.get("sha256") or {}
    checks = [("model.json", model_path)]
    if mapping_path is not None:
        checks.append(("mapping.json", mapping_path))
    for name, path in checks:
        want = expected.get(name)
        if want and _sha256(path) != want:
            return "mismatch"
    return "ok"


def file_path(
    relative: str, base: str | None = None, *, variant: str | None = None
) -> str | None:
    root = base if base is not None else robot_model_dir(variant)
    if not _bundle_present(root):
        return None
    path = os.path.join(root, relative)
    if not os.path.isfile(path):
        return None
    return path


def resolve_mesh(
    name: str, base: str | None = None, *, variant: str | None = None
) -> str | None:
    if not _MESH_NAME.fullmatch(name):
        return None
    root = base if base is not None else robot_model_dir(variant)
    if not _bundle_present(root):
        return None
    meshes_dir = os.path.join(root, "meshes")
    candidate = os.path.join(meshes_dir, name)
    if not os.path.isfile(candidate):
        return None
    resolved_root = os.path.realpath(root)
    resolved_path = os.path.realpath(candidate)
    if not resolved_path.startswith(resolved_root + os.sep):
        return None
    return resolved_path


def file_etag(path: str) -> str:
    stat = os.stat(path)
    return f'"{int(stat.st_mtime)}-{stat.st_size}"'
