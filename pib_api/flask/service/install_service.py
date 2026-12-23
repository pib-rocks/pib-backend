"""One install of a robot model bundle: files and database together.

The model a robot shows and the joint data the robot moves with have to be the same
release. Installing the bundle and then seeding the joint definition, the variant
bindings and the pose reset as separate steps leaves the robot between two releases when
one of them fails. ``install_bundle`` therefore swaps the variant directory and writes
the database in one transaction: a database error puts the previous bundle back, a file
error leaves the previous bundle untouched.

The bundle itself is validated first: the model has to describe exactly the joints the
release catalogue names, and every mesh it references has to be inside the bundle.
"""

from __future__ import annotations

import hashlib
import json
import logging
import os
import shutil
import tempfile
import zipfile
from pathlib import Path
from typing import Any, Mapping

logger = logging.getLogger(__name__)

#: The release catalogue ships beside this package, so it is found from the module and
#: not from the working directory.
CATALOGUE_PATH = Path(__file__).resolve().parents[1] / "joint_catalogue.json"

#: One driven joint per motor; the release has 18 further joints the model drives along.
EXPECTED_DRIVEN_JOINTS = 26
EXPECTED_FOLLOWER_JOINTS = 18
EXPECTED_JOINTS = EXPECTED_DRIVEN_JOINTS + EXPECTED_FOLLOWER_JOINTS
#: A limit in the model and the limit in the catalogue are written by two tools; a
#: millidegree of rounding is not a different robot.
LIMIT_TOLERANCE_RAD = 1e-3

_PROVENANCE_VERSION = "version.json"
_PROVENANCE_MODEL = "model.json"


class BundleValidationError(ValueError):
    """The bundle cannot be installed as it is.

    Named after what is wrong so an operator does not have to diff two JSON files: the
    joint that is missing, the joint that should not be there, the joint whose limit
    disagrees with the release.
    """

    def __init__(self, message: str, *, kind: str, joint: str | None = None) -> None:
        super().__init__(message)
        self.kind = kind
        self.joint = joint


class InstallFailedError(RuntimeError):
    """The bundle was unpacked but the install did not complete; nothing changed."""


def _read_json(path: str) -> Any:
    with open(path, encoding="utf-8") as fh:
        return json.load(fh)


def _catalogue_document(path: str | None = None) -> Mapping[str, Any]:
    catalogue_path = path or CATALOGUE_PATH
    try:
        document = _read_json(catalogue_path)
    except OSError as error:
        raise BundleValidationError(
            f"joint catalogue {catalogue_path} cannot be read: {error}",
            kind="catalogue",
        ) from error
    except json.JSONDecodeError as error:
        raise BundleValidationError(
            f"joint catalogue {catalogue_path} is not valid JSON: {error}",
            kind="catalogue",
        ) from error
    if not isinstance(document, dict):
        raise BundleValidationError(
            f"joint catalogue {catalogue_path} is not an object", kind="catalogue"
        )
    return document


def _driven_limits(catalogue: Mapping[str, Any]) -> dict[str, tuple[float, float]]:
    """The model joint name of every driven joint and its release limit, in radians."""
    joints = catalogue.get("joints")
    if not isinstance(joints, list) or len(joints) != EXPECTED_DRIVEN_JOINTS:
        raise BundleValidationError(
            "the release catalogue does not list "
            f"{EXPECTED_DRIVEN_JOINTS} driven joints",
            kind="catalogue",
        )
    limits: dict[str, tuple[float, float]] = {}
    for entry in joints:
        name = entry.get("urdfJoint")
        bounds = entry.get("limitsRad")
        if not name or not isinstance(bounds, list) or len(bounds) != 2:
            raise BundleValidationError(
                f"release catalogue entry {entry.get('key')!r} has no joint name or limit",
                kind="catalogue",
            )
        limits[str(name)] = (float(bounds[0]), float(bounds[1]))
    return limits


def _follower_names(catalogue: Mapping[str, Any]) -> set[str]:
    followers = catalogue.get("followers")
    if not isinstance(followers, list) or len(followers) != EXPECTED_FOLLOWER_JOINTS:
        raise BundleValidationError(
            "the release catalogue does not list "
            f"{EXPECTED_FOLLOWER_JOINTS} follower joints",
            kind="catalogue",
        )
    names = {
        str(entry["urdfJoint"])
        for entry in followers
        if isinstance(entry, dict) and entry.get("urdfJoint")
    }
    if len(names) != EXPECTED_FOLLOWER_JOINTS:
        raise BundleValidationError(
            "the release catalogue repeats a follower joint name", kind="catalogue"
        )
    return names


def _joint_limit(entry: Mapping[str, Any]) -> tuple[float, float] | None:
    """The limit a model joint carries, in whichever field the builder wrote it."""
    bounds = entry.get("limitsRad")
    if isinstance(bounds, list) and len(bounds) == 2:
        return float(bounds[0]), float(bounds[1])
    limit = entry.get("limit")
    if isinstance(limit, (list, tuple)) and len(limit) == 2:
        return float(limit[0]), float(limit[1])
    if isinstance(limit, dict):
        lower, upper = limit.get("lower"), limit.get("upper")
        if isinstance(lower, (int, float)) and isinstance(upper, (int, float)):
            return float(lower), float(upper)
    return None


def _model_joints(model_doc: Mapping[str, Any]) -> dict[str, Mapping[str, Any]]:
    joints = model_doc.get("joints")
    if not isinstance(joints, list) or not joints:
        raise BundleValidationError(
            "model.json has no 'joints' list", kind="model", joint=None
        )
    found: dict[str, Mapping[str, Any]] = {}
    for entry in joints:
        if not isinstance(entry, dict):
            continue
        name = entry.get("name") or entry.get("jointName")
        if not name:
            continue
        name = str(name)
        if name in found:
            raise BundleValidationError(
                f"model.json lists joint {name} twice", kind="duplicate", joint=name
            )
        found[name] = entry
    return found


def _mesh_references(document: Any) -> list[str]:
    """Every ``*.glb`` path the model document names, wherever it names it."""
    found: list[str] = []

    def walk(node: Any) -> None:
        if isinstance(node, dict):
            for value in node.values():
                walk(value)
        elif isinstance(node, list):
            for value in node:
                walk(value)
        elif isinstance(node, str) and node.lower().endswith(".glb"):
            found.append(node)

    walk(document)
    return found


def _resolve_mesh_reference(bundle_root: str, reference: str) -> str:
    """The file a mesh reference points at, refusing anything outside the bundle."""
    normalized = reference.replace("\\", "/")
    while normalized.startswith("./"):
        normalized = normalized[2:]
    if normalized.startswith("/") or ".." in normalized.split("/"):
        raise BundleValidationError(
            f"model.json references the mesh {reference!r}, which is outside the bundle",
            kind="mesh",
        )
    candidates = [
        os.path.join(bundle_root, normalized),
        os.path.join(bundle_root, "meshes", normalized),
        os.path.join(bundle_root, "meshes", os.path.basename(normalized)),
    ]
    resolved_root = os.path.realpath(bundle_root)
    for candidate in candidates:
        if not os.path.isfile(candidate):
            continue
        resolved = os.path.realpath(candidate)
        if not resolved.startswith(resolved_root + os.sep):
            raise BundleValidationError(
                f"model.json references the mesh {reference!r}, which is outside the bundle",
                kind="mesh",
            )
        return resolved
    raise BundleValidationError(
        f"model.json references the mesh {reference!r}, which the bundle does not contain",
        kind="mesh",
    )


def validate_bundle(
    bundle_root: str, catalogue_path: str | None = None
) -> dict[str, Any]:
    """Check a bundle against the release before anything is swapped in.

    ``mapping.json`` is optional; the native model names its joints the way the joint
    catalogue does, so the catalogue decides which joints the bundle must describe. A
    bundle that disagrees is refused by name.
    """
    bundle_root = os.path.abspath(bundle_root)
    version_path = os.path.join(bundle_root, _PROVENANCE_VERSION)
    model_path = os.path.join(bundle_root, _PROVENANCE_MODEL)
    meshes_dir = os.path.join(bundle_root, "meshes")

    missing = [
        name
        for name, path in (
            (_PROVENANCE_VERSION, version_path),
            (_PROVENANCE_MODEL, model_path),
            ("meshes/", meshes_dir),
        )
        if not (os.path.isdir(path) if name.endswith("/") else os.path.isfile(path))
    ]
    if missing:
        raise BundleValidationError(
            "the bundle is missing " + ", ".join(missing), kind="layout"
        )

    version_doc = _read_json(version_path)
    if not isinstance(version_doc, dict) or not version_doc.get("version"):
        raise BundleValidationError("version.json has no version field", kind="layout")
    model_doc = _read_json(model_path)
    if not isinstance(model_doc, dict):
        raise BundleValidationError("model.json is not an object", kind="layout")

    mesh_names = sorted(
        name
        for name in os.listdir(meshes_dir)
        if name.endswith(".glb") and os.path.isfile(os.path.join(meshes_dir, name))
    )
    if not mesh_names:
        raise BundleValidationError("meshes/ contains no .glb files", kind="layout")

    catalogue = _catalogue_document(catalogue_path)
    driven_limits = _driven_limits(catalogue)
    follower_names = _follower_names(catalogue)

    joints = _model_joints(model_doc)
    expected = set(driven_limits) | follower_names
    present = set(joints)
    missing_joints = sorted(expected - present)
    if missing_joints:
        raise BundleValidationError(
            "model.json is missing the joint(s) "
            + ", ".join(missing_joints)
            + f" of the {EXPECTED_JOINTS} the release names",
            kind="missing",
            joint=missing_joints[0],
        )
    unexpected = sorted(present - expected)
    if unexpected:
        raise BundleValidationError(
            "model.json has the unexpected joint(s) " + ", ".join(unexpected),
            kind="unexpected",
            joint=unexpected[0],
        )

    for name, (release_lower, release_upper) in sorted(driven_limits.items()):
        bounds = _joint_limit(joints[name])
        if bounds is None:
            raise BundleValidationError(
                f"model.json joint {name} has no limit; the release has "
                f"[{release_lower}, {release_upper}]",
                kind="limit",
                joint=name,
            )
        lower, upper = bounds
        if (
            abs(lower - release_lower) > LIMIT_TOLERANCE_RAD
            or abs(upper - release_upper) > LIMIT_TOLERANCE_RAD
        ):
            raise BundleValidationError(
                f"model.json joint {name} has the limit [{lower}, {upper}]; the "
                f"release has [{release_lower}, {release_upper}]",
                kind="limit",
                joint=name,
            )

    for reference in _mesh_references(model_doc):
        _resolve_mesh_reference(bundle_root, reference)

    return {
        "version": str(version_doc["version"]),
        "joints": len(joints),
        "drivenJoints": len(driven_limits),
        "followers": len(follower_names),
        "links": len(model_doc.get("links") or []),
        "meshes": len(mesh_names),
        "mapping": os.path.isfile(os.path.join(bundle_root, "mapping.json")),
    }


def _sha256_of_file(path: str) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _content_root(extracted: str) -> str:
    """The directory inside the archive that carries the bundle.

    A release archive wraps the bundle in one folder; a bundle zipped from its own
    directory does not.
    """
    entries = [entry for entry in os.listdir(extracted) if not entry.startswith(".")]
    if len(entries) == 1:
        only = os.path.join(extracted, entries[0])
        if os.path.isdir(only) and os.path.isfile(
            os.path.join(only, _PROVENANCE_VERSION)
        ):
            return only
    return extracted


def _extract(zip_path: str, staging: str) -> str:
    staging_root = os.path.realpath(staging)
    with zipfile.ZipFile(zip_path) as archive:
        for member in archive.infolist():
            target = os.path.realpath(os.path.join(staging, member.filename))
            if not target.startswith(staging_root + os.sep) and target != staging_root:
                raise BundleValidationError(
                    f"the archive entry {member.filename!r} is outside the bundle",
                    kind="archive",
                )
        archive.extractall(staging)
    return _content_root(staging)


def _swap_in(bundle_root: str, dest: str, previous: str) -> bool:
    """Put the new bundle at ``dest`` and keep the old one at ``previous``.

    Returns whether there was a bundle at ``dest`` to keep: a first install has nothing
    to fall back to, and a failed first install has to leave no bundle at all rather than
    the half-installed one.
    """
    if os.path.exists(previous):
        shutil.rmtree(previous, ignore_errors=True)
    had_previous = os.path.exists(dest)
    if had_previous:
        os.rename(dest, previous)
    try:
        os.rename(bundle_root, dest)
    except OSError:
        if not os.path.exists(dest) and had_previous and os.path.exists(previous):
            os.rename(previous, dest)
        raise
    return had_previous


def _restore_previous(dest: str, previous: str, had_previous: bool) -> None:
    """Undo ``_swap_in``: the previous bundle is the installed one again."""
    if not had_previous:
        shutil.rmtree(dest, ignore_errors=True)
        return
    if not os.path.exists(previous):
        logger.error("no previous robot model to restore at %s", previous)
        shutil.rmtree(dest, ignore_errors=True)
        return
    if os.path.exists(dest):
        shutil.rmtree(dest, ignore_errors=True)
    try:
        os.rename(previous, dest)
    except OSError:
        logger.exception("could not restore the previous robot model at %s", dest)


def _apply_database_install() -> dict[str, Any]:
    """Seed the joint data and clear the user poses inside one transaction.

    Nothing here commits until both halves ran; a failure rolls the whole transaction
    back, which is what makes the bundle swap undoable. The protected system poses
    (``Calibration`` and ``Startup/Resting``) are preserved by the pose reset.
    """
    from app.app import app, db
    from flask import has_app_context
    from service import pose_service
    from service.joint_service import seed_joint_data

    def run() -> dict[str, Any]:
        try:
            stats = seed_joint_data(db.session)
            poses = pose_service.delete_all_poses_for_install()
            db.session.commit()
        except Exception:
            db.session.rollback()
            raise
        return {"joints": stats, "poses": poses}

    if has_app_context():
        return run()
    with app.app_context():
        try:
            return run()
        finally:
            db.session.remove()


def _stamp_bundle_variant(bundle_root: str, variant: str) -> None:
    """Record the hardware variant a bundle is installed for in its version.json.

    A variant can be served by another variant's bundle - pib4edu installs the
    pib5edu model because the two are the same robot apart from the number of Servo
    Bricklets - so version.json would keep naming the bundle's variant. The installed
    copy names the variant it serves and keeps the bundle it came from as
    ``assetVariant``. Nothing verifies version.json against itself: ``sha256`` covers
    model.json and mapping.json only.
    """
    path = os.path.join(bundle_root, _PROVENANCE_VERSION)
    try:
        with open(path, encoding="utf-8") as handle:
            document = json.load(handle)
    except (OSError, json.JSONDecodeError):
        return
    if not isinstance(document, dict):
        return
    asset_variant = document.get("variant")
    if asset_variant == variant:
        return
    if isinstance(asset_variant, str) and asset_variant:
        document["assetVariant"] = asset_variant
    document["variant"] = variant
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(document, handle, indent=2, sort_keys=False)
        handle.write("\n")


def install_bundle(
    zip_path: str,
    dest_root: str,
    variant: str,
    *,
    seed_db: bool = True,
    expected_sha256: str | None = None,
    catalogue_path: str | None = None,
) -> dict[str, Any]:
    """Install one release bundle for one hardware variant.

    The bundle lands in ``<dest_root>/<variant>``. With ``seed_db`` the joint definition
    and the variant bindings are seeded and every user pose is deleted in the same
    transaction; the protected ``Calibration`` and ``Startup/Resting`` poses stay. A
    database error restores the bundle that was installed before. With ``seed_db=False``
    only the files are installed, which is what a packaging step or a file-only test
    needs.
    """
    if not variant:
        raise ValueError("a hardware variant is required to install a robot model")
    zip_path = os.path.abspath(zip_path)
    if not os.path.isfile(zip_path):
        raise InstallFailedError(f"bundle archive not found: {zip_path}")

    if expected_sha256:
        digest = _sha256_of_file(zip_path)
        if digest.lower() != expected_sha256.lower():
            raise InstallFailedError(
                f"sha256 mismatch: expected {expected_sha256.lower()}, got {digest}"
            )

    dest_root = os.path.abspath(dest_root)
    os.makedirs(dest_root, exist_ok=True)
    dest = os.path.join(dest_root, variant)
    previous = os.path.join(dest_root, f".{variant}.previous")

    staging = tempfile.mkdtemp(prefix=f".{variant}.staging-", dir=dest_root)
    had_previous = False
    try:
        bundle_root = _extract(zip_path, staging)
        summary = validate_bundle(bundle_root, catalogue_path)
        _stamp_bundle_variant(bundle_root, variant)
        had_previous = _swap_in(bundle_root, dest, previous)
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    shutil.rmtree(staging, ignore_errors=True)

    result: dict[str, Any] = {
        "variant": variant,
        "destination": dest,
        **summary,
    }
    if not seed_db:
        # No transaction to wait for: the previous bundle is not needed any more.
        shutil.rmtree(previous, ignore_errors=True)
        logger.info(
            "installed robot model %s for variant %s into %s (files only)",
            summary["version"],
            variant,
            dest,
        )
        return result

    try:
        database = _apply_database_install()
    except Exception as error:
        _restore_previous(dest, previous, had_previous)
        outcome = (
            "the previous bundle is active again"
            if had_previous
            else "no bundle is installed"
        )
        raise InstallFailedError(
            f"installing robot model {summary['version']} for variant {variant} failed "
            f"while writing the database ({error}); {outcome}"
        ) from error
    shutil.rmtree(previous, ignore_errors=True)

    result["database"] = database
    logger.info(
        "installed robot model %s for variant %s into %s: %s poses deleted",
        summary["version"],
        variant,
        dest,
        database["poses"]["deleted"],
    )
    return result
