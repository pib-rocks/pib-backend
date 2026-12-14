import os

from flask import Blueprint, jsonify, request, send_file

from service import robot_model_service as rms

bp = Blueprint("robot_model_controller", __name__)


def _not_installed_response():
    return (
        jsonify(
            {
                "error": "no robot model installed",
                "hint": (
                    "run tools/install_robot_model.py --variant <hardware variant>"
                ),
            }
        ),
        404,
    )


def _version_query_matches() -> bool:
    """Whether the ``?v=`` token names the installed assets, so they can be immutable.

    A viewer appends the token to every asset URL: ``@pib/robot-view`` uses the model
    build (``version.json["modelBuild"]``, or ``model.json["build"]`` in an older
    bundle), while other callers pass the release version. Either token names exactly
    one installed bundle, so both are safe to cache forever; a missing, empty or
    unknown token is not.
    """
    token = request.args.get("v")
    if not token:
        return False
    return token in {
        value
        for value in (rms.installed_version(), rms.installed_model_build())
        if value
    }


def _cache_control_value() -> str:
    if _version_query_matches():
        return "public, max-age=31536000, immutable"
    return "no-cache"


def _send_installed_file(relative: str, mimetype: str | None = None):
    path = rms.file_path(relative)
    if path is None:
        return _not_installed_response()
    if_none_match = request.headers.get("If-None-Match")
    etag = rms.file_etag(path)
    if if_none_match and if_none_match.strip() == etag:
        return "", 304, {"Cache-Control": _cache_control_value(), "ETag": etag}
    response = send_file(path, mimetype=mimetype, conditional=False)
    response.headers["Cache-Control"] = _cache_control_value()
    response.headers["ETag"] = etag
    return response


@bp.route("/catalogue.json", methods=["GET"])
def get_catalogue():
    """The release joint catalogue the native viewer uses for its 26-row panel.

    The file is the release artifact (26 driven joints plus 18 followers), independent of the
    installed model bundle, so a viewer can load it before a model is installed.
    """
    path = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "joint_catalogue.json",
    )
    response = send_file(path, mimetype="application/json", conditional=False)
    response.headers["Cache-Control"] = "no-cache"
    return response


@bp.route("/manifest.json", methods=["GET"])
def get_manifest():
    manifest = rms.load_manifest()
    if manifest is None:
        return _not_installed_response()
    response = jsonify(manifest)
    version_path = rms.file_path("version.json")
    if version_path:
        response.headers["Cache-Control"] = _cache_control_value()
        etag = rms.file_etag(version_path)
        response.headers["ETag"] = etag
        if_none_match = request.headers.get("If-None-Match")
        if if_none_match and if_none_match.strip() == etag:
            return "", 304, {"Cache-Control": _cache_control_value(), "ETag": etag}
    return response


@bp.route("/variants", methods=["GET"])
def get_variants():
    """The installed variant bundles and the one this robot serves.

    A robot can carry more than one model release (an advanced and an edu robot differ
    in their motor layout, not in their shell); the console picks neither - it reads
    which one is active here and falls back to the served model.
    """
    installed = rms.installed_variants()
    active = rms.active_variant()
    return jsonify(
        {
            "variants": installed,
            "active": active if active in installed else None,
            "served": rms.served_variant(),
        }
    )


@bp.route("/model.json", methods=["GET"])
def get_model_json():
    return _send_installed_file("model.json", mimetype="application/json")


@bp.route("/mapping.json", methods=["GET"])
def get_mapping_json():
    if not rms.is_installed():
        return _not_installed_response()
    path = rms.file_path("mapping.json")
    if path is None:
        # The native model needs no mapping; the manifest carries the joint sets instead.
        return (
            jsonify(
                {
                    "error": "the installed robot model has no mapping",
                    "hint": "read jointNames and jointKeys from /robot-model/manifest.json",
                }
            ),
            404,
        )
    return _send_installed_file("mapping.json", mimetype="application/json")


@bp.route("/meshes/<name>", methods=["GET"])
def get_mesh(name: str):
    path = rms.resolve_mesh(name)
    if path is None:
        if not rms.is_installed():
            return _not_installed_response()
        return jsonify({"error": "mesh not found"}), 404
    if_none_match = request.headers.get("If-None-Match")
    etag = rms.file_etag(path)
    if if_none_match and if_none_match.strip() == etag:
        return (
            "",
            304,
            {
                "Cache-Control": _cache_control_value(),
                "ETag": etag,
            },
        )
    response = send_file(path, mimetype="model/gltf-binary", conditional=False)
    response.headers["Cache-Control"] = _cache_control_value()
    response.headers["ETag"] = etag
    return response
