#!/bin/bash
#
# Install the robot model (URDF reduction + joint mapping) the 3D tab loads.
#
# The model is not part of the images: it is a release asset of pib-rocks/pib-3d, so setup and
# update have to fetch it - a fresh installation without it answers 404 for
# /robot-model/model.json and the console shows "model.json: HTTP 404".
#
# It lands in the directory the flask container mounts as /data/robot-model
# ($APP_DIR/data/robot-model). When that directory is writable it is written there directly;
# otherwise (it is root-owned on an installed robot) it is written through the container, which
# writes through the same mount. Either way it survives a container recreate - what did NOT work
# was unpacking into the container's own filesystem, because `docker compose up` wipes that.
#
# Two layouts are installed, chosen by the hardware variant of this robot:
#
#   native (pib5advanced, pib5edu)
#       robot-model-<tag>-<variant>.zip, installed with tools/install_robot_model.py into
#       <robot-model>/<variant>/ so the API serves it for that variant. The sha256 comes from the
#       <variant>=<sha256> pin line of robot_model_version.txt.
#   legacy (pib4edu, pib4advanced, pib5museum, unknown or empty variant)
#       robot-model-<tag>.zip, unpacked into <robot-model>/ itself - the layout from before the
#       variant directories, exactly as it always was.
#
# Idempotent: when the installed version.json already names the requested tag, nothing is fetched.
# An archive is unpacked next to the target and then swapped in (the legacy unpack does the same),
# so a failed download never leaves a half-installed model behind.
#
# Overrides: PIB_ROBOT_MODEL_TAG, PIB_ROBOT_MODEL_SHA256, PIB_ROBOT_MODEL_URL,
#            PIB_ROBOT_MODEL_DIR (host directory), PIB_ROBOT_MODEL_PIN_FILE (the variant pins),
#            PIB_ROBOT_MODEL_SKIP_DB=1 (files only, no database write), PIB_HARDWARE_VARIANT,
#            PIB_HARDWARE_VARIANT_FILE, PIB_FLASK_CONTAINER.

set -uo pipefail

APP_DIR="${APP_DIR:-$HOME/app}"
CONTAINER="${PIB_FLASK_CONTAINER:-pib-backend-flask-app-1}"
CONTAINER_WAIT_SECONDS="${PIB_ROBOT_MODEL_CONTAINER_WAIT:-60}"
DEST="${PIB_ROBOT_MODEL_DIR:-$APP_DIR/data/robot-model}"
DEST_IN_CONTAINER="/data/robot-model"
LOG_PREFIX="${LOG_PREFIX:-robot-model}"
HARDWARE_VARIANT_FILE="${PIB_HARDWARE_VARIANT_FILE:-/etc/pib_hardware_variant}"
SKIP_DB="${PIB_ROBOT_MODEL_SKIP_DB:-0}"
# The variants a release publishes a native bundle for; every other variant keeps the
# legacy single-directory model.
NATIVE_VARIANTS="pib4edu pib5advanced pib5edu"
# One release bundle can serve two hardware variants: pib4edu and pib5edu are the same
# robot apart from the number of Servo Bricklets (3 vs 4) - same shell, same 26 driven
# joints, same drive directions - so a pib4edu robot installs the pib5edu bundle into
# its own directory; only the motor mapping in the database differs. Format:
# <hardware variant>=<bundle variant>.
BUNDLE_VARIANT_ALIASES="pib4edu=pib5edu"

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
TOOLS_DIR="${REPO_DIR}/tools"
# The pin lives next to pib_sdk_version.txt so a model release is one file to bump.
PIN_FILE="${PIB_ROBOT_MODEL_PIN_FILE:-${REPO_DIR}/robot_model_version.txt}"
DEFAULT_TAG="v0.14.0"
DEFAULT_SHA256="62dd66edae5f94a7ddd66bdf452487c47d6bde500f655fa66a9de6fd31bf5039"
if [ -f "$PIN_FILE" ]; then
    DEFAULT_TAG="$(sed -n '1p' "$PIN_FILE" | tr -d '[:space:]')"
    DEFAULT_SHA256="$(sed -n '2p' "$PIN_FILE" | tr -d '[:space:]')"
fi

TAG="${PIB_ROBOT_MODEL_TAG:-$DEFAULT_TAG}"

log() { echo "[${LOG_PREFIX}] $*"; }

have() { command -v "$1" >/dev/null 2>&1; }

# During a fresh setup-pib.sh run, usermod -aG docker pib has not taken effect
# in the already-running setup shell yet, so plain `docker` gets EACCES on
# /var/run/docker.sock while `sudo -n docker` works.
docker_cmd() {
    if docker ps >/dev/null 2>&1; then
        docker "$@"
    elif have sudo && sudo -n docker ps >/dev/null 2>&1; then
        sudo -n docker "$@"
    else
        docker "$@"
    fi
}

container_running() {
    docker_cmd ps --format '{{.Names}}' 2>/dev/null | grep -qx "$CONTAINER"
}

wait_for_container() {
    local waited=0
    while ! container_running; do
        if [ "$waited" -ge "$CONTAINER_WAIT_SECONDS" ]; then
            return 1
        fi
        if [ "$waited" -eq 0 ]; then
            log "waiting up to ${CONTAINER_WAIT_SECONDS}s for ${CONTAINER} to start"
        fi
        sleep 2
        waited=$((waited + 2))
    done
    return 0
}

version_of() {
    python3 -c 'import json,sys; print(json.load(open(sys.argv[1])).get("version",""))' "$1" 2>/dev/null
}

version_from_stdin() {
    python3 -c 'import json,sys; print(json.load(sys.stdin).get("version",""))' 2>/dev/null
}

# The version installed at a host path, or - when the mount copy is missing - the one
# an older installation left inside the container's own filesystem.
installed_version() {
    local host_path="$1"
    local container_path="$2"
    if [ -f "$host_path" ]; then
        version_of "$host_path"
        return 0
    fi
    docker_cmd exec "$CONTAINER" cat "$container_path" 2>/dev/null | version_from_stdin
}

# PIB_HARDWARE_VARIANT wins, then the variant setup-pib.sh recorded, then nothing: an
# unknown robot keeps the legacy model instead of guessing a variant it cannot prove.
resolve_variant() {
    local configured="${PIB_HARDWARE_VARIANT:-}"
    if [ -n "$(printf '%s' "$configured" | tr -d '[:space:]')" ]; then
        printf '%s' "$(printf '%s' "$configured" | tr -d '[:space:]')"
        return 0
    fi
    if [ -f "$HARDWARE_VARIANT_FILE" ]; then
        printf '%s' "$(tr -d '[:space:]' <"$HARDWARE_VARIANT_FILE" 2>/dev/null || true)"
        return 0
    fi
    printf '%s' ""
}

is_native_variant() {
    case " ${NATIVE_VARIANTS} " in
        *" $1 "*) return 0 ;;
        *) return 1 ;;
    esac
}

# The variant whose bundle a hardware variant installs: itself unless aliased.
bundle_variant_for() {
    local variant="$1"
    local alias
    for alias in ${BUNDLE_VARIANT_ALIASES//,/ }; do
        case "$alias" in
            "$variant"=*)
                printf '%s' "${alias#*=}"
                return 0
                ;;
        esac
    done
    printf '%s' "$variant"
}

# The sha256 pinned for one variant in robot_model_version.txt (<variant>=<sha256>).
# An empty or missing line is not a pin: the caller decides whether that is fatal.
pin_sha256_for_variant() {
    local variant="$1"
    local value
    [ -f "$PIN_FILE" ] || return 1
    value="$(
        sed -n "s/^[[:space:]]*${variant}[[:space:]]*=[[:space:]]*\([^#]*\).*$/\1/p" "$PIN_FILE" |
            head -n 1 | tr -d '[:space:]'
    )"
    [ -n "$value" ] || return 1
    printf '%s' "$value"
}

download() {
    local status=0
    if have curl; then
        # PR-2448: the release asset is ~100 MB over the robot's Wi-Fi. Retry every error
        # class curl knows, and once more with -4 when the connection itself failed (7) -
        # on a host with a broken IPv6 route curl picks AAAA and never connects.
        curl -fsSL \
            --retry "${PIB_CURL_RETRIES:-5}" \
            --retry-delay "${PIB_CURL_RETRY_DELAY:-3}" \
            --retry-all-errors \
            --connect-timeout 20 \
            --max-time 300 \
            "$1" -o "$2" || status=$?
        if [ "$status" -eq 7 ]; then
            log "curl could not connect; retrying once with -4 (IPv6 route)"
            status=0
            curl -fsSL -4 \
                --retry "${PIB_CURL_RETRIES:-5}" \
                --retry-delay "${PIB_CURL_RETRY_DELAY:-3}" \
                --retry-all-errors \
                --connect-timeout 20 \
                --max-time 300 \
                "$1" -o "$2" || status=$?
        fi
        [ "$status" -eq 0 ]
        return $?
    elif have wget; then
        wget -q --tries=5 --timeout=20 --retry-connrefused "$1" -O "$2"
    else
        log "neither curl nor wget available"
        return 1
    fi
}

verify_sha256() {
    local archive="$1"
    if ! echo "${SHA256}  ${archive}" | sha256sum -c - >/dev/null 2>&1; then
        log "sha256 mismatch for ${URL} (expected ${SHA256})"
        return 1
    fi
    return 0
}

UNPACK_PY=$(cat <<'PY'
import json
import pathlib
import shutil
import sys
import zipfile

archive = pathlib.Path(sys.argv[1])
dest = pathlib.Path(sys.argv[2])
staging = dest.parent / f"{dest.name}.new"

shutil.rmtree(staging, ignore_errors=True)
staging.mkdir(parents=True)
with zipfile.ZipFile(archive) as payload:
    payload.extractall(staging)

# Archives from the pib-3d release job carry a single top-level folder; flatten it.
if not (staging / "version.json").is_file():
    folders = [p for p in staging.iterdir() if p.is_dir()]
    if len(folders) == 1 and (folders[0] / "version.json").is_file():
        for item in list(folders[0].iterdir()):
            shutil.move(str(item), str(staging / item.name))
        folders[0].rmdir()

if not (staging / "model.json").is_file():
    raise SystemExit("model.json missing in the archive")
version = json.loads((staging / "version.json").read_text())
mapping = json.loads((staging / "mapping.json").read_text())

shutil.rmtree(dest, ignore_errors=True)
staging.rename(dest)
print(f"installed robot model {version.get('version')} ({len(mapping['joints'])} joints)")
PY
)

# The legacy install: unpack the whole archive into the model root itself.
install_legacy() {
    local archive="$1"
    local dest_parent
    dest_parent="$(dirname "$DEST")"
    # $APP_DIR/data is root-owned once the stack has run, so a plain login cannot create the
    # target there. Unpack through the container in that case: it writes through the same mount.
    if mkdir -p "$dest_parent" 2>/dev/null && [ -w "$dest_parent" ]; then
        log "unpacking into ${DEST}"
        if ! python3 -c "$UNPACK_PY" "$archive" "$DEST"; then
            log "unpacking failed - the installed model was left untouched"
            return 1
        fi
    elif wait_for_container; then
        log "unpacking into ${DEST_IN_CONTAINER} through ${CONTAINER} (host directory is not writable)"
        docker_cmd cp "$archive" "${CONTAINER}:/tmp/robot-model.zip" || {
            log "cannot copy the archive into ${CONTAINER}"
            return 1
        }
        if ! echo "$UNPACK_PY" | docker_cmd exec -i "$CONTAINER" python - /tmp/robot-model.zip "$DEST_IN_CONTAINER"; then
            docker_cmd exec "$CONTAINER" rm -f /tmp/robot-model.zip 2>/dev/null
            log "unpacking failed - the installed model was left untouched"
            return 1
        fi
        docker_cmd exec "$CONTAINER" rm -f /tmp/robot-model.zip 2>/dev/null
    else
        if ! docker_cmd info >/dev/null 2>&1; then
            log "docker is not usable for $(id -un) - is the docker group active for this session?"
            return 2
        fi
        log "neither ${dest_parent} is writable nor is ${CONTAINER} running after ${CONTAINER_WAIT_SECONDS}s - start the stack or run setup as root"
        return 1
    fi
    return 0
}

INSTALL_NATIVE_PY=$(cat <<'PY'
import sys

zip_path, dest_root, variant, skip_db = sys.argv[1:5]
if "/app" not in sys.path:
    sys.path.insert(0, "/app")

from service.install_service import BundleValidationError, InstallFailedError, install_bundle

seed_db = skip_db != "1"
try:
    if seed_db:
        from app.app import app
        with app.app_context():
            result = install_bundle(zip_path, dest_root, variant, seed_db=True)
    else:
        result = install_bundle(zip_path, dest_root, variant, seed_db=False)
except (BundleValidationError, InstallFailedError) as exc:
    print(f"invalid or failed bundle: {exc}", file=sys.stderr)
    raise SystemExit(1)

print(
    f"installed robot model {result['version']} for variant {result['variant']} "
    f"({result['joints']} joints, {result['meshes']} meshes) -> {result['destination']}"
)
PY
)

# The native install: install_service.install_bundle validates the bundle and swaps
# <dest>/<variant> in. Locally only for a files-only run on a writable data directory (unit
# tests, or a robot before the database exists); on a robot the code runs in the container so
# the same files and the database are written by one process that has both.
install_native() {
    local archive="$1"
    local dest_parent
    dest_parent="$(dirname "$DEST")"
    local -a host_args=(--from "$archive" --dest "$DEST" --variant "$VARIANT" --skip-db)

    if [ "$SKIP_DB" = "1" ] && mkdir -p "$dest_parent" 2>/dev/null && [ -w "$dest_parent" ]; then
        log "installing ${VARIANT} into ${TARGET_DIR}"
        if ! python3 "${TOOLS_DIR}/install_robot_model.py" "${host_args[@]}"; then
            log "installing ${VARIANT} failed - the installed model was left untouched"
            return 1
        fi
    elif wait_for_container; then
        log "installing ${VARIANT} into ${TARGET_IN_CONTAINER} through ${CONTAINER}"
        docker_cmd cp "$archive" "${CONTAINER}:/tmp/robot-model.zip" || {
            log "cannot copy the archive into ${CONTAINER}"
            return 1
        }
        if ! echo "$INSTALL_NATIVE_PY" | docker_cmd exec -i "$CONTAINER" python - /tmp/robot-model.zip "$DEST_IN_CONTAINER" "$VARIANT" "$SKIP_DB"; then
            docker_cmd exec "$CONTAINER" rm -f /tmp/robot-model.zip 2>/dev/null
            log "installing ${VARIANT} failed - the installed model was left untouched"
            return 1
        fi
        docker_cmd exec "$CONTAINER" rm -f /tmp/robot-model.zip 2>/dev/null
    else
        if ! docker_cmd info >/dev/null 2>&1; then
            log "docker is not usable for $(id -un) - is the docker group active for this session?"
            return 2
        fi
        log "cannot install ${VARIANT}: ${CONTAINER} is not running after ${CONTAINER_WAIT_SECONDS}s and ${dest_parent} is not writable for a files-only install (PIB_ROBOT_MODEL_SKIP_DB=1)"
        return 1
    fi
    return 0
}

if ! have python3; then
    log "python3 is required to unpack the model"
    exit 1
fi

VARIANT="$(resolve_variant)"

if is_native_variant "$VARIANT"; then
    MODEL_KIND="native"
    BUNDLE_VARIANT="$(bundle_variant_for "$VARIANT")"
    ASSET="robot-model-${TAG}-${BUNDLE_VARIANT}.zip"
    HOST_VERSION_FILE="${DEST}/${VARIANT}/version.json"
    CONTAINER_VERSION_FILE="${DEST_IN_CONTAINER}/${VARIANT}/version.json"
    TARGET_DIR="${DEST}/${VARIANT}"
    TARGET_IN_CONTAINER="${DEST_IN_CONTAINER}/${VARIANT}"
else
    MODEL_KIND="legacy"
    ASSET="robot-model-${TAG}.zip"
    HOST_VERSION_FILE="${DEST}/version.json"
    CONTAINER_VERSION_FILE="${DEST_IN_CONTAINER}/version.json"
fi
URL="${PIB_ROBOT_MODEL_URL:-https://github.com/pib-rocks/pib-3d/releases/download/${TAG}/${ASSET}}"

log "hardware variant '${VARIANT:-unknown}' uses the ${MODEL_KIND} model ${ASSET}"
if [ -n "${BUNDLE_VARIANT:-}" ] && [ "${BUNDLE_VARIANT}" != "${VARIANT}" ]; then
    log "hardware variant ${VARIANT} shares the ${BUNDLE_VARIANT} bundle (same shell, same joints); it is installed into ${TARGET_DIR}"
fi

current="$(installed_version "$HOST_VERSION_FILE" "$CONTAINER_VERSION_FILE")"
if [ "$current" = "$TAG" ]; then
    log "already installed: ${current}"
    exit 0
fi

if [ "$MODEL_KIND" = "native" ]; then
    if [ -n "${PIB_ROBOT_MODEL_SHA256:-}" ]; then
        SHA256="$PIB_ROBOT_MODEL_SHA256"
    elif SHA256="$(pin_sha256_for_variant "$BUNDLE_VARIANT")" && [ -n "$SHA256" ]; then
        :
    else
        SHA256=""
        log "no sha256 pinned for variant ${BUNDLE_VARIANT} in ${PIN_FILE} (expected a '${BUNDLE_VARIANT}=<sha256>' line) and PIB_ROBOT_MODEL_SHA256 is unset - refusing to install an unverified ${ASSET}"
        exit 1
    fi
else
    SHA256="${PIB_ROBOT_MODEL_SHA256:-$DEFAULT_SHA256}"
fi

workdir="$(mktemp -d)" || { log "cannot create a temporary directory"; exit 1; }
trap 'rm -rf "$workdir"' EXIT
archive="$workdir/robot-model.zip"

log "downloading ${TAG} from ${URL}"
if ! download "$URL" "$archive"; then
    log "download failed: ${URL}"
    exit 1
fi

verify_sha256 "$archive" || exit 1

if [ "$MODEL_KIND" = "native" ]; then
    install_native "$archive" || exit $?
else
    install_legacy "$archive" || exit $?
fi

# Verify through the container when it is up: that is what the 3D tab talks to.
if container_running; then
    seen="$(docker_cmd exec "$CONTAINER" cat "$CONTAINER_VERSION_FILE" 2>/dev/null | version_from_stdin)"
    if [ "$seen" != "$TAG" ]; then
        log "installed, but ${CONTAINER} does not see ${CONTAINER_VERSION_FILE} (is /data mounted from ${APP_DIR}/data?)"
        exit 1
    fi
    log "done: ${seen} (visible in ${CONTAINER})"
else
    if [ "$MODEL_KIND" = "native" ]; then
        seen="$(version_of "$HOST_VERSION_FILE")"
        if [ "$seen" != "$TAG" ]; then
            log "installed, but ${HOST_VERSION_FILE} does not report ${TAG}"
            exit 1
        fi
    fi
    log "done: ${TAG} (installed; ${CONTAINER} is not running yet)"
fi
