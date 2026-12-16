#!/bin/bash
#
# Host-side executor for backend update requests.  This must never run in the
# flask-app container: rebuilding the stack recreates that container.

set -Eeuo pipefail

UPDATE_DIR="${PIB_UPDATE_DIR:-/home/pib/app/.update}"
BACKEND_DIR="${PIB_BACKEND_DIR:-/home/pib/app/pib-backend}"
CEREBRA_DIR="${PIB_CEREBRA_DIR:-/home/pib/app/cerebra}"
REQUEST_FILE="$UPDATE_DIR/request.json"
STATUS_FILE="$UPDATE_DIR/status.json"
RUNNER_LOCK="$UPDATE_DIR/runner.lock"
DEPLOYMENT_LOCK="$UPDATE_DIR/deployment.lock"
DEPLOYMENT_RECOVERY_HELPER="$UPDATE_DIR/deployment_recovery.py"
CANCEL_FILE="$UPDATE_DIR/cancel.json"
CHECK_FILE="$UPDATE_DIR/check.json"
AVAILABLE_FILE="$UPDATE_DIR/available.json"
CHECK_HELPER="$BACKEND_DIR/setup/update_check.py"
RELEASE_HELPER="$BACKEND_DIR/setup/update_releases.py"
if [ "${1:-}" = "--check" ]; then
    LOG_FILE="$UPDATE_DIR/check.log"
else
    LOG_FILE="$UPDATE_DIR/update.log"
fi
MIN_FREE_KIB="${PIB_UPDATE_MIN_FREE_KIB:-8388608}"
IMAGE_SET_KIB="${PIB_UPDATE_IMAGE_SET_KIB:-20971520}"
BUILD_CACHE_HEADROOM_KIB="${PIB_UPDATE_BUILD_CACHE_HEADROOM_KIB:-4194304}"
case "$MIN_FREE_KIB" in
    '' | *[!0-9]*) MIN_FREE_KIB=8388608 ;;
esac
case "$IMAGE_SET_KIB" in
    '' | *[!0-9]*) IMAGE_SET_KIB=20971520 ;;
esac
case "$BUILD_CACHE_HEADROOM_KIB" in
    '' | *[!0-9]*) BUILD_CACHE_HEADROOM_KIB=4194304 ;;
esac
VERIFY_ATTEMPTS="${PIB_UPDATE_VERIFY_ATTEMPTS:-30}"
VERIFY_INTERVAL_SECONDS="${PIB_UPDATE_VERIFY_INTERVAL_SECONDS:-5}"
MAX_ATTEMPTS="${PIB_UPDATE_MAX_ATTEMPTS:-3}"
RETRY_DELAY_SECONDS="${PIB_UPDATE_RETRY_DELAY_SECONDS:-300}"
# PR-2448: a registry pull is retried per service, with a bounded number of attempts and a
# linear backoff. The Pi's Wi-Fi drops long connections, and `docker compose pull` of ten
# services in parallel made every one of them fail together.
PULL_MAX_ATTEMPTS="${PIB_PULL_MAX_ATTEMPTS:-3}"
PULL_RETRY_DELAY_SECONDS="${PIB_PULL_RETRY_DELAY_SECONDS:-10}"
# Git over a flaky link: retried, but never for `ls-remote --exit-code`'s "ref absent" (2).
GIT_RETRIES="${PIB_GIT_RETRIES:-4}"
GIT_RETRY_DELAY="${PIB_GIT_RETRY_DELAY:-3}"
case "$MAX_ATTEMPTS" in
    '' | *[!0-9]*) MAX_ATTEMPTS=3 ;;
esac
[ "$MAX_ATTEMPTS" -ge 1 ] || MAX_ATTEMPTS=3
case "$RETRY_DELAY_SECONDS" in
    '' | *[!0-9]*) RETRY_DELAY_SECONDS=300 ;;
esac
case "$PULL_MAX_ATTEMPTS" in
    '' | *[!0-9]*) PULL_MAX_ATTEMPTS=3 ;;
esac
[ "$PULL_MAX_ATTEMPTS" -ge 1 ] || PULL_MAX_ATTEMPTS=1
case "$PULL_RETRY_DELAY_SECONDS" in
    '' | *[!0-9]*) PULL_RETRY_DELAY_SECONDS=10 ;;
esac
case "$GIT_RETRIES" in
    '' | *[!0-9]*) GIT_RETRIES=4 ;;
esac
[ "$GIT_RETRIES" -ge 1 ] || GIT_RETRIES=1
case "$GIT_RETRY_DELAY" in
    '' | *[!0-9]*) GIT_RETRY_DELAY=3 ;;
esac
HEALTHCHECK="$BACKEND_DIR/setup/update_healthcheck.py"
PIB_SDK_VERIFY="$BACKEND_DIR/setup/pib_sdk_verify.py"
BACKEND_IMAGES_HELPER="$BACKEND_DIR/setup/update_backend_images.py"
WATCHDOG_DECIDER="$BACKEND_DIR/setup/update_watchdog.py"
STATUS_READER="$BACKEND_DIR/setup/update_status_reader.py"
WATCHDOG_HELPER="/usr/local/sbin/pib-update-watchdog"
WATCHDOG_TARGET_FILE="$UPDATE_DIR/watchdog.target"
WATCHDOG_BUILD_TIMEOUT_US="${PIB_UPDATE_WATCHDOG_BUILD_TIMEOUT_US:-1800000000}"
# Develop checkouts are not tagged. Passing this marker as APP_VERSION keeps the
# image off the compose-file fallback, which would otherwise report an old release.
DEVELOP_VERSION_MARKER="develop"

JOB_ID="unknown"
CHANNEL="unknown"
FORCE="false"
REQUESTED_AT="unknown"
STARTED_AT="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
CURRENT_STATE="preflight"
BACKEND_BEFORE="unknown"
CEREBRA_BEFORE="unknown"
BACKEND_TARGET="unknown"
CEREBRA_TARGET="unknown"
# D12 (PR-1794): only a service that RAN BEFORE the update and is gone afterwards
# fails the gate; pre-existing damage is reported instead of blocking, because the
# strict rule blocked the update that would have fixed the damage.
BACKEND_SERVICES_BEFORE=""
CEREBRA_SERVICES_BEFORE=""
VOICE_CONTAINER="${PIB_VOICE_CONTAINER:-pib-backend-ros-voice-assistant-1}"
VOICE_HEALTH_BEFORE=""
VOICE_KEY_READY_BEFORE="0"
REGRESSIONS=""
UNHEALTHY_SERVICES=""
# PR-2448: why the last registry pull failed (manifest_missing / transient_network /
# unknown, empty when the pull was not attempted). build_*_stack decides from it whether
# the local source build is worth starting.
BACKEND_PULL_FAILURE_REASON=""
CEREBRA_PULL_FAILURE_REASON=""
ATTEMPT=1
PREDECESSOR_INTERRUPTED="false"
PREDECESSOR_STATE="unknown"
PREVIOUS_APP_VERSION=""
WATCHDOG_ORIGINAL_US=""
WATCHDOG_RESTORE_NEEDED="false"
# Set only when this update is about to change the model store, so a later
# rollback can put the previous blobs back. Empty means the store was not touched.
MODEL_STORE_SNAPSHOT=""

mkdir -p "$UPDATE_DIR"
touch "$LOG_FILE"
exec >>"$LOG_FILE" 2>&1

log() {
    printf '[%s] %s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$*"
}

# Map `print LEVEL message` from sourced setup helpers onto log() so helper
# output stays in the update log.
print() {
    local level="$1"
    local text="${2:-}"
    if [ -z "$text" ]; then
        text="$level"
        level="INFO"
    fi
    log "${level}: ${text}"
}

# ---- retry helpers (PR-2448) ---------------------------------------------------------------
# The robot's link is Wi-Fi: a long download or a `docker compose pull` of ten services in
# parallel is interrupted by a single roaming event. Each retry helper is bounded and
# configurable, so the unit tests run them with sleeps set to 0.

# git_with_retry ARGS...: run git, retrying transport/DNS/TLS failures. Exit 2 is git
# `ls-remote --exit-code` answering "the remote is fine, that ref does not exist", so it is
# returned at once instead of being retried four times.
git_with_retry() {
    local attempt=1 status=0
    while :; do
        status=0
        git "$@" || status=$?
        if [ "$status" -eq 0 ]; then
            return 0
        fi
        if [ "$status" -eq 2 ]; then
            return 2
        fi
        if [ "$attempt" -ge "$GIT_RETRIES" ]; then
            return "$status"
        fi
        log "git $* failed (exit ${status}); retrying in ${GIT_RETRY_DELAY}s (attempt ${attempt}/${GIT_RETRIES})"
        sleep "$GIT_RETRY_DELAY"
        attempt=$((attempt + 1))
    done
}

# classify_pull_log FILE: manifest_missing, transient_network or unknown.
classify_pull_log() {
    local file="$1"
    local reason
    reason="$(python3 "$BACKEND_IMAGES_HELPER" classify-pull <"$file" 2>/dev/null || true)"
    case "$reason" in
        manifest_missing | transient_network | unknown) printf '%s\n' "$reason" ;;
        *) printf '%s\n' unknown ;;
    esac
}

# pull_service_with_retry LOGFILE LABEL COMMAND...: run one compose pull, appending its
# output to LOGFILE. A missing manifest/image is returned at once (the build fallback has
# to start now); a transient network failure is retried up to PULL_MAX_ATTEMPTS times.
# Sets PULL_FAILURE_REASON and returns the command's last exit status.
pull_service_with_retry() {
    local log_file="$1"
    local label="$2"
    shift 2
    local attempt=1 status=0 reason attempt_log

    attempt_log="$(mktemp)" || return 1
    while :; do
        : >"$attempt_log"
        status=0
        "$@" >"$attempt_log" 2>&1 || status=$?
        cat "$attempt_log" >>"$log_file"
        if [ "$status" -eq 0 ]; then
            rm -f "$attempt_log"
            PULL_FAILURE_REASON=""
            return 0
        fi
        reason="$(classify_pull_log "$attempt_log")"
        PULL_FAILURE_REASON="$reason"
        if [ "$reason" = "manifest_missing" ]; then
            rm -f "$attempt_log"
            log "WARNING: ${label} pull failed (exit ${status}): manifest or image is missing; not retrying"
            return "$status"
        fi
        if [ "$reason" != "transient_network" ] || [ "$attempt" -ge "$PULL_MAX_ATTEMPTS" ]; then
            rm -f "$attempt_log"
            log "WARNING: ${label} pull failed after ${attempt} attempt(s) (${reason}, exit ${status})"
            return "$status"
        fi
        log "WARNING: ${label} pull failed (${reason}, exit ${status}); retrying in $((attempt * PULL_RETRY_DELAY_SECONDS))s (attempt ${attempt}/${PULL_MAX_ATTEMPTS})"
        sleep "$((attempt * PULL_RETRY_DELAY_SECONDS))"
        attempt=$((attempt + 1))
    done
}

# pull_compose_project LOGFILE COMPOSE...: pull the project's services one after another.
# A single `docker compose pull` starts every service at once; on a Pi that starves the
# link and turns one dropped connection into a failed update. Falls back to one `pull`
# when the project reports no services (a stub or a compose file without services).
# Sets PULL_FAILURE_REASON and returns the failing pull's exit status.
pull_compose_project() {
    local log_file="$1"
    shift
    local -a compose=("$@")
    local -a services=()
    local service status=0

    : >"$log_file"
    PULL_FAILURE_REASON=""
    mapfile -t services < <("${compose[@]}" config --services 2>/dev/null | sed '/^[[:space:]]*$/d')
    if [ "${#services[@]}" -eq 0 ]; then
        status=0
        pull_service_with_retry "$log_file" "compose" "${compose[@]}" pull || status=$?
        [ "$status" -eq 0 ] || log "Compose project pull failed (exit ${status}): $(tr '\n' ' ' <"$log_file" | sed 's/  */ /g')"
        return "$status"
    fi
    for service in "${services[@]}"; do
        status=0
        pull_service_with_retry "$log_file" "$service" "${compose[@]}" pull "$service" || status=$?
        if [ "$status" -ne 0 ]; then
            log "Service ${service} could not be pulled (exit ${status}): $(tr '\n' ' ' <"$log_file" | sed 's/  */ /g')"
            return "$status"
        fi
    done
    return 0
}

read_remote_revision() {
    local name="$1"
    local directory="$2"
    local output
    REMOTE_TARGET="unknown"
    REMOTE_ERROR=""
    if ! output="$(git_with_retry -C "$directory" ls-remote origin "$BRANCH" 2>&1)"; then
        REMOTE_ERROR="$output"
    else
        REMOTE_TARGET="$(printf '%s\n' "$output" | awk 'NR == 1 {print $1}')"
        if [ -z "$REMOTE_TARGET" ]; then
            REMOTE_TARGET="unknown"
            REMOTE_ERROR="Remote branch $BRANCH was not found"
        fi
    fi
    if [ -n "$REMOTE_ERROR" ]; then
        log "$name remote check failed: $(printf '%s' "$REMOTE_ERROR" | tr '\n' ' ')"
    fi
}

run_check() {
    trap 'rm -f "$CHECK_FILE"' EXIT
    if [ ! -f "$CHECK_FILE" ]; then
        log "No update availability request is queued"
        return 0
    fi

    local parsed
    if ! parsed="$(python3 "$CHECK_HELPER" validate-request "$CHECK_FILE" 2>&1)"; then
        log "Invalid check.json: $parsed"
        return 1
    fi
    eval "$parsed"

    if [ -f "$REQUEST_FILE" ]; then
        log "Refusing update availability check while an update job is active"
        return 0
    fi

    local backend_installed cerebra_installed
    backend_installed="$(git -C "$BACKEND_DIR" rev-parse HEAD 2>/dev/null || printf unknown)"
    cerebra_installed="$(git -C "$CEREBRA_DIR" rev-parse HEAD 2>/dev/null || printf unknown)"

    local backend_target backend_error cerebra_target cerebra_error
    read_remote_revision "pib-backend" "$BACKEND_DIR"
    backend_target="$REMOTE_TARGET"
    backend_error="$REMOTE_ERROR"
    read_remote_revision "cerebra" "$CEREBRA_DIR"
    cerebra_target="$REMOTE_TARGET"
    cerebra_error="$REMOTE_ERROR"

    git -C "$BACKEND_DIR" fetch --tags --force --quiet origin >/dev/null 2>&1 || log "pib-backend tag fetch skipped"
    git -C "$CEREBRA_DIR" fetch --tags --force --quiet origin >/dev/null 2>&1 || log "cerebra tag fetch skipped"

    local checked_at spec_file releases_file
    checked_at="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
    spec_file="$UPDATE_DIR/.check-spec.json"
    releases_file="$UPDATE_DIR/.releases.json"
    rm -f "$releases_file"
    if [ "$CHANNEL" = "release" ]; then
        if ! python3 "$RELEASE_HELPER" discover "$releases_file"; then
            log "Release discovery could not write a result"
        fi
    fi
    CHECK_ID="${CHECK_ID:-}" CHANNEL="$CHANNEL" CHECKED_AT="$checked_at" \
        SPEC_FILE="$spec_file" AVAILABLE_FILE="$AVAILABLE_FILE" \
        RELEASES_FILE="$releases_file" \
        BACKEND_INSTALLED="$backend_installed" BACKEND_TARGET="$backend_target" \
        BACKEND_ERROR="$backend_error" CEREBRA_INSTALLED="$cerebra_installed" \
        CEREBRA_TARGET="$cerebra_target" CEREBRA_ERROR="$cerebra_error" \
        python3 - <<'PY'
import json
import os
from pathlib import Path

previous = None
available = Path(os.environ["AVAILABLE_FILE"])
if available.is_file():
    try:
        loaded = json.loads(available.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError):
        loaded = None
    if isinstance(loaded, dict):
        loaded.pop("previous", None)
        previous = loaded
releases = None
releases_path = Path(os.environ.get("RELEASES_FILE", ""))
if os.environ.get("CHANNEL") == "release" and releases_path.is_file():
    try:
        loaded_releases = json.loads(releases_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError):
        loaded_releases = {
            "releases": [],
            "incomplete": [],
            "excluded": [],
            "latestInstallable": None,
            "error": "Release discovery result could not be read",
        }
    if isinstance(loaded_releases, dict):
        releases = loaded_releases
spec = {
    "checkedAt": os.environ["CHECKED_AT"],
    "checkId": os.environ.get("CHECK_ID") or None,
    "channel": os.environ["CHANNEL"],
    "state": "completed",
    "previous": previous,
    "installed": {
        "pib-backend": os.environ["BACKEND_INSTALLED"],
        "cerebra": os.environ["CEREBRA_INSTALLED"],
    },
    "remote": {
        "pib-backend": {
            "target": os.environ["BACKEND_TARGET"],
            "error": os.environ["BACKEND_ERROR"],
        },
        "cerebra": {
            "target": os.environ["CEREBRA_TARGET"],
            "error": os.environ["CEREBRA_ERROR"],
        },
    },
    "releases": releases,
}
Path(os.environ["SPEC_FILE"]).write_text(json.dumps(spec), encoding="utf-8")
PY
    python3 "$CHECK_HELPER" commit "$spec_file" "$AVAILABLE_FILE"
    rm -f "$spec_file" "$releases_file"
    log "Update availability check completed for channel $CHANNEL check ${CHECK_ID:-unknown}"
}

if [ "${1:-}" = "--check" ]; then
    run_check
    exit $?
fi

write_status() {
    local state="$1"
    local message="$2"
    STATE="$state" MESSAGE="$message" JOB_ID="$JOB_ID" CHANNEL="$CHANNEL" \
        STARTED_AT="$STARTED_AT" STATUS_FILE="$STATUS_FILE" \
        UNHEALTHY_SERVICES="${UNHEALTHY_SERVICES:-}" ATTEMPT="$ATTEMPT" \
        MAX_ATTEMPTS="$MAX_ATTEMPTS" \
        PREDECESSOR_INTERRUPTED="$PREDECESSOR_INTERRUPTED" python3 - <<'PY'
import json
import os
import tempfile
from datetime import datetime, timezone

document = {
    "schemaVersion": 1,
    "jobId": os.environ["JOB_ID"],
    "channel": os.environ["CHANNEL"],
    "state": os.environ["STATE"],
    "message": os.environ["MESSAGE"],
    "startedAt": os.environ["STARTED_AT"],
    "updatedAt": datetime.now(timezone.utc).isoformat(),
    "attempt": int(os.environ["ATTEMPT"]),
    "maxAttempts": int(os.environ["MAX_ATTEMPTS"]),
    "predecessorInterrupted": os.environ["PREDECESSOR_INTERRUPTED"] == "true",
}
# Reported, never blocking (D12): services that were already down before the update.
unhealthy = sorted(name for name in os.environ.get("UNHEALTHY_SERVICES", "").split() if name)
if unhealthy:
    document["unhealthyServices"] = unhealthy
path = os.environ["STATUS_FILE"]
descriptor, temporary = tempfile.mkstemp(prefix=".status.json.", dir=os.path.dirname(path))
try:
    with os.fdopen(descriptor, "w", encoding="utf-8") as output:
        json.dump(document, output, sort_keys=True)
        output.write("\n")
        output.flush()
        os.fsync(output.fileno())
    os.replace(temporary, path)
except BaseException:
    try:
        os.unlink(temporary)
    except FileNotFoundError:
        pass
    raise
PY
    CURRENT_STATE="$state"
    log "$state: $message"
}

fail() {
    local message="$1"
    write_status "failed" "$message"
    rm -f "$REQUEST_FILE"
    exit 1
}

check_cancel() {
    if [ -f "$CANCEL_FILE" ]; then
        rm -f "$CANCEL_FILE"
        fail "Update cancelled by API request"
    fi
}

load_request() {
    [ -f "$REQUEST_FILE" ] || fail "request.json is missing"
    local parsed
    if ! parsed=$(REQUEST_FILE="$REQUEST_FILE" python3 - <<'PY'
import json
import os
import re
import shlex

with open(os.environ["REQUEST_FILE"], encoding="utf-8") as source:
    request = json.load(source)
required = {
    "jobId": str,
    "requestedAt": str,
    "actor": str,
    "channel": str,
    "force": bool,
    "confirmation": str,
}
for name, expected_type in required.items():
    value = request.get(name)
    if type(value) is not expected_type or (expected_type is str and not value.strip()):
        raise ValueError(f"invalid request field: {name}")
if request["channel"] not in {"release", "develop"}:
    raise ValueError("invalid request channel")
if request["confirmation"] != "UPDATE":
    raise ValueError("invalid confirmation token")
release = request.get("release", "")
if release is None:
    release = ""
if not isinstance(release, str) or (
    release and not re.fullmatch(r"v(?:0|[1-9]\d*)\.(?:0|[1-9]\d*)\.(?:0|[1-9]\d*)", release)
):
    raise ValueError("invalid request field: release")
backend_pin = ""
cerebra_pin = ""
targets = request.get("targets")
if targets is not None:
    if not isinstance(targets, dict):
        raise ValueError("invalid request field: targets")
    for name in ("pib-backend", "cerebra"):
        value = targets.get(name)
        if not isinstance(value, str) or not re.fullmatch(r"[0-9a-f]{40}", value):
            raise ValueError(f"invalid request field: targets.{name}")
    backend_pin = targets["pib-backend"]
    cerebra_pin = targets["cerebra"]
print("JOB_ID=" + shlex.quote(request["jobId"]))
print("REQUESTED_AT=" + shlex.quote(request["requestedAt"]))
print("CHANNEL=" + shlex.quote(request["channel"]))
print("FORCE=" + ("true" if request["force"] else "false"))
print("RELEASE_TAG=" + shlex.quote(release))
print("BACKEND_PIN=" + shlex.quote(backend_pin))
print("CEREBRA_PIN=" + shlex.quote(cerebra_pin))
PY
    ); then
        fail "request.json is invalid"
    fi
    eval "$parsed"
}

load_predecessor_status() {
    local parsed
    if ! parsed="$(python3 "$STATUS_READER" "$STATUS_FILE" "$JOB_ID" 2>&1)"; then
        log "WARNING: could not inspect predecessor status; starting attempt 1: $parsed"
        return 0
    fi
    eval "$parsed"
    if [ "$PREDECESSOR_INTERRUPTED" = "true" ]; then
        log "WARNING: interrupted predecessor detected in state $PREDECESSOR_STATE; continuing job $JOB_ID as attempt $ATTEMPT"
    fi
}

enforce_retry_policy() {
    local exceeded delay_remaining
    if [ "$PREDECESSOR_INTERRUPTED" != "true" ]; then
        return 0
    fi
    if ! exceeded="$(python3 "$STATUS_READER" exceeded_attempt_limit "$STATUS_FILE" "$JOB_ID" "$MAX_ATTEMPTS" 2>&1)"; then
        log "WARNING: could not evaluate attempt limit; continuing: $exceeded"
        exceeded="false"
    fi
    if [ "$exceeded" = "true" ]; then
        write_status "failed" "Update retry limit of ${MAX_ATTEMPTS} attempts exceeded for job $JOB_ID; not starting another build. See $LOG_FILE"
        rm -f "$REQUEST_FILE" "$CANCEL_FILE"
        exit 1
    fi
    # The first attempt of a job never waits, even if leftover status looks interrupted.
    [ "$ATTEMPT" -gt 1 ] || return 0
    if ! delay_remaining="$(python3 "$STATUS_READER" retry_delay_remaining "$STATUS_FILE" "$RETRY_DELAY_SECONDS" 2>&1)"; then
        log "WARNING: could not evaluate retry delay; continuing without wait: $delay_remaining"
        return 0
    fi
    case "$delay_remaining" in
        '' | *[!0-9]*)
            log "WARNING: retry delay reader returned '$delay_remaining'; continuing without wait"
            return 0
            ;;
    esac
    if [ "$delay_remaining" -gt 0 ]; then
        log "Waiting ${delay_remaining}s before attempt $ATTEMPT of $MAX_ATTEMPTS (PIB_UPDATE_RETRY_DELAY_SECONDS=$RETRY_DELAY_SECONDS)"
        sleep "$delay_remaining"
    fi
}

restore_watchdog() {
    [ "$WATCHDOG_RESTORE_NEEDED" = "true" ] || return 0
    WATCHDOG_RESTORE_NEEDED="false"
    if ! printf '%s\n' "$WATCHDOG_ORIGINAL_US" > "$WATCHDOG_TARGET_FILE"; then
        log "WARNING: could not write watchdog restore target; the update result is unchanged"
        return 0
    fi
    if sudo -n "$WATCHDOG_HELPER"; then
        log "Restored systemd watchdog timeout to ${WATCHDOG_ORIGINAL_US}us"
    else
        log "WARNING: could not restore systemd watchdog timeout with $WATCHDOG_HELPER"
    fi
    rm -f "$WATCHDOG_TARGET_FILE" || true
}

# executor.json is the liveness signal. service.json only records installation.
# The parent writes it immediately; the child refreshes it during long builds.
HEARTBEAT_PID=""
write_executor_heartbeat() {
    JOB_ID="$JOB_ID" UPDATE_DIR="$UPDATE_DIR" python3 - <<'PY'
import json
import os
import tempfile
from datetime import datetime, timezone

directory = os.environ["UPDATE_DIR"]
document = {
    "schemaVersion": 1,
    "jobId": os.environ["JOB_ID"],
    "updatedAt": datetime.now(timezone.utc).isoformat(),
    "pid": os.getppid(),
}
path = os.path.join(directory, "executor.json")
descriptor, temporary = tempfile.mkstemp(prefix=".executor.json.", dir=directory)
try:
    with os.fdopen(descriptor, "w", encoding="utf-8") as output:
        json.dump(document, output, sort_keys=True)
        output.write("\n")
        output.flush()
        os.fsync(output.fileno())
    os.chmod(temporary, 0o660)
    os.replace(temporary, path)
except BaseException:
    try:
        os.unlink(temporary)
    except FileNotFoundError:
        pass
    raise
PY
}

start_heartbeat() {
    write_executor_heartbeat
    (
        while true; do
            sleep 30
            write_executor_heartbeat || true
        done
    ) &
    HEARTBEAT_PID=$!
}

stop_heartbeat() {
    if [ -n "${HEARTBEAT_PID:-}" ]; then
        kill "$HEARTBEAT_PID" 2>/dev/null || true
        wait "$HEARTBEAT_PID" 2>/dev/null || true
        HEARTBEAT_PID=""
    fi
}

on_runner_exit() {
    # A failing EXIT handler must not replace the terminal status via the ERR trap.
    trap - ERR
    stop_heartbeat || true
    restore_watchdog || true
    return 0
}

extend_watchdog_for_build() {
    local current_display original_us target_us
    current_display="$(systemctl show --property=RuntimeWatchdogUSec --value 2>/dev/null || true)"
    if [ -z "$current_display" ]; then
        log "WARNING: could not read systemd watchdog timeout; continuing without build extension"
        return 0
    fi
    if ! original_us="$(python3 "$WATCHDOG_DECIDER" parse "$current_display" 2>&1)"; then
        log "WARNING: could not parse systemd watchdog timeout '$current_display': $original_us"
        return 0
    fi
    if ! target_us="$(python3 "$WATCHDOG_DECIDER" target "$current_display" "$WATCHDOG_BUILD_TIMEOUT_US" 2>&1)"; then
        log "WARNING: could not choose a systemd watchdog build timeout: $target_us"
        return 0
    fi
    if [ "$original_us" = "0" ]; then
        log "systemd watchdog is disabled; leaving it disabled during the build"
        return 0
    fi
    if [ "$target_us" = "$original_us" ]; then
        log "systemd watchdog timeout already protects the build (${original_us}us); leaving it unchanged"
        return 0
    fi
    if [ ! -x "$WATCHDOG_HELPER" ]; then
        log "WARNING: $WATCHDOG_HELPER is unavailable; continuing without watchdog extension"
        return 0
    fi
    if ! printf '%s\n' "$target_us" > "$WATCHDOG_TARGET_FILE"; then
        log "WARNING: could not write watchdog target; continuing without watchdog extension"
        return 0
    fi

    # Arm restoration before sudo: if a signal arrives after busctl applies the
    # target but before sudo returns, the EXIT trap still restores the original.
    WATCHDOG_ORIGINAL_US="$original_us"
    WATCHDOG_RESTORE_NEEDED="true"
    trap on_runner_exit EXIT
    if sudo -n "$WATCHDOG_HELPER"; then
        log "Extended systemd watchdog timeout from ${original_us}us to ${target_us}us for the update build"
    else
        log "WARNING: sudo could not extend the systemd watchdog timeout; continuing the update"
    fi
}

dirty_files() {
    git -C "$1" status --porcelain
}

validate_repository() {
    local name="$1"
    local directory="$2"
    [ -d "$directory/.git" ] || fail "$name is not a git checkout: $directory"
    local dirty
    dirty="$(dirty_files "$directory")"
    if [ -n "$dirty" ] && [ "$FORCE" != "true" ]; then
        fail "$name has local changes; retry with force=true to discard: $(printf '%s' "$dirty" | tr '\n' ';')"
    fi
    if [ -n "$dirty" ]; then
        log "force=true; $name changes will be discarded: $(printf '%s' "$dirty" | tr '\n' ';')"
    fi
}

check_update_dir() {
    [ -d "$UPDATE_DIR" ] || fail "Update directory is missing: $UPDATE_DIR"
    [ -w "$UPDATE_DIR" ] || fail "Update directory is not writable by $(id -un): $UPDATE_DIR (owner $(stat -c '%U:%G %a' "$UPDATE_DIR" 2>/dev/null || echo unknown)); fix with: sudo install -d -o pib -g pib -m 2770 $UPDATE_DIR"
}

acquire_runner_lock() {
    if ! command -v flock >/dev/null 2>&1; then
        fail "The flock command is required for update locking but was not found on PATH; install util-linux"
    fi
    exec 9>"$RUNNER_LOCK"
    flock -n 9 || fail "Another update job holds $RUNNER_LOCK; wait for it to finish or inspect the running job in $UPDATE_DIR/status.json and $LOG_FILE"
}

acquire_deployment_lock() {
    if ! command -v flock >/dev/null 2>&1; then
        fail "The flock command is required for deployment locking but was not found on PATH; install util-linux"
    fi
    local previous_umask
    previous_umask="$(umask)"
    umask 0007
    exec 8>>"$DEPLOYMENT_LOCK"
    umask "$previous_umask"
    flock 8 || fail "Could not acquire the shared deployment lock $DEPLOYMENT_LOCK"
}

record_deployment_state() {
    local smart_chats="1" hardware_variant=""
    smart_chats="${SMART_CHATS_SETTING:-$(resolve_smart_chats)}"
    if [ -f /etc/pib_hardware_variant ]; then
        hardware_variant="$(tr -d '[:space:]' </etc/pib_hardware_variant 2>/dev/null || true)"
    fi
    local backend_tag cerebra_tag
    backend_tag="$(python3 "$BACKEND_IMAGES_HELPER" resolve-tag "${APP_VERSION:-}")" || return 1
    cerebra_tag="$backend_tag"
    local backend_config="$UPDATE_DIR/.deployment-backend-$$.json"
    local cerebra_config="$UPDATE_DIR/.deployment-cerebra-$$.json"
    local compose_status=0
    local -a backend_profiles=(--profile all) extra_profiles=()
    readarray -t extra_profiles < <(backend_extra_profile_flags)
    backend_profiles+=("${extra_profiles[@]}")

    docker compose --project-name pib-backend -f "$BACKEND_DIR/docker-compose.yaml" \
      "${backend_profiles[@]}" config --format json >"$backend_config" || compose_status=$?
    if [ "$compose_status" -eq 0 ]; then
        docker compose --project-name cerebra -f "$CEREBRA_DIR/docker-compose.yaml" \
          config --format json >"$cerebra_config" || compose_status=$?
    fi
    if [ "$compose_status" -ne 0 ]; then
        log "Could not capture the deployed Docker Compose configuration (rc=${compose_status})"
        rm -f "$backend_config" "$cerebra_config"
        return 1
    fi
    chmod 600 "$backend_config" "$cerebra_config" || {
        rm -f "$backend_config" "$cerebra_config"
        return 1
    }
    local record_status=0
    python3 "$DEPLOYMENT_RECOVERY_HELPER" record \
      --backend-tag "$backend_tag" \
      --cerebra-tag "$cerebra_tag" \
      --backend-version "${APP_VERSION:-}" \
      --cerebra-version "${APP_VERSION:-}" \
      --hardware-variant "$hardware_variant" \
      --smart-chats "$smart_chats" \
      --backend-compose-config "$backend_config" \
      --cerebra-compose-config "$cerebra_config" || record_status=$?
    rm -f "$backend_config" "$cerebra_config"
    return "$record_status"
}

resolve_smart_chats() {
    local smart="${PIB_SMART_CHATS:-}"
    local settings_file="${PIB_SMART_CHATS_FILE:-/etc/pib_smart_chats}"
    if [ -z "$smart" ] && [ -f "$settings_file" ]; then
        smart="$(tr -d '[:space:]' <"$settings_file" 2>/dev/null || true)"
    fi
    case "${smart:-1}" in
      0 | disabled) printf '0\n' ;;
      *) printf '1\n' ;;
    esac
}

sync_deployment_recovery_helper() {
    local source="$BACKEND_DIR/setup/deployment_recovery.py"
    local staged="$UPDATE_DIR/.deployment_recovery.py.$$"
    if [ ! -f "$source" ]; then
        log "No deployment recovery helper in checked-out revision; keeping the persistent helper"
        return 0
    fi
    if ! cp "$source" "$staged" || ! chmod 0750 "$staged" || ! mv -f "$staged" "$DEPLOYMENT_RECOVERY_HELPER"; then
        rm -f "$staged"
        log "Failed to install persistent deployment recovery helper from $source"
        return 1
    fi
}

assert_checkouts_match_targets() {
    local backend_head cerebra_head
    backend_head="$(git -C "$BACKEND_DIR" rev-parse HEAD)"
    if [ "$backend_head" != "$BACKEND_TARGET" ]; then
        fail "pib-backend checkout moved before container build: at ${backend_head}, expected ${BACKEND_TARGET}; another process changed the working tree while this update was running"
    fi
    cerebra_head="$(git -C "$CEREBRA_DIR" rev-parse HEAD)"
    if [ "$cerebra_head" != "$CEREBRA_TARGET" ]; then
        fail "cerebra checkout moved before container build: at ${cerebra_head}, expected ${CEREBRA_TARGET}; another process changed the working tree while this update was running"
    fi
}

check_watchdog_conflict() {
    # PR-1781: systemd must be the only watchdog owner. Owning the hardware
    # watchdog itself is therefore the expected state and NOT a conflict - only a
    # second owner (the watchdog daemon or any other process holding the device)
    # is. Fail on positive evidence only.
    if dpkg-query -W -f='${Status}' watchdog 2>/dev/null | grep -q 'install ok installed'; then
        fail "Competing watchdog owner detected: the watchdog package is installed"
    fi
    if systemctl list-unit-files watchdog.service --no-legend 2>/dev/null | grep -q watchdog.service; then
        fail "Competing watchdog owner detected: watchdog.service exists"
    fi
    local runtime_watchdog
    runtime_watchdog="$(systemctl show --property=RuntimeWatchdogUSec --value 2>/dev/null || true)"
    log "systemd watchdog timeout: ${runtime_watchdog:-unknown} (systemd as the single owner is expected, see PR-1781)"

    # Who else holds /dev/watchdog*? PID 1 is systemd and expected; reading the
    # fds of other users' processes may be denied, which is not evidence of a
    # conflict, so this check reports only what it can prove.
    local fd target pid holders="" inspected=0
    for fd in /proc/[0-9]*/fd/*; do
        [ -e "$fd" ] || continue
        inspected=$((inspected + 1))
        target="$(readlink "$fd" 2>/dev/null)" || continue
        case "$target" in
            /dev/watchdog | /dev/watchdog[0-9]*)
                pid="${fd#/proc/}"
                pid="${pid%%/*}"
                [ "$pid" = "1" ] && continue
                holders="$holders $pid($target)"
                ;;
        esac
    done
    if [ -n "$holders" ]; then
        fail "Competing watchdog owner detected: open handles from${holders}"
    fi
    log "watchdog handle scan: inspected $inspected file descriptors of other processes, no competing holder found"
}

backup_database() {
    local backup_name="pibdata.db.bak-$(date -u +%Y%m%dT%H%M%SZ)"
    log "Creating WAL-safe SQLite backup $backup_name inside flask-app"
    docker compose -f "$BACKEND_DIR/docker-compose.yaml" exec -T \
        -e BACKUP_NAME="$backup_name" flask-app python3 - <<'PY'
import os
import sqlite3
from pathlib import Path


def resolve_sqlite_path() -> Path:
    uri = os.environ.get("SQLALCHEMY_DATABASE_URI", "")
    candidates: list[Path] = []
    if uri.startswith("sqlite:////"):
        candidates.append(Path(uri.removeprefix("sqlite://")))
    elif uri.startswith("sqlite:///"):
        candidates.append(Path("/") / uri.removeprefix("sqlite:///"))
    candidates.extend([Path("/data/pibdata.db"), Path("/app/pibdata.db")])
    seen: set[Path] = set()
    for path in candidates:
        if path in seen:
            continue
        seen.add(path)
        if path.is_file():
            return path
    raise FileNotFoundError(
        "no SQLite database found from SQLALCHEMY_DATABASE_URI or legacy paths"
    )


source_path = resolve_sqlite_path()
backup_path = source_path.parent / os.environ["BACKUP_NAME"]
source = sqlite3.connect(str(source_path))
destination = sqlite3.connect(str(backup_path))
try:
    source.backup(destination)
    result = destination.execute("PRAGMA integrity_check").fetchone()[0]
    if result != "ok":
        raise RuntimeError(f"backup integrity check failed: {result}")
finally:
    destination.close()
    source.close()
PY
}

# Prints the APP_VERSION for the backend checkout.
# A release merge is --no-ff, so the tag published on develop is on HEAD^2
# (docs/RELEASE.md). A fast-forward has no second parent and carries the tag
# on HEAD. A develop checkout with neither uses DEVELOP_VERSION_MARKER.
resolve_app_version() {
    local directory="$1"
    local on_second_parent="" on_head="" tag=""
    on_second_parent="$(git -C "$directory" tag --points-at 'HEAD^2' 2>/dev/null || true)"
    on_head="$(git -C "$directory" tag --points-at HEAD 2>/dev/null || true)"
    tag="${on_second_parent%%$'\n'*}"
    if [ -z "$tag" ]; then
        tag="${on_head%%$'\n'*}"
    fi
    if [ -n "$tag" ]; then
        printf '%s\n' "$tag"
        return 0
    fi
    if [ "$CHANNEL" = "develop" ]; then
        printf '%s\n' "$DEVELOP_VERSION_MARKER"
        return 0
    fi
    return 1
}

# Refreshes Dockerfile base images (ros, python, node, ...) before recreating
# services when registry pulls did not supply the stack. Service image names
# point at ghcr.io; `docker compose pull` is tried first in build_backend_stack.
# Offline: a failed pull build retries without --pull.
backend_extra_profile_flags() {
    local smart="${SMART_CHATS_SETTING:-$(resolve_smart_chats)}"
    case "$smart" in
      0 | disabled)
        return 0
        ;;
      *)
        printf '%s\n' "--profile" "hermes"
        ;;
    esac
}

refresh_backend_base_images() {
    local -a extra_profiles=()
    readarray -t extra_profiles < <(backend_extra_profile_flags)
    local compose=(docker compose -f "$BACKEND_DIR/docker-compose.yaml" --profile all "${extra_profiles[@]}")
    local pull_log pull_status plain_log plain_status
    pull_log="$(mktemp "$UPDATE_DIR/base-build-pull.XXXXXX")"
    plain_log="$(mktemp "$UPDATE_DIR/base-build-plain.XXXXXX")"
    "${compose[@]}" build --pull >"$pull_log" 2>&1
    pull_status=$?
    if [ "$pull_status" -eq 0 ]; then
        cat "$pull_log"
        rm -f "$pull_log" "$plain_log"
        log "Backend base images: refreshed from registry (--pull build succeeded)"
        return 0
    fi
    log "WARNING: pull-enabled backend build failed (exit ${pull_status}): $(tr '\n' ' ' <"$pull_log" | sed 's/  */ /g')"
    cat "$pull_log"
    "${compose[@]}" build >"$plain_log" 2>&1
    plain_status=$?
    if [ "$plain_status" -eq 0 ]; then
        cat "$plain_log"
        rm -f "$pull_log" "$plain_log"
        log "Backend base images: served from local cache (pull failed, plain build succeeded)"
        return 0
    fi
    cat "$plain_log"
    rm -f "$pull_log" "$plain_log"
    log "Backend base image build failed after pull and plain attempts (plain exit ${plain_status})"
    return 1
}

# Tries ghcr.io service images (compose pull) before the local build path.
# Returns 0 when pull + recreate succeeded; 1 to fall back to compose build.
# Sets BACKEND_PULL_FAILURE_REASON so build_backend_stack can refuse a build that would
# only fail again (a transient network failure).
recreate_backend_from_registry() {
    local enabled pull_log pull_status strategy compose
    enabled="$(python3 "$BACKEND_IMAGES_HELPER" registry-enabled 2>/dev/null || printf false)"
    BACKEND_PULL_FAILURE_REASON=""
    if [ "$enabled" != "true" ]; then
        strategy="build"
        log "$(python3 "$BACKEND_IMAGES_HELPER" log-summary "$strategy")"
        return 1
    fi
    export PIB_IMAGE_TAG
    PIB_IMAGE_TAG="$(python3 "$BACKEND_IMAGES_HELPER" resolve-tag "${APP_VERSION:-}")"
    # The build path exports APP_VERSION before touching compose; the pull path has to do the same,
    # otherwise compose interpolation falls back to the file default and the update reports the wrong
    # version even though the image itself is correct.
    if [ -n "${APP_VERSION:-}" ]; then
        export APP_VERSION
    fi
    log "Attempting registry pull for backend services (PIB_IMAGE_TAG=${PIB_IMAGE_TAG} APP_VERSION=${APP_VERSION:-unset})"
    local -a extra_profiles=()
    readarray -t extra_profiles < <(backend_extra_profile_flags)
    compose=(docker compose -f "$BACKEND_DIR/docker-compose.yaml" --profile all "${extra_profiles[@]}")
    pull_log="$(mktemp "$UPDATE_DIR/service-pull.XXXXXX")"
    if pull_compose_project "$pull_log" "${compose[@]}"; then
        cat "$pull_log"
        rm -f "$pull_log"
        if "${compose[@]}" up -d --no-build --force-recreate; then
            strategy="pull"
            log "$(python3 "$BACKEND_IMAGES_HELPER" log-summary "$strategy")"
            return 0
        fi
        log "WARNING: registry images pulled but recreate with --no-build failed"
    else
        pull_status=$?
        BACKEND_PULL_FAILURE_REASON="${PULL_FAILURE_REASON:-unknown}"
        cat "$pull_log"
        log "WARNING: registry pull failed (exit ${pull_status}, reason ${BACKEND_PULL_FAILURE_REASON})"
    fi
    rm -f "$pull_log"
    strategy="build_after_pull_failed"
    log "$(python3 "$BACKEND_IMAGES_HELPER" log-summary "$strategy")"
    return 1
}

# Documented injection is `docker compose build --build-arg APP_VERSION=<version>
# flask-app` (docs/RELEASE.md). -f is required because this runner does not cd
# into the checkout. APP_VERSION is also exported: the following
# `up -d --build` rebuilds from compose interpolation
# (`${APP_VERSION:-...}`) and would otherwise overwrite that image with the
# fallback. Callers leave APP_VERSION unset only for an untagged rollback.
# Second argument `skip_base_refresh`: when non-empty, skips `build --pull` (rollback).
build_backend_stack() {
    local skip_base_refresh="${1:-}"
    if [ -z "${PIB_IMAGE_TAG:-}" ]; then
        export PIB_IMAGE_TAG="$(python3 "$BACKEND_IMAGES_HELPER" resolve-tag "${APP_VERSION:-}")" || return 1
    fi
    if [ -z "$skip_base_refresh" ]; then
        if recreate_backend_from_registry; then
            return 0
        fi
        # PR-2448: a transient network failure would fail the build the same way, only after
        # 20+ minutes of compiling ten images. Report it instead of burning the update slot.
        if [ "$BACKEND_PULL_FAILURE_REASON" = "transient_network" ] \
            && [ "${PIB_BUILD_ON_NETWORK_PULL_FAILURE:-0}" != "1" ]; then
            log "Backend registry pull failed due to transient network error (${BACKEND_PULL_FAILURE_REASON}); skipping local source build fallback"
            log "Retry the update when the network is back, or set PIB_BUILD_ON_NETWORK_PULL_FAILURE=1 to build from source anyway"
            return 1
        fi
        refresh_backend_base_images || return 1
    elif [ -n "${APP_VERSION:-}" ]; then
        export PIB_IMAGE_TAG="$APP_VERSION"
        export APP_VERSION
        if docker image inspect "ghcr.io/pib-rocks/pib-backend-flask-app:${PIB_IMAGE_TAG}" >/dev/null 2>&1; then
            log "Rollback: recreating backend containers from cached images for PIB_IMAGE_TAG=${PIB_IMAGE_TAG}"
            local -a rollback_extra_profiles=()
            readarray -t rollback_extra_profiles < <(backend_extra_profile_flags)
            if docker compose -f "$BACKEND_DIR/docker-compose.yaml" --profile all "${rollback_extra_profiles[@]}" up -d --no-build --force-recreate; then
                return 0
            fi
        fi
    fi
    if [ -n "${APP_VERSION:-}" ]; then
        export APP_VERSION
        log "Building flask-app with --build-arg APP_VERSION=${APP_VERSION} PIB_SDK_VERSION=${PIB_SDK_VERSION}"
        docker compose -f "$BACKEND_DIR/docker-compose.yaml" \
            build \
            --build-arg "APP_VERSION=${APP_VERSION}" \
            --build-arg "PIB_SDK_VERSION=${PIB_SDK_VERSION}" \
            flask-app || return 1
    else
        log "WARNING: APP_VERSION is unset; backend rebuild will use the compose-file fallback"
    fi
    local -a build_extra_profiles=()
    readarray -t build_extra_profiles < <(backend_extra_profile_flags)
    docker compose -f "$BACKEND_DIR/docker-compose.yaml" --profile all "${build_extra_profiles[@]}" \
        up -d --build --force-recreate || return 1
}

# Tries ghcr.io cerebra image (compose pull) before the local build path.
# Returns 0 when pull + recreate succeeded; 1 to fall back to compose build.
recreate_cerebra_from_registry() {
    local enabled pull_log pull_status compose
    enabled="$(python3 "$BACKEND_IMAGES_HELPER" registry-enabled 2>/dev/null || printf false)"
    CEREBRA_PULL_FAILURE_REASON=""
    if [ "$enabled" != "true" ]; then
        log "$(python3 "$BACKEND_IMAGES_HELPER" log-summary build cerebra)"
        return 1
    fi
    export PIB_IMAGE_TAG
    PIB_IMAGE_TAG="$(python3 "$BACKEND_IMAGES_HELPER" resolve-tag "${APP_VERSION:-}")"
    if [ -n "${APP_VERSION:-}" ]; then
        export APP_VERSION
    fi
    log "Attempting registry pull for cerebra service (PIB_IMAGE_TAG=${PIB_IMAGE_TAG} APP_VERSION=${APP_VERSION:-unset})"
    compose=(docker compose -f "$CEREBRA_DIR/docker-compose.yaml")
    pull_log="$(mktemp "$UPDATE_DIR/cerebra-pull.XXXXXX")"
    if pull_compose_project "$pull_log" "${compose[@]}"; then
        cat "$pull_log"
        rm -f "$pull_log"
        if "${compose[@]}" up -d --no-build --force-recreate; then
            log "$(python3 "$BACKEND_IMAGES_HELPER" log-summary pull cerebra)"
            return 0
        fi
        log "WARNING: registry images pulled but cerebra recreate with --no-build failed"
    else
        pull_status=$?
        CEREBRA_PULL_FAILURE_REASON="${PULL_FAILURE_REASON:-unknown}"
        cat "$pull_log"
        log "WARNING: cerebra registry pull failed (exit ${pull_status}, reason ${CEREBRA_PULL_FAILURE_REASON})"
    fi
    rm -f "$pull_log"
    log "$(python3 "$BACKEND_IMAGES_HELPER" log-summary build_after_pull_failed cerebra)"
    return 1
}

build_cerebra_stack() {
    local skip_registry="${1:-}"
    if [ -z "${PIB_IMAGE_TAG:-}" ]; then
        export PIB_IMAGE_TAG="$(python3 "$BACKEND_IMAGES_HELPER" resolve-tag "${APP_VERSION:-}")" || return 1
    fi
    if [ -z "$skip_registry" ]; then
        if recreate_cerebra_from_registry; then
            return 0
        fi
        if [ "$CEREBRA_PULL_FAILURE_REASON" = "transient_network" ] \
            && [ "${PIB_BUILD_ON_NETWORK_PULL_FAILURE:-0}" != "1" ]; then
            log "Cerebra registry pull failed due to transient network error (${CEREBRA_PULL_FAILURE_REASON}); skipping local source build fallback"
            log "Retry the update when the network is back, or set PIB_BUILD_ON_NETWORK_PULL_FAILURE=1 to build from source anyway"
            return 1
        fi
    elif [ -n "${APP_VERSION:-}" ]; then
        export PIB_IMAGE_TAG="$APP_VERSION"
        export APP_VERSION
        if docker image inspect "ghcr.io/pib-rocks/cerebra:${PIB_IMAGE_TAG}" >/dev/null 2>&1; then
            log "Rollback: recreating cerebra container from cached image for PIB_IMAGE_TAG=${PIB_IMAGE_TAG}"
            if docker compose -f "$CEREBRA_DIR/docker-compose.yaml" up -d --no-build --force-recreate; then
                return 0
            fi
        fi
    fi
    docker compose -f "$CEREBRA_DIR/docker-compose.yaml" \
        up -d --build --force-recreate || return 1
}

fetch_repository() {
    local directory="$1"
    local branch="$2"
    # --tags fetches every tag and never deletes a local one. --prune-tags
    # mirrors the remote, so it drops withdrawn tags and can also drop a tag
    # that points outside the fetched branch. Version resolution reads the tags
    # on HEAD^2 and HEAD; a stale tag on an unrelated commit cannot change that
    # result, while a pruned tag the resolution needs would refuse a valid
    # release. --tags cannot drop a tag the version resolution needs.
    git_with_retry -C "$directory" fetch --prune --tags --force origin "$branch"
    if [ "$FORCE" = "true" ]; then
        git -C "$directory" reset --hard
        git -C "$directory" clean -fd
    fi
    git -C "$directory" reset --hard "origin/$branch"
}

# Install the commits recorded when the operator confirmed the job.
# A later origin/main or origin/develop head is not the target.
checkout_recorded_target() {
    local directory="$1"
    local branch="$2"
    local pin="$3"
    local head=""
    git_with_retry -C "$directory" fetch --prune --tags --force origin "$branch" || return 1
    if [ -n "${RELEASE_TAG:-}" ]; then
        git_with_retry -C "$directory" fetch origin "refs/tags/${RELEASE_TAG}:refs/tags/${RELEASE_TAG}" || return 1
    fi
    git_with_retry -C "$directory" fetch origin "$pin" || return 1
    if [ "$FORCE" = "true" ]; then
        git -C "$directory" reset --hard || return 1
        git -C "$directory" clean -fd || return 1
    fi
    git -C "$directory" checkout --detach "$pin" || return 1
    head="$(git -C "$directory" rev-parse HEAD)"
    [ "$head" = "$pin" ] || fail "$(basename "$directory") is at ${head}, not the recorded target ${pin}"
}

wait_for_flask() {
    local attempt container_id
    for attempt in $(seq 1 60); do
        container_id="$(docker compose -f "$BACKEND_DIR/docker-compose.yaml" ps -q flask-app)"
        if [ -n "$container_id" ] \
            && [ "$(docker inspect -f '{{.State.Status}}' "$container_id" 2>/dev/null || true)" = "running" ] \
            && curl --fail --silent --max-time 2 http://127.0.0.1:5000/api/version >/dev/null; then
            return 0
        fi
        sleep 5
    done
    return 1
}

verify_migration() {
    local current heads
    current="$(docker compose -f "$BACKEND_DIR/docker-compose.yaml" exec -T flask-app \
        flask --app run db current 2>/dev/null | awk 'NF {print $1}' | tail -n 1)"
    heads="$(docker compose -f "$BACKEND_DIR/docker-compose.yaml" exec -T flask-app \
        flask --app run db heads 2>/dev/null | awk 'NF {print $1}' | tail -n 1)"
    [ -n "$current" ] && [ "$current" = "$heads" ] || {
        log "Alembic mismatch: current=${current:-unknown}, head=${heads:-unknown}"
        return 1
    }
}

read_pib_sdk_version() {
    local file="$BACKEND_DIR/pib_sdk_version.txt"
    if [ ! -f "$file" ]; then
        log "Missing pib_sdk_version.txt at $file"
        return 1
    fi
    tr -d '[:space:]' <"$file"
}

verify_pib_sdk() {
    local required installed output
    required="$(read_pib_sdk_version)" || return 1
    if ! installed="$(docker compose -f "$BACKEND_DIR/docker-compose.yaml" exec -T ros-programs \
        python3 -c "import pib_sdk, sys; sys.stdout.write(pib_sdk.__version__)")"; then
        log "pib-sdk verification failed: ros-programs did not answer (${installed})"
        return 1
    fi
    if ! output="$(python3 "$PIB_SDK_VERIFY" "$installed" "$required" 2>&1)"; then
        log "pib-sdk mismatch: ${output} (installed=${installed}, required>=${required})"
        return 1
    fi
    log "pib-sdk verification passed: installed=${installed}, required>=${required}"
}

snapshot_running_services() {
    local compose_file="$1"
    shift
    docker compose -f "$compose_file" "$@" ps --services --status running 2>/dev/null | sort || true
}

services_defined() {
    local compose_file="$1"
    shift
    docker compose -f "$compose_file" "$@" ps --services 2>/dev/null | sort || true
}

# Compares one stack against the snapshot taken before the update. Sets REGRESSIONS and
# UNHEALTHY_SERVICES and returns non-zero when the update lost a service.
evaluate_stack_health() {
    local compose_file="$1"
    local before="$2"
    shift 2
    local expected after output health_exit=0
    expected="$(services_defined "$compose_file" "$@")"
    after="$(snapshot_running_services "$compose_file" "$@")"
    if ! output="$(HEALTH_EXPECTED="$expected" HEALTH_BEFORE="$before" HEALTH_AFTER="$after" \
        python3 "$HEALTHCHECK" 2>&1)"; then
        health_exit=1
    fi
    log "Health check for $compose_file: $(printf '%s' "$output" | tr '\n' ' ')"
    REGRESSIONS="$REGRESSIONS $(printf '%s\n' "$output" | sed -n 's/^REGRESSIONS=//p' | tr ',' ' ')"
    UNHEALTHY_SERVICES="$UNHEALTHY_SERVICES $(printf '%s\n' "$output" | sed -n 's/^UNHEALTHY=//p' | tr ',' ' ')"
    return "$health_exit"
}

# A freshly recreated stack needs time: the API answered 5.2s after a restart on
# the pib5edu, and containers can be created/restarting for a moment. Without a
# bounded wait the gate failed on a healthy robot and rolled back every update.
wait_for_api() {
    local attempt
    for attempt in $(seq 1 "$VERIFY_ATTEMPTS"); do
        if curl --fail --silent --max-time 5 http://127.0.0.1:5000/api/version >/dev/null; then
            log "The API answered on http://127.0.0.1:5000/api/version (attempt $attempt/$VERIFY_ATTEMPTS)"
            return 0
        fi
        [ $((attempt % 5)) -eq 0 ] && log "Waiting for the API (attempt $attempt/$VERIFY_ATTEMPTS)"
        sleep "$VERIFY_INTERVAL_SECONDS"
    done
    return 1
}

# Waits (bounded) until no service that ran before the update is missing any more.
wait_for_stacks() {
    local attempt
    local -a health_extra_profiles=()
    readarray -t health_extra_profiles < <(backend_extra_profile_flags)
    for attempt in $(seq 1 "$VERIFY_ATTEMPTS"); do
        REGRESSIONS=""
        UNHEALTHY_SERVICES=""
        if evaluate_stack_health "$BACKEND_DIR/docker-compose.yaml" "$BACKEND_SERVICES_BEFORE" --profile all "${health_extra_profiles[@]}" \
            && evaluate_stack_health "$CEREBRA_DIR/docker-compose.yaml" "$CEREBRA_SERVICES_BEFORE"; then
            return 0
        fi
        [ $((attempt % 5)) -eq 0 ] && log "Waiting for containers to return (attempt $attempt/$VERIFY_ATTEMPTS): $(printf '%s' "$REGRESSIONS" | tr -s ' ')"
        sleep "$VERIFY_INTERVAL_SECONDS"
    done
    return 1
}

verify_result() {
    local backend_head cerebra_head
    if ! wait_for_api; then
        log "Verification failed: the API did not answer on http://127.0.0.1:5000/api/version"
        return 1
    fi
    if ! wait_for_stacks; then
        log "Verification failed: services that ran before the update are not running: $(printf '%s' "$REGRESSIONS" | tr -s ' ')"
        return 1
    fi
    if [ -n "$(printf '%s' "$UNHEALTHY_SERVICES" | tr -d ' ')" ]; then
        log "Tolerated pre-existing unhealthy services (decision D12): $(printf '%s' "$UNHEALTHY_SERVICES" | tr -s ' ')"
    fi
    local voice_check_output voice_reason voice_require_key
    voice_check_output=""
    voice_reason=""
    voice_require_key="0"
    if [ "$VOICE_KEY_READY_BEFORE" = "1" ]; then
        voice_require_key="1"
    fi
    # wait_for_stacks already waited for the stack; keep this bounded so a failing probe cannot
    # stretch every verify_result attempt by the probe's full start-period retry.
    if voice_check_output="$(PIB_VOICE_HEALTH_ATTEMPTS=3 PIB_VOICE_HEALTH_INTERVAL_SECONDS=10 PIB_VOICE_REQUIRE_KEY="$voice_require_key" \
        bash "$BACKEND_DIR/setup/installation_scripts/voice_healthcheck.sh" 2>&1)"; then
        voice_reason="$(printf '%s\n' "$voice_check_output" | grep 'reason=no_key' | tail -1 || true)"
        if [ -n "$voice_reason" ]; then
            log "voice assistant nodes healthy (provider key not yet configured: ${voice_reason})"
        else
            log "voice assistant healthy"
        fi
    else
        voice_reason="$(printf '%s\n' "$voice_check_output" | grep 'reason=' | tail -1 || true)"
        if [ "$VOICE_HEALTH_BEFORE" = "healthy" ]; then
            log "Verification failed: voice assistant was healthy before the update and is not now: ${voice_reason:-probe failed without reason line}"
            return 1
        fi
        log "Voice assistant unhealthy before and after the update (D12): ${voice_reason:-probe failed without reason line}"
    fi
    backend_head="$(git -C "$BACKEND_DIR" rev-parse HEAD)"
    if [ "$backend_head" != "$BACKEND_TARGET" ]; then
        log "Verification failed: pib-backend is at $backend_head, expected $BACKEND_TARGET"
        return 1
    fi
    cerebra_head="$(git -C "$CEREBRA_DIR" rev-parse HEAD)"
    if [ "$cerebra_head" != "$CEREBRA_TARGET" ]; then
        log "Verification failed: cerebra is at $cerebra_head, expected $CEREBRA_TARGET"
        return 1
    fi
    log "Verification passed: API answers, every container runs, revisions match"
    return 0
}

# Atomic replace, same pattern as write_status: temp file in UPDATE_DIR, fsync, rename.
write_revision() {
    local repository="$1"
    local sha="$2"
    local revision_channel="${3:-$CHANNEL}"
    REPOSITORY="$repository" SHA="$sha" CHANNEL="$revision_channel" UPDATE_DIR="$UPDATE_DIR" \
        python3 - <<'PY'
import json
import os
import tempfile
from datetime import datetime, timezone

document = {
    "gitSha": os.environ["SHA"],
    "buildTime": datetime.now(timezone.utc).isoformat(),
    "channel": os.environ["CHANNEL"],
}
path = os.path.join(os.environ["UPDATE_DIR"], os.environ["REPOSITORY"] + ".revision.json")
descriptor, temporary = tempfile.mkstemp(prefix=".revision.", dir=os.path.dirname(path))
try:
    with os.fdopen(descriptor, "w", encoding="utf-8") as output:
        json.dump(document, output, sort_keys=True)
        output.write("\n")
        output.flush()
        os.fsync(output.fileno())
    os.replace(temporary, path)
except BaseException:
    try:
        os.unlink(temporary)
    except FileNotFoundError:
        pass
    raise
PY
}

# setup-pib.sh defaults the blob cache to ${HOME}/app/.cache/pib-models.
# This runner is started with elevated privileges, and HOME is then not
# necessarily /home/pib, so an unset PIB_MODEL_CACHE is pinned to the pib
# user's cache. A caller-supplied PIB_MODEL_CACHE is left alone. The store
# path is not overridden: setup-pib.sh already defaults it to the absolute
# /home/pib/app/pib-models (PIB_MODEL_STORE still wins when set).
model_cache_dir() {
    printf '%s\n' "${PIB_MODEL_CACHE:-/home/pib/app/.cache/pib-models}"
}

model_store_dir() {
    printf '%s\n' "${PIB_MODEL_STORE:-/home/pib/app/pib-models}"
}

refuse_model_store_path() {
    case "$1" in
        "" | "/" | "." | ".." | "/home" | "/home/pib" | "/home/pib/app" | "/tmp" | "/var" | "/var/tmp")
            return 0
            ;;
        /*)
            return 1
            ;;
    esac
    return 0
}

snapshot_model_store() {
    local store="$1"
    local destination
    if refuse_model_store_path "$store"; then
        log "refusing to snapshot model store path '${store}'"
        return 1
    fi
    destination="$(mktemp -d "$UPDATE_DIR/model-store-snapshot.XXXXXX")"
    if [ -d "$store" ] && [ -n "$(ls -A "$store")" ]; then
        cp -a "$store"/. "$destination"/
    fi
    MODEL_STORE_SNAPSHOT="$destination"
    log "Snapshotted model store ${store} before provisioning"
}

restore_model_store_snapshot() {
    local store="$1"
    if [ -z "$MODEL_STORE_SNAPSHOT" ] || [ ! -d "$MODEL_STORE_SNAPSHOT" ]; then
        return 0
    fi
    if refuse_model_store_path "$store"; then
        log "refusing to restore model store path '${store}'"
        return 1
    fi
    log "Restoring model store ${store} from the pre-provision snapshot"
    mkdir -p -- "$store"
    find "$store" -mindepth 1 -maxdepth 1 -exec rm -rf -- {} +
    if [ -n "$(ls -A "$MODEL_STORE_SNAPSHOT")" ]; then
        cp -a "$MODEL_STORE_SNAPSHOT"/. "$store"/
    fi
    rm -rf "$MODEL_STORE_SNAPSHOT"
    MODEL_STORE_SNAPSHOT=""
}

discard_model_store_snapshot() {
    if [ -n "$MODEL_STORE_SNAPSHOT" ]; then
        rm -rf "$MODEL_STORE_SNAPSHOT"
        MODEL_STORE_SNAPSHOT=""
    fi
}

# Last "Models summary: placed=N already current=N failed=N" line from --models.
# Prints the failed count. Returns 1 when that OAK line is absent: a whisper
# failure has no such line, and a crash before the summary must not look like success.
oak_summary_failed_count() {
    local output="$1"
    local summary failed
    summary="$(printf '%s\n' "$output" | grep -E 'Models summary: placed=[0-9]+ already current=[0-9]+ failed=[0-9]+' | tail -n 1 || true)"
    [ -n "$summary" ] || return 1
    failed="${summary##*failed=}"
    failed="${failed%% *}"
    case "$failed" in
        '' | *[!0-9]*)
            return 1
            ;;
    esac
    printf '%s\n' "$failed"
}

# After the release checkout: compare the store with models/manifest.yaml.
# --verify-models is offline. A match does no provisioning and no fetch.
# A mismatch runs --models, which reads the cache and fetches the release asset
# only when the cache does not match either. --models also provisions whisper
# and exits 1 when that store is not writable; the OAK summary line is the
# authority for model-store drift. failed=0 keeps the update, any other OAK
# result restores the snapshot and fails. A real OAK failure is never ignored.
sync_model_store() {
    local setup cache store output status failed
    setup="$BACKEND_DIR/setup/setup-pib.sh"
    cache="$(model_cache_dir)"
    store="$(model_store_dir)"

    if [ ! -f "$setup" ]; then
        log "Model store check failed: ${setup} is missing"
        return 1
    fi
    if [ ! -f "$BACKEND_DIR/models/manifest.yaml" ]; then
        log "Model store check failed: ${BACKEND_DIR}/models/manifest.yaml is missing"
        return 1
    fi

    log "Comparing the model store with models/manifest.yaml (offline; cache ${cache})"
    if PIB_MODEL_CACHE="$cache" bash "$setup" --verify-models; then
        log "Model store matches models/manifest.yaml; skipping provisioning"
        return 0
    fi

    log "Model store differs from models/manifest.yaml; provisioning changed blobs (cache ${cache})"
    if ! snapshot_model_store "$store"; then
        log "Model store check failed: could not snapshot ${store} before provisioning"
        return 1
    fi

    status=0
    output="$(PIB_MODEL_CACHE="$cache" bash "$setup" --models 2>&1)" || status=$?
    printf '%s\n' "$output"

    if ! failed="$(oak_summary_failed_count "$output")"; then
        log "OAK model provisioning failed: no usable Models summary (setup-pib.sh --models exit ${status})"
        restore_model_store_snapshot "$store" || log "WARNING: could not restore the model store snapshot"
        return 1
    fi
    if [ "$failed" -ne 0 ]; then
        log "OAK model provisioning failed: failed=${failed} (setup-pib.sh --models exit ${status})"
        restore_model_store_snapshot "$store" || log "WARNING: could not restore the model store snapshot"
        return 1
    fi
    if [ "$status" -ne 0 ]; then
        log "WARNING: setup-pib.sh --models exited ${status} after the OAK store was provisioned (failed=0). A non-OAK step failed (whisper). This is not model-store drift."
    else
        log "OAK model store provisioned (failed=0)"
    fi
    return 0
}

read_free_kib() {
    df -Pk "$BACKEND_DIR" | awk 'NR == 2 {print $4}'
}

kib_to_mib() {
    local kib="$1"
    echo $(( (kib + 1023) / 1024 ))
}

compute_required_free_kib() {
    local override="${PIB_UPDATE_REQUIRED_FREE_KIB:-}"
    local base enabled
    case "$override" in
        '' | *[!0-9]*)
            ;;
        *)
            printf '%s\n' "$override"
            return 0
            ;;
    esac
    enabled="$(python3 "$BACKEND_IMAGES_HELPER" registry-enabled 2>/dev/null || printf false)"
    if [ "$enabled" = "true" ]; then
        echo "$MIN_FREE_KIB"
        return 0
    fi
    base="$MIN_FREE_KIB"
    if [ "$IMAGE_SET_KIB" -gt "$base" ]; then
        base="$IMAGE_SET_KIB"
    fi
    echo $((base + BUILD_CACHE_HEADROOM_KIB))
}

reclaim_docker_disk_before_build() {
    local free_before free_after builder_output image_output builder_reclaimed image_reclaimed
    free_before="$(read_free_kib)"
    builder_output="$(docker builder prune -af 2>&1)" || true
    builder_reclaimed="$(printf '%s\n' "$builder_output" | sed -n 's/.*Total reclaimed space: //p' | tail -n 1)"
    [ -n "$builder_reclaimed" ] || builder_reclaimed="0B"
    image_output="$(docker image prune -f 2>&1)" || true
    image_reclaimed="$(printf '%s\n' "$image_output" | sed -n 's/.*Total reclaimed space: //p' | tail -n 1)"
    [ -n "$image_reclaimed" ] || image_reclaimed="0B"
    free_after="$(read_free_kib)"
    log "Docker reclaim before build: free disk ${free_before} KiB ($(kib_to_mib "$free_before") MiB) -> ${free_after} KiB ($(kib_to_mib "$free_after") MiB); builder cache reclaimed ${builder_reclaimed}; dangling images reclaimed ${image_reclaimed}"
}

check_disk_budget() {
    local required available required_mib available_mib
    required="$(compute_required_free_kib)"
    available="$(read_free_kib)"
    required_mib="$(kib_to_mib "$required")"
    available_mib="$(kib_to_mib "$available")"
    if [ "$available" -lt "$required" ]; then
        fail "Insufficient free disk space for this update: required ${required_mib} MiB (${required} KiB), available ${available_mib} MiB (${available} KiB). Override with PIB_UPDATE_REQUIRED_FREE_KIB or free space (docker builder prune -af; docker image prune -f), then retry."
    fi
    log "Disk budget satisfied: required ${required_mib} MiB (${required} KiB), available ${available_mib} MiB (${available} KiB)"
}

prune_obsolete_deployment_images() {
    local free_before free_after reclaimed_kib removed=0 failed=0
    local ref image_id repository current_ref current_repository current_images_file digest current_digest
    local running_containers_file running_images_file image_list_file container_id
    local has_current_repository keep_reference
    local -a current_images=()
    current_images_file="$UPDATE_DIR/current-image-refs-$$.txt"
    if ! python3 - "$UPDATE_DIR/deployments.json" >"$current_images_file" <<'PY'
import json
import sys

with open(sys.argv[1], encoding="utf-8") as source:
    state = json.load(source)
if state.get("schemaVersion") != 1 or not isinstance(state.get("projects"), list):
    raise SystemExit("invalid deployment recovery state")
project_names = set()
for project in state["projects"]:
    if not isinstance(project, dict) or not isinstance(project.get("name"), str):
        raise SystemExit("deployment recovery state has a project without a name")
    project_names.add(project["name"])
    services = project.get("composeConfig", {}).get("services", {})
    if not isinstance(services, dict) or not services:
        raise SystemExit("deployment recovery state has an invalid Compose model")
    for service in services.values():
        image = service.get("image") if isinstance(service, dict) else None
        if not isinstance(image, str) or not image.strip():
            raise SystemExit("deployment recovery state has a service without an image")
        image = image.strip()
        without_digest = image.split("@", 1)[0]
        slash = without_digest.rfind("/")
        colon = without_digest.rfind(":")
        if "@" not in image and colon <= slash:
            image += ":latest"
            without_digest = image
            slash = without_digest.rfind("/")
            colon = without_digest.rfind(":")
        repository = without_digest[:colon] if colon > slash else without_digest
        print(f"{repository}\t{image}")
if project_names != {"pib-backend", "cerebra"} or len(state["projects"]) != 2:
    raise SystemExit("deployment recovery state does not contain both PIB Compose projects")
PY
    then
        rm -f "$current_images_file"
        log "WARNING: could not read current deployment images; retaining cached image tags"
        return 0
    fi
    mapfile -t current_images <"$current_images_file"
    rm -f "$current_images_file"
    if [ "${#current_images[@]}" -eq 0 ]; then
        log "WARNING: no current deployment image references were found; retaining cached image tags"
        return 0
    fi
    running_containers_file="$UPDATE_DIR/running-containers-$$.txt"
    running_images_file="$UPDATE_DIR/running-images-$$.txt"
    image_list_file="$UPDATE_DIR/image-list-$$.txt"
    : >"$running_images_file"
    if ! docker ps -q >"$running_containers_file"; then
        rm -f "$current_images_file" "$running_containers_file" "$running_images_file" "$image_list_file"
        log "WARNING: could not list running containers; retaining cached image tags"
        return 0
    fi
    while IFS= read -r container_id; do
        [ -n "$container_id" ] || continue
        if ! image_id="$(docker inspect --format '{{.Image}}' "$container_id")" || [ -z "$image_id" ]; then
            rm -f "$current_images_file" "$running_containers_file" "$running_images_file" "$image_list_file"
            log "WARNING: could not inspect running container images; retaining cached image tags"
            return 0
        fi
        printf '%s\n' "$image_id" >>"$running_images_file"
    done <"$running_containers_file"
    if ! docker images --digests --no-trunc --format '{{.ID}} {{.Repository}}:{{.Tag}} {{.Digest}}' >"$image_list_file"; then
        rm -f "$current_images_file" "$running_containers_file" "$running_images_file" "$image_list_file"
        log "WARNING: could not list image IDs; retaining cached image tags"
        return 0
    fi
    rm -f "$running_containers_file"
    free_before="$(read_free_kib)"
    while read -r image_id ref digest; do
        [ -n "$ref" ] || continue
        if grep -Fxq "$image_id" "$running_images_file"; then
            continue
        fi
        repository="${ref%:*}"
        has_current_repository=0
        keep_reference=0
        for current_ref in "${current_images[@]}"; do
            current_repository="${current_ref%%$'\t'*}"
            current_ref="${current_ref#*$'\t'}"
            current_digest=""
            if [ "$repository" != "$current_repository" ]; then
                continue
            fi
            has_current_repository=1
            if [ "$ref" = "$current_ref" ]; then
                keep_reference=1
            elif [[ "$current_ref" == *@* ]]; then
                current_digest="${current_ref##*@}"
                if [ "$digest" = "$current_digest" ]; then
                    keep_reference=1
                fi
            fi
        done
        if [ "$has_current_repository" -eq 1 ] && [ "$keep_reference" -eq 0 ]; then
            if docker image rm -f "$ref" >/dev/null 2>&1; then
                removed=$((removed + 1))
            else
                failed=$((failed + 1))
            fi
        fi
    done <"$image_list_file"
    rm -f "$running_images_file" "$image_list_file"
    docker image prune -f >/dev/null 2>&1 || true
    free_after="$(read_free_kib)"
    reclaimed_kib=$((free_after - free_before))
    if [ "$reclaimed_kib" -lt 0 ]; then
        reclaimed_kib=0
    fi
    log "Post-update image cleanup: reclaimed ${reclaimed_kib} KiB ($(kib_to_mib "$reclaimed_kib") MiB); free disk now ${free_after} KiB ($(kib_to_mib "$free_after") MiB). Preserved current Compose image references; removed ${removed} obsolete tag(s), ${failed} removal(s) failed."
}

rollback_once() {
    log "Verification failed; attempting one rollback build"
    write_status "rolling_back" "Verification failed; rebuilding previous revisions (pib-backend ${BACKEND_BEFORE}, cerebra ${CEREBRA_BEFORE}). This can take tens of minutes."
    git -C "$BACKEND_DIR" reset --hard "$BACKEND_BEFORE"
    git -C "$CEREBRA_DIR" reset --hard "$CEREBRA_BEFORE"
    git -C "$CEREBRA_DIR" submodule update --init --recursive
    if ! restore_model_store_snapshot "$(model_store_dir)"; then
        fail "Verification failed and the model store snapshot could not be restored"
    fi
    if APP_VERSION="$(resolve_app_version "$BACKEND_DIR")"; then
        export APP_VERSION
        log "Rollback rebuild uses APP_VERSION=$APP_VERSION"
    else
        log "WARNING: rolled-back checkout has no release tag; backend rebuild will use the compose-file fallback"
        unset APP_VERSION
        unset PIB_IMAGE_TAG
    fi
    if PIB_SDK_VERSION="$(read_pib_sdk_version)"; then
        export PIB_SDK_VERSION
        log "Rollback rebuild uses PIB_SDK_VERSION=$PIB_SDK_VERSION"
    else
        log "WARNING: rolled-back checkout has no pib_sdk_version.txt; compose-file PIB_SDK_VERSION fallback applies"
        unset PIB_SDK_VERSION
    fi
    build_backend_stack rollback
    build_cerebra_stack rollback
    BACKEND_TARGET="$BACKEND_BEFORE"
    CEREBRA_TARGET="$CEREBRA_BEFORE"
    if wait_for_flask && verify_migration && verify_pib_sdk && verify_result; then
        record_deployment_state || fail "Rollback succeeded but deployment recovery state could not be recorded"
        write_revision "pib-backend" "$BACKEND_BEFORE" "unknown"
        write_revision "cerebra" "$CEREBRA_BEFORE" "unknown"
        write_status "rolled_back" "Verification failed. Previous revisions were rebuilt (pib-backend ${BACKEND_BEFORE}, cerebra ${CEREBRA_BEFORE}). The WAL-safe backup was kept and was not applied; user data was not rolled back."
        rm -f "$REQUEST_FILE" "$CANCEL_FILE"
        exit 1
    fi
    fail "Verification failed and the single rollback attempt also failed. The WAL-safe backup was not applied. Do not assume the previous release is installed."
}

on_unexpected_error() {
    local exit_code=$?
    trap - ERR
    write_status "failed" "Unexpected runner error (exit $exit_code) during $CURRENT_STATE"
    rm -f "$REQUEST_FILE"
    exit "$exit_code"
}
if [ "${1:-}" = "--sync-models" ]; then
    if sync_model_store; then
        exit 0
    fi
    exit 1
fi

trap on_unexpected_error ERR

load_request
start_heartbeat
trap on_runner_exit EXIT
load_predecessor_status
enforce_retry_policy
acquire_runner_lock
if [ "$PREDECESSOR_INTERRUPTED" != "true" ] && [ -s "$LOG_FILE" ]; then
    cp -f "$LOG_FILE" "$UPDATE_DIR/update.prev.log" 2>/dev/null || true
    : > "$LOG_FILE"
fi
write_status "preflight" "Validating repositories, disk, watchdog ownership, and database backup (attempt ${ATTEMPT} of ${MAX_ATTEMPTS})"
check_cancel
check_update_dir
acquire_deployment_lock
SMART_CHATS_SETTING="$(resolve_smart_chats)"
readarray -t INITIAL_EXTRA_PROFILES < <(backend_extra_profile_flags)
BACKEND_SERVICES_BEFORE="$(snapshot_running_services "$BACKEND_DIR/docker-compose.yaml" --profile all "${INITIAL_EXTRA_PROFILES[@]}")"
CEREBRA_SERVICES_BEFORE="$(snapshot_running_services "$CEREBRA_DIR/docker-compose.yaml")"
VOICE_HEALTH_BEFORE="$(docker inspect "$VOICE_CONTAINER" --format '{{if .State.Health}}{{.State.Health.Status}}{{end}}' 2>/dev/null || true)"
VOICE_HEALTH_LOG_BEFORE="$(docker inspect "$VOICE_CONTAINER" --format '{{if .State.Health}}{{range .State.Health.Log}}{{.Output}}{{end}}{{end}}' 2>/dev/null | tail -n 10 || true)"
if [ "$VOICE_HEALTH_BEFORE" = "healthy" ] && ! printf '%s\n' "$VOICE_HEALTH_LOG_BEFORE" | grep -q 'reason=no_key'; then
    VOICE_KEY_READY_BEFORE="1"
else
    VOICE_KEY_READY_BEFORE="0"
fi
log "Services running before the update: pib-backend=[$(printf '%s' "$BACKEND_SERVICES_BEFORE" | tr '\n' ' ')] cerebra=[$(printf '%s' "$CEREBRA_SERVICES_BEFORE" | tr '\n' ' ')]"
validate_repository "pib-backend" "$BACKEND_DIR"
validate_repository "cerebra" "$CEREBRA_DIR"
sync_deployment_recovery_helper || fail "Failed to preserve the deployment recovery helper before checkout"
check_watchdog_conflict
reclaim_docker_disk_before_build
check_disk_budget
BACKEND_BEFORE="$(git -C "$BACKEND_DIR" rev-parse HEAD)"
CEREBRA_BEFORE="$(git -C "$CEREBRA_DIR" rev-parse HEAD)"
if PREVIOUS_APP_VERSION="$(resolve_app_version "$BACKEND_DIR")"; then
    log "Installed release before update: APP_VERSION=${PREVIOUS_APP_VERSION}"
else
    PREVIOUS_APP_VERSION=""
fi
backup_database || fail "WAL-safe database backup failed"

check_cancel
write_status "fetching" "Fetching release targets"
if [ "$CHANNEL" = "release" ]; then
    BRANCH="main"
else
    BRANCH="develop"
fi
if [ -n "${BACKEND_PIN:-}" ] || [ -n "${CEREBRA_PIN:-}" ]; then
    [ -n "${BACKEND_PIN:-}" ] && [ -n "${CEREBRA_PIN:-}" ] || fail "Pinned update is missing one repository target"
    log "Installing recorded targets pib-backend=${BACKEND_PIN} cerebra=${CEREBRA_PIN} release=${RELEASE_TAG:-develop-pin}"
    write_status "fetching" "Fetching pib-backend target (${RELEASE_TAG:-${BACKEND_PIN:0:8}})"
    checkout_recorded_target "$BACKEND_DIR" "$BRANCH" "$BACKEND_PIN" || fail "Failed to check out recorded pib-backend target ${BACKEND_PIN}"
    write_status "fetching" "Fetching cerebra target (${RELEASE_TAG:-${CEREBRA_PIN:0:8}})"
    checkout_recorded_target "$CEREBRA_DIR" "$BRANCH" "$CEREBRA_PIN" || fail "Failed to check out recorded cerebra target ${CEREBRA_PIN}"
    BACKEND_TARGET="$BACKEND_PIN"
    CEREBRA_TARGET="$CEREBRA_PIN"
else
    log "Channel-only request: checking out the moving ${BRANCH} branch. This is the legacy request shape and is not a pinned release."
    write_status "fetching" "Fetching pib-backend (${BRANCH})"
    fetch_repository "$BACKEND_DIR" "$BRANCH" || fail "Failed to fetch pib-backend"
    write_status "fetching" "Fetching cerebra (${BRANCH})"
    fetch_repository "$CEREBRA_DIR" "$BRANCH" || fail "Failed to fetch cerebra"
    BACKEND_TARGET="$(git -C "$BACKEND_DIR" rev-parse HEAD)"
    CEREBRA_TARGET="$(git -C "$CEREBRA_DIR" rev-parse HEAD)"
fi
git -C "$CEREBRA_DIR" submodule update --init --recursive || fail "Failed to update cerebra submodules"
sync_deployment_recovery_helper || fail "Failed to stage the deployment recovery helper"
if ! APP_VERSION="$(resolve_app_version "$BACKEND_DIR")"; then
    if [ -n "${RELEASE_TAG:-}" ]; then
        APP_VERSION="$RELEASE_TAG"
        log "Confirmed release ${RELEASE_TAG} is the APP_VERSION; tag lookup on HEAD^2/HEAD did not find a different tag"
    else
        fail "Release checkout has no git tag on ${BACKEND_TARGET} (HEAD^2 or HEAD) after fetching branch ${BRANCH} with tags; refusing to build with the compose-file APP_VERSION fallback"
    fi
fi
log "Resolved APP_VERSION=${APP_VERSION} for pib-backend at ${BACKEND_TARGET}"
PIB_SDK_VERSION="$(read_pib_sdk_version)" || fail "pib_sdk_version.txt is missing or empty"
export PIB_SDK_VERSION
log "Resolved PIB_SDK_VERSION=${PIB_SDK_VERSION} for container builds"

check_cancel
write_status "fetching" "Comparing the model store with models/manifest.yaml"
sync_model_store || fail "OAK model store does not match models/manifest.yaml and provisioning failed"

check_cancel
extend_watchdog_for_build
reclaim_docker_disk_before_build
check_disk_budget
write_status "building" "Building and recreating backend and cerebra containers (APP_VERSION=${APP_VERSION})"
assert_checkouts_match_targets
write_status "building" "Updating and recreating pib-backend containers (APP_VERSION=${APP_VERSION})"
build_backend_stack || fail "Backend container build failed"
write_status "building" "Updating and recreating cerebra container (APP_VERSION=${APP_VERSION})"
build_cerebra_stack || fail "Cerebra container build failed"

check_cancel
write_status "restarting" "Waiting for the recreated flask-app"
wait_for_flask || fail "flask-app did not become ready"

check_cancel
write_status "migrating" "Verifying the startup migration reached the Alembic head"
if ! verify_migration; then
    rollback_once
fi

check_cancel
write_status "verifying" "Verifying ros-programs carries the required pib-sdk"
if ! verify_pib_sdk; then
    rollback_once
fi

check_cancel
write_status "installing" "Installing the robot model"
# Without it the 3D tab answers 404. A failed download is only fatal when no model is installed
# at all - an older one still lets the console work.
if ! bash "$BACKEND_DIR/setup/installation_scripts/install_robot_model.sh"; then
    if ! docker exec pib-backend-flask-app-1 sh -c 'test -f /data/robot-model/model.json || ls /data/robot-model/*/model.json >/dev/null 2>&1' 2>/dev/null; then
        fail "robot model missing and could not be installed"
    fi
    print WARN "robot model update skipped; keeping the installed version"
fi

check_cancel
write_status "verifying" "Verifying API, containers, and checked-out revisions"
if ! verify_result; then
    rollback_once
fi

record_deployment_state || fail "Update completed but deployment recovery state could not be recorded"
prune_obsolete_deployment_images
discard_model_store_snapshot
write_revision "pib-backend" "$BACKEND_TARGET"
write_revision "cerebra" "$CEREBRA_TARGET"
write_status "done" "Update completed and verified. Installed ${APP_VERSION}; pib-backend ${BACKEND_TARGET}; cerebra ${CEREBRA_TARGET}. The API answered and the database migration matches the Alembic head. The WAL-safe backup was kept; user data was not restored from it."
rm -f "$REQUEST_FILE" "$CANCEL_FILE"
