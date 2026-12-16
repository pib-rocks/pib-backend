#!/bin/bash

# This script is responsible to setup the Docker Engine + Containers to run Cerebra
# To properly run it, is relies on being sourced by the setup-pib.sh script
# Also see: https://github.com/docker/docker-install for a more comprehensive docker installation script


version_gte() {
	if [ -z "$VERSION" ]; then
			return 0
	fi
	version_compare "$VERSION" "$1"
}

# ---- registry pull retries (PR-2448) -------------------------------------------------------
# The Pi's Wi-Fi drops long connections. `docker compose pull` starts every service at once,
# so one dropped connection failed all ten images; pulling one service at a time with a
# bounded retry keeps the link usable and the failure local. PIB_PULL_MAX_ATTEMPTS and
# PIB_PULL_RETRY_DELAY_SECONDS are validated here so the unit tests can set the delay to 0.
PIB_PULL_MAX_ATTEMPTS="${PIB_PULL_MAX_ATTEMPTS:-3}"
PIB_PULL_RETRY_DELAY_SECONDS="${PIB_PULL_RETRY_DELAY_SECONDS:-10}"
case "$PIB_PULL_MAX_ATTEMPTS" in
    '' | *[!0-9]*) PIB_PULL_MAX_ATTEMPTS=3 ;;
esac
[ "$PIB_PULL_MAX_ATTEMPTS" -ge 1 ] || PIB_PULL_MAX_ATTEMPTS=1
case "$PIB_PULL_RETRY_DELAY_SECONDS" in
    '' | *[!0-9]*) PIB_PULL_RETRY_DELAY_SECONDS=10 ;;
esac
# Set by pull_project_services: why the last pull failed, empty on success.
PULL_FAILURE_REASON=""

# Prints manifest_missing, transient_network or unknown for a pull log. The classifier lives
# in update_backend_images.py (stdlib only) so setup and the update runner agree on it.
function pull_failure_reason() {
    local log_file="$1"
    local helper="$BACKEND_DIR/setup/update_backend_images.py"
    local reason

    if [ ! -f "$helper" ] || ! command_exists python3; then
        printf '%s\n' unknown
        return 0
    fi
    reason="$(python3 "$helper" classify-pull <"$log_file" 2>/dev/null || true)"
    case "$reason" in
        manifest_missing | transient_network | unknown) printf '%s\n' "$reason" ;;
        *) printf '%s\n' unknown ;;
    esac
}

# pull_with_retry LOGFILE LABEL COMMAND...: run one compose pull, appending to LOGFILE.
# Returns at once for a missing manifest/image (the build fallback has to start now) and
# retries a transient network failure with linear backoff. Anything else (reason unknown)
# is not retried: it would fail the same way again.
function pull_with_retry() {
    local log_file="$1" label="$2"
    shift 2
    local attempt=1 status=0 reason
    local attempt_log

    attempt_log="$(mktemp)" || return 1
    while :; do
        : > "$attempt_log"
        status=0
        "$@" >"$attempt_log" 2>&1 || status=$?
        cat "$attempt_log" >> "$log_file"
        if [ "$status" -eq 0 ]; then
            rm -f "$attempt_log"
            PULL_FAILURE_REASON=""
            return 0
        fi
        reason="$(pull_failure_reason "$attempt_log")"
        PULL_FAILURE_REASON="$reason"
        if [ "$reason" = "manifest_missing" ]; then
            rm -f "$attempt_log"
            print WARN "${label} pull failed (exit ${status}): manifest or image is missing; not retrying"
            return "$status"
        fi
        if [ "$reason" != "transient_network" ] || [ "$attempt" -ge "$PIB_PULL_MAX_ATTEMPTS" ]; then
            rm -f "$attempt_log"
            print WARN "${label} pull failed (reason ${reason}, exit ${status})"
            return "$status"
        fi
        print WARN "${label} pull failed (reason ${reason}, exit ${status}); retrying in $((attempt * PIB_PULL_RETRY_DELAY_SECONDS))s (attempt ${attempt}/${PIB_PULL_MAX_ATTEMPTS})"
        sleep "$((attempt * PIB_PULL_RETRY_DELAY_SECONDS))"
        attempt=$((attempt + 1))
    done
}

# pull_project_services LOGFILE LABEL COMPOSE_ARGV...: pull each service of a compose project
# one at a time (see pull_with_retry above for why). COMPOSE_ARGV is the command through
# `pull` (with sudo and its environment) - the service name is appended per iteration, and
# an empty service list falls back to a single project-wide pull (stub or older compose).
# Sudo environment assignments used by pull_project_services; the container start step sets
# it so a pull runs under the same allowlist as the following `up`.
PULL_SUDO_ENV=()

# pull_project_services LABEL LOGFILE COMPOSE_FILE [EXTRA_COMPOSE_ARGS...]: pull the
# project's services one after the other, each with the bounded retry of pull_with_retry.
# `config --services` runs without sudo: it only reads the compose file, and `pull` needs
# the daemon. A compose file that answers no services falls back to one project-wide pull.
function pull_project_services() {
    local label="$1" log_file="$2" compose_file="$3"
    shift 3
    local -a extra=("$@")
    local -a services=()
    local -a env_assignments=("${PULL_SUDO_ENV[@]}")
    local service status=0

    PULL_FAILURE_REASON=""
    : > "$log_file"
    mapfile -t services < <(
        env "${env_assignments[@]}" docker compose -f "$compose_file" "${extra[@]}" config --services 2>/dev/null |
            sed '/^[[:space:]]*$/d'
    )
    if [ "${#services[@]}" -eq 0 ]; then
        pull_with_retry "$log_file" "$label" \
            sudo "${env_assignments[@]}" docker compose -f "$compose_file" "${extra[@]}" pull || status=$?
        return "$status"
    fi
    print INFO "${label}: pulling ${#services[@]} service image(s) one at a time"
    for service in "${services[@]}"; do
        status=0
        pull_with_retry "$log_file" "${label} ${service}" \
            sudo "${env_assignments[@]}" docker compose -f "$compose_file" "${extra[@]}" pull "$service" || status=$?
        if [ "$status" -ne 0 ]; then
            return "$status"
        fi
    done
    return 0
}






# Prints the pull log of a failed pull so setup-pib.log names the reason.
function report_pull_failure() {
    local label="$1" log_file="$2" reason="$3"

    print ERROR "${label} registry pull failed (reason ${reason}); see the pull log below"
    tail -n 40 "$log_file"
}

# /etc/docker/daemon.json is merged, never overwritten: every key an operator put there
# stays, only max-concurrent-downloads is added when it is unset. Two downloads at a time
# keep a Pi's Wi-Fi usable; the compose default of ten in parallel is what turned one
# dropped connection into "every image failed" (PR-2448).
# PIB_DOCKER_DAEMON_JSON and PIB_SKIP_DOCKER_RELOAD let the unit tests use a scratch file.
function configure_docker_daemon_network() {
    local daemon_json="${PIB_DOCKER_DAEMON_JSON:-/etc/docker/daemon.json}"
    local staged output status

    require_nonempty daemon_json || return 1

    # Without an override only touch the config of an installed Docker: apt creates /etc/docker
    # when it installs the engine. The guard keeps a unit test that sources this file on a host
    # without Docker away from that host's own daemon.json.
    if [ -z "${PIB_DOCKER_DAEMON_JSON:-}" ] && [ ! -d "$(dirname "$daemon_json")" ]; then
        print INFO "Docker is not installed ($(dirname "$daemon_json") is missing); download concurrency was not configured"
        return 0
    fi

    if ! command_exists python3; then
        print WARN "python3 is missing; Docker daemon download concurrency was not configured"
        return 0
    fi

    staged="$(mktemp)" || return 1
    status=0
    output="$(python3 - "$daemon_json" "$staged" 2>&1 <<'PY'
import json
import sys
from pathlib import Path

source = Path(sys.argv[1])
target = Path(sys.argv[2])
data = {}
if source.is_file():
    text = source.read_text(encoding="utf-8").strip()
    if text:
        try:
            loaded = json.loads(text)
        except json.JSONDecodeError as error:
            print(f"{source} is not valid JSON: {error}", file=sys.stderr)
            raise SystemExit(2)
        if not isinstance(loaded, dict):
            print(f"{source} does not hold a JSON object", file=sys.stderr)
            raise SystemExit(2)
        data = loaded
if "max-concurrent-downloads" in data:
    print("unchanged")
    raise SystemExit(0)
data["max-concurrent-downloads"] = 2
target.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n", encoding="utf-8")
print("changed")
PY
)" || status=$?
    if [ "$status" -eq 2 ]; then
        rm -f "$staged"
        print WARN "left ${daemon_json} untouched (${output}); Docker daemon download concurrency was not configured"
        return 0
    fi
    if [ "$status" -ne 0 ]; then
        rm -f "$staged"
        print WARN "could not merge ${daemon_json} (${output}); Docker daemon download concurrency was not configured"
        return 0
    fi
    if [ "$output" = "unchanged" ]; then
        rm -f "$staged"
        print INFO "Docker daemon already limits concurrent downloads in ${daemon_json}"
        return 0
    fi

    sudo mkdir -p "$(dirname "$daemon_json")" || { rm -f "$staged"; return 1; }
    sudo cp "$staged" "$daemon_json" || { rm -f "$staged"; return 1; }
    sudo chmod 0644 "$daemon_json" || { rm -f "$staged"; return 1; }
    rm -f "$staged"
    print INFO "Limited Docker daemon downloads to 2 at a time in ${daemon_json}"

    # Only a running daemon needs the reload, and only when the file actually changed.
    if ! command_exists systemctl || ! systemctl is-active --quiet docker 2>/dev/null; then
        print INFO "Docker is not running; the new daemon.json applies at the next start"
        return 0
    fi
    if [ "${PIB_SKIP_DOCKER_RELOAD:-0}" = "1" ]; then
        print INFO "PIB_SKIP_DOCKER_RELOAD=1; the running Docker daemon keeps its old limits"
        return 0
    fi
    # A restart is cleaner than a reload (docker only reloads a subset of daemon.json), and
    # containers with a restart policy come back on their own.
    sudo systemctl restart docker || sudo systemctl reload docker || \
        print WARN "could not restart Docker; the download limit applies at the next start"
    return 0
}

# Installs the Docker Engine on supported linux distributions (ubuntu, debian, raspbian)
function install_docker_engine() {
    print INFO "Installing Docker Engine"

    local sh_c='sudo sh -c'
    if command_exists docker; then
        # Also for an existing install: without the limit a compose pull of ten services
        # opens ten parallel downloads and the Pi's Wi-Fi drops most of them (PR-2448).
        configure_docker_daemon_network
        print WARN "Docker Engine already installed; skipping installation"
        return
    fi

    print INFO "Installing Docker Engine for ${DISTRIBUTION} ${DIST_VERSION}"
    print INFO "$USER"

    # Install Docker Engine
    apt_repo="deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/$DISTRIBUTION $DIST_VERSION stable"
    (
        $sh_c 'apt-get update -qq >/dev/null'
        $sh_c "DEBIAN_FRONTEND=noninteractive apt-get install -y -qq apt-transport-https ca-certificates curl >/dev/null"
        $sh_c 'install -m 0755 -d /etc/apt/keyrings'
        $sh_c "curl -fsSL \"https://download.docker.com/linux/$DISTRIBUTION/gpg\" -o /etc/apt/keyrings/docker.asc"
        $sh_c "chmod a+r /etc/apt/keyrings/docker.asc"
        $sh_c "echo \"$apt_repo\" > /etc/apt/sources.list.d/docker.list"
        $sh_c 'apt-get update -qq >/dev/null'
    )
    pkg_version=""
    if [ -n "$VERSION" ]; then
        pkg_pattern="$(echo "$VERSION" | sed 's/-ce-/~ce~.*/g' | sed 's/-/.*/g')"
        search_command="apt-cache madison docker-ce | grep '$pkg_pattern' | head -1 | awk '{\$1=\$1};1' | cut -d' ' -f 3"
        pkg_version="$($sh_c "$search_command")"
        if [ -z "$pkg_version" ]; then
            print ERROR "${VERSION} not found"
            return 1
        fi
        if version_gte "18.09"; then
            search_command="apt-cache madison docker-ce-cli | grep '$pkg_pattern' | head -1 | awk '{\$1=\$1};1' | cut -d' ' -f 3"
            cli_pkg_version="=$($sh_c "$search_command")"
        fi
        pkg_version="=$pkg_version"
    fi

    (
        pkgs="docker-ce${pkg_version%=}"
        if version_gte "18.09"; then
            pkgs="$pkgs docker-ce-cli${cli_pkg_version%=} containerd.io"
        fi
        if version_gte "20.10"; then
            pkgs="$pkgs docker-compose-plugin docker-ce-rootless-extras$pkg_version"
        fi
        if version_gte "23.0"; then
            pkgs="$pkgs docker-buildx-plugin"
        fi
        $sh_c "DEBIAN_FRONTEND=noninteractive apt-get install -y -qq $pkgs >/dev/null"
    )
    print SUCCESS "Docker Engine installed"
}

function setup_docker_cleaner_service() {
    print INFO "Setting up Docker container cleanup service"
    sudo cp "$BACKEND_DIR/setup/setup_files/docker_cleaner.service" /etc/systemd/system/
    sudo systemctl daemon-reload
    sudo systemctl enable docker_cleaner.service
    local start_output
    if ! start_output=$(sudo systemctl start docker_cleaner.service 2>&1); then
        print ERROR "failed to start docker_cleaner.service: ${start_output}"
        return 1
    fi
    print SUCCESS "Docker container cleanup service installed and started"
}

function setup_update_watchdog_helper() {
    print INFO "Setting up update watchdog helper"
    sudo install -o root -g root -m 0755 \
      "$BACKEND_DIR/setup/setup_files/pib-update-watchdog.sh" \
      /usr/local/sbin/pib-update-watchdog || return 1

    local sudoers_temp
    sudoers_temp="$(mktemp)" || return 1
    printf '%s\n' \
      'pib ALL=(root) NOPASSWD: /usr/local/sbin/pib-update-watchdog' \
      > "$sudoers_temp"
    if ! sudo visudo -c -f "$sudoers_temp"; then
        rm -f "$sudoers_temp"
        print ERROR "invalid sudoers rule for update watchdog helper"
        return 1
    fi
    if ! sudo install -o root -g root -m 0440 \
      "$sudoers_temp" /etc/sudoers.d/pib-update-watchdog; then
        rm -f "$sudoers_temp"
        return 1
    fi
    rm -f "$sudoers_temp"
    print SUCCESS "Update watchdog helper installed"
}

function setup_update_service() {
    print INFO "Setting up host-side update service"
    # setgid (2770) so files created by the root flask container inherit the pib
    # group; together with 0660 in the backend's atomic write this is what lets
    # the runner (User=pib) read request.json at all.
    sudo install -d -o pib -g pib -m 2770 /home/pib/app/.update
    # Keep recovery code outside the checkouts: rollback may reset backend to a
    # revision that predates deployment_recovery.py, while systemd still needs
    # the helper after reboot.
    sudo install -o pib -g pib -m 0750 \
      "$BACKEND_DIR/setup/deployment_recovery.py" \
      /home/pib/app/.update/deployment_recovery.py || return 1
    sudo install -o root -g root -m 0644 \
      "$BACKEND_DIR/setup/setup_files/pib-update.service" \
      /etc/systemd/system/pib-update.service
    sudo install -o root -g root -m 0644 \
      "$BACKEND_DIR/setup/setup_files/pib-update.path" \
      /etc/systemd/system/pib-update.path
    sudo install -o root -g root -m 0644 \
      "$BACKEND_DIR/setup/setup_files/pib-update-check.service" \
      /etc/systemd/system/pib-update-check.service
    sudo install -o root -g root -m 0644 \
      "$BACKEND_DIR/setup/setup_files/pib-deployment-recovery.service" \
      /etc/systemd/system/pib-deployment-recovery.service
    sudo install -o root -g root -m 0644 \
      "$BACKEND_DIR/setup/setup_files/pib-update-check.path" \
      /etc/systemd/system/pib-update-check.path
    # The runner's executable bit lives in git (mode 100755). Do NOT chmod it
    # here: the runner resets the checkout to the remote revision on every
    # update, so a locally granted bit would be a permanent dirty file that
    # blocks the next update - and after the reset ExecStart could not execute
    # the runner at all.
    sudo systemctl daemon-reload

    local enable_output
    if ! enable_output=$(sudo systemctl enable pib-update.path 2>&1); then
        print ERROR "failed to enable pib-update.path: ${enable_output}"
        return 1
    fi
    if ! enable_output=$(sudo systemctl enable pib-update-check.path 2>&1); then
        print ERROR "failed to enable pib-update-check.path: ${enable_output}"
        return 1
    fi
    if ! enable_output=$(sudo systemctl enable pib-deployment-recovery.service 2>&1); then
        print ERROR "failed to enable pib-deployment-recovery.service: ${enable_output}"
        return 1
    fi
    local start_output
    if ! start_output=$(sudo systemctl start pib-update.path 2>&1); then
        print ERROR "failed to start pib-update.path: ${start_output}"
        return 1
    fi
    if ! start_output=$(sudo systemctl start pib-update-check.path 2>&1); then
        print ERROR "failed to start pib-update-check.path: ${start_output}"
        return 1
    fi
    # Marker the backend checks: without it the API reports runner_missing and
    # refuses to queue an update, because docker creates the bind-mount point for
    # a missing host directory on its own - a bare directory is not a runner.
    local marker
    marker="$(mktemp)"
    printf '{"schemaVersion":1,"installedAt":"%s","runner":"%s","updateCheck":true,"units":["pib-update.path","pib-update.service","pib-update-check.path","pib-update-check.service"]}\n' \
        "$(date -u +%Y-%m-%dT%H:%M:%SZ)" \
        "$BACKEND_DIR/setup/update_runner.sh" > "$marker"
    sudo install -o pib -g pib -m 0664 "$marker" /home/pib/app/.update/service.json
    rm -f "$marker"
    print SUCCESS "Host-side update service installed and watching for requests"
}

function setup_display_web_service() {
    print INFO "Setting up host-side display web service"
    # Separate from pib-update.service: that unit is exclusive and holds
    # docker-level power. The directory already exists and is drwxrws--- pib:pib.
    # Do not change its mode or ownership. The runner is executable in git;
    # do not change that mode here either, or the next update sees a dirty tree.
    sudo install -o root -g root -m 0644 \
      "$BACKEND_DIR/setup/setup_files/pib-display-web.service" \
      /etc/systemd/system/pib-display-web.service
    sudo install -o root -g root -m 0644 \
      "$BACKEND_DIR/setup/setup_files/pib-display-web.path" \
      /etc/systemd/system/pib-display-web.path
    sudo systemctl daemon-reload

    local enable_output
    if ! enable_output=$(sudo systemctl enable pib-display-web.path 2>&1); then
        print ERROR "failed to enable pib-display-web.path: ${enable_output}"
        return 1
    fi
    local start_output
    if ! start_output=$(sudo systemctl start pib-display-web.path 2>&1); then
        print ERROR "failed to start pib-display-web.path: ${start_output}"
        return 1
    fi
    print SUCCESS "Host-side display web service installed and watching for requests"
}

function setup_hermes_view_service() {
    print INFO "Setting up filtered Hermes view service"
    require_nonempty BACKEND_DIR || return 1
    sudo install -o root -g root -m 0644 \
      "$BACKEND_DIR/setup/voice_egress/pib-voice-hermes-view.service" \
      /etc/systemd/system/pib-voice-hermes-view.service || return 1
    sudo systemctl daemon-reload || return 1

    local enable_output
    if ! enable_output=$(sudo systemctl enable pib-voice-hermes-view.service 2>&1); then
        print ERROR "failed to enable pib-voice-hermes-view.service: ${enable_output}"
        return 1
    fi
    local start_output
    if ! start_output=$(sudo systemctl start pib-voice-hermes-view.service 2>&1); then
        print ERROR "failed to start pib-voice-hermes-view.service: ${start_output}"
        return 1
    fi
    # Prove the invariants the containers rely on before a single turn runs:
    # the view root must be writable (profile config, session database, install
    # locks) and only the secret covers may be read-only. A read-only root
    # silently breaks every model turn (PR-2131).
    local view_output view_script="$BACKEND_DIR/setup/voice_egress/apply.sh"
    if [[ -f "$view_script" ]]; then
        if ! view_output=$(bash "$view_script" check-view 2>&1); then
            print ERROR "filtered Hermes view is not usable: ${view_output//$'\n'/ }"
            return 1
        fi
        print INFO "Hermes view: ${view_output//$'\n'/ }"
    else
        print WARN "voice egress apply.sh is missing; the Hermes view was not verified"
    fi
    print SUCCESS "Filtered Hermes view service installed and started"
}

function verify_vendored_blockly() {
    print INFO "Verifying vendored pib-blockly sources"

    local blockly_blocks="$BACKEND_DIR/pib_blockly/pib_blockly_server/src/pib-blockly/program-blocks/custom-blocks.ts"
    if [ ! -f "$blockly_blocks" ]; then
        print ERROR "vendored pib-blockly is missing required files at ${blockly_blocks}"
        return 1
    fi

    print SUCCESS "Vendored pib-blockly sources found"
}

# The image builds print thousands of lines. They go to their own file so setup-pib.log keeps
# only the progress of the setup; the terminal still shows them when one is attached.
DOCKER_BUILD_LOG="${PIB_DOCKER_BUILD_LOG:-$HOME/setup-pib-docker-build.log}"

# run_logged_compose LABEL COMMAND...: run a compose command with its output appended to
# DOCKER_BUILD_LOG (and mirrored to the terminal, if any). Returns the command's status.
function run_logged_compose() {
    local label="$1"
    shift
    local status
    print INFO "${label}: output goes to ${DOCKER_BUILD_LOG}"
    if { : >/dev/tty; } 2>/dev/null; then
        "$@" 2>&1 | tee -a "$DOCKER_BUILD_LOG" >/dev/tty
        status=${PIPESTATUS[0]}
    else
        "$@" >>"$DOCKER_BUILD_LOG" 2>&1
        status=$?
    fi
    if [ "$status" -ne 0 ]; then
        print ERROR "${label} failed (rc=${status}); last lines of ${DOCKER_BUILD_LOG}:"
        tail -n 40 "$DOCKER_BUILD_LOG"
    fi
    return "$status"
}

# Prints the release tag of a checkout (HEAD^2 on a --no-ff release merge, else HEAD).
# Profiles passed to docker compose for the backend stack. Hermes services
# (hermes-daemon, host view) are omitted when PIB_SMART_CHATS=0 (--direct-llm).
function backend_compose_profiles() {
    local -a profiles=(all)
    if [ "${PIB_SMART_CHATS:-1}" != "0" ]; then
        profiles+=(hermes)
    fi
    printf '%s\n' "${profiles[@]}"
}

function release_tag_at() {
    local directory="$1"
    local tag
    tag="$(git -C "$directory" tag --points-at 'HEAD^2' 2>/dev/null | head -n 1)"
    if [ -z "$tag" ]; then
        tag="$(git -C "$directory" tag --points-at HEAD 2>/dev/null | head -n 1)"
    fi
    [ -n "$tag" ] || return 1
    printf '%s\n' "$tag"
}

function start_container() {
    print INFO "Starting container"
    # On a fresh install the engine is only there by now, so daemon.json is written here as
    # well (install_docker_engine covers the already-installed case). declare -F keeps this
    # function runnable when the unit tests cut it out of this file without the helper.
    if declare -F configure_docker_daemon_network > /dev/null 2>&1; then
        configure_docker_daemon_network || print WARN "could not configure the Docker daemon download limit"
    fi
    local update_dir="${PIB_UPDATE_DIR:-/home/pib/app/.update}"
    sudo install -d -o pib -g pib -m 2770 "$update_dir" || return 1
    local deployment_lock_fd
    local previous_umask
    previous_umask="$(umask)"
    umask 0007
    if ! exec {deployment_lock_fd}>>"$update_dir/deployment.lock"; then
        umask "$previous_umask"
        return 1
    fi
    umask "$previous_umask"
    flock "$deployment_lock_fd" || return 1
    echo "TRYB_URL_PREFIX=https://platform.tryb.ai" > "$BACKEND_DIR"/password.env
    local backend_version="" frontend_version="" backend_tag="develop" frontend_tag="develop"
    local use_registry=1
    case "${PIB_USE_REGISTRY_IMAGES:-1}" in
        0 | false | FALSE | no | NO | off | OFF)
            use_registry=0
            ;;
    esac
    local -a backend_env=(
      "PIB_HARDWARE_VARIANT=$PIB_HARDWARE_VARIANT"
      "PIB_SMART_CHATS=${PIB_SMART_CHATS:-1}"
    )
    local -a frontend_env=()
    if backend_version="$(release_tag_at "$BACKEND_DIR")"; then
        print INFO "pib-backend APP_VERSION=${backend_version}"
        backend_env+=("APP_VERSION=$backend_version")
        backend_tag="$backend_version"
    fi
    if [ -n "${PIB_IMAGE_TAG:-}" ]; then
        backend_tag="$PIB_IMAGE_TAG"
    fi
    backend_env+=("PIB_IMAGE_TAG=$backend_tag")

    if frontend_version="$(release_tag_at "$FRONTEND_DIR")"; then
        print INFO "cerebra APP_VERSION=${frontend_version}"
        frontend_env+=("APP_VERSION=$frontend_version")
        frontend_tag="$frontend_version"
    fi
    if [ -n "${PIB_IMAGE_TAG:-}" ]; then
        frontend_tag="$PIB_IMAGE_TAG"
    fi
    frontend_env+=("PIB_IMAGE_TAG=$frontend_tag")

    local profile
    local -a compose_profiles=()
    while IFS= read -r profile; do
        [ -n "$profile" ] || continue
        compose_profiles+=(--profile "$profile")
    done < <(backend_compose_profiles)

    local backend_started=0
    local pull_log
    pull_log="$(mktemp)" || return 1
    if [ "$use_registry" -eq 1 ]; then
        PULL_SUDO_ENV=("${backend_env[@]}")
        if pull_project_services "pib-backend" "$pull_log" "$BACKEND_DIR/docker-compose.yaml" \
            "${compose_profiles[@]}" \
            && { cat "$pull_log" >> "$DOCKER_BUILD_LOG"; true; } \
            && run_logged_compose "pib-backend container start (registry)" \
            sudo "${backend_env[@]}" \
            docker compose -f "$BACKEND_DIR/docker-compose.yaml" "${compose_profiles[@]}" up -d --no-build; then
            backend_started=1
        else
            cat "$pull_log" >> "$DOCKER_BUILD_LOG"
            report_pull_failure "pib-backend" "$pull_log" "${PULL_FAILURE_REASON:-unknown}"
            # PR-2448: a transient network failure fails the source build the same way, only
            # after 20+ minutes. Say so instead of starting that build.
            if [ "${PULL_FAILURE_REASON:-}" = "transient_network" ] \
                && [ "${PIB_BUILD_ON_NETWORK_PULL_FAILURE:-0}" != "1" ]; then
                rm -f "$pull_log"
                print ERROR "pib-backend registry pull failed due to a transient network error; not starting a local source build"
                print ERROR "Reconnect the network and re-run setup, or set PIB_BUILD_ON_NETWORK_PULL_FAILURE=1 to build from source anyway"
                return 1
            fi
        fi
    fi
    if [ "$backend_started" -eq 0 ]; then
        run_logged_compose "pib-backend image build" \
          sudo "${backend_env[@]}" \
          docker compose -f "$BACKEND_DIR/docker-compose.yaml" "${compose_profiles[@]}" up -d --build \
          || { rm -f "$pull_log"; return 1; }
    fi
    print SUCCESS "Started pib-backend container"

    local frontend_started=0
    if [ "$use_registry" -eq 1 ]; then
        PULL_SUDO_ENV=("${frontend_env[@]}")
        if pull_project_services "cerebra" "$pull_log" "$FRONTEND_DIR/docker-compose.yaml" \
            && { cat "$pull_log" >> "$DOCKER_BUILD_LOG"; true; } \
            && run_logged_compose "cerebra container start (registry)" \
            sudo "${frontend_env[@]}" \
            docker compose -f "$FRONTEND_DIR/docker-compose.yaml" up -d --no-build; then
            frontend_started=1
        else
            cat "$pull_log" >> "$DOCKER_BUILD_LOG"
            report_pull_failure "cerebra" "$pull_log" "${PULL_FAILURE_REASON:-unknown}"
            if [ "${PULL_FAILURE_REASON:-}" = "transient_network" ] \
                && [ "${PIB_BUILD_ON_NETWORK_PULL_FAILURE:-0}" != "1" ]; then
                rm -f "$pull_log"
                print ERROR "cerebra registry pull failed due to a transient network error; not starting a local source build"
                print ERROR "Reconnect the network and re-run setup, or set PIB_BUILD_ON_NETWORK_PULL_FAILURE=1 to build from source anyway"
                return 1
            fi
        fi
    fi
    rm -f "$pull_log"
    if [ "$frontend_started" -eq 0 ]; then
        run_logged_compose "cerebra container start" \
          sudo "${frontend_env[@]}" \
          docker compose -f "$FRONTEND_DIR/docker-compose.yaml" up -d --build || return 1
    fi
    print SUCCESS "Started cerebra container"

    # Capture the exact resolved Compose models under the same sudo allowlist and
    # profiles used above. Recomputing them in the caller's environment can record
    # different bind mounts or images than the running containers actually use.
    local backend_compose_config="${update_dir}/.pib-deployment-backend-$$.json"
    local frontend_compose_config="${update_dir}/.pib-deployment-cerebra-$$.json"
    local compose_status=0
    sudo "${backend_env[@]}" docker compose --project-name pib-backend -f "$BACKEND_DIR/docker-compose.yaml" \
      "${compose_profiles[@]}" config --format json >"$backend_compose_config" 2>>"$DOCKER_BUILD_LOG" || compose_status=$?
    if [ "$compose_status" -eq 0 ]; then
        sudo "${frontend_env[@]}" docker compose --project-name cerebra -f "$FRONTEND_DIR/docker-compose.yaml" \
          config --format json >"$frontend_compose_config" 2>>"$DOCKER_BUILD_LOG" || compose_status=$?
    fi
    if [ "$compose_status" -ne 0 ]; then
        print ERROR "Could not capture the installed Docker Compose configuration (rc=${compose_status})"
        tail -n 40 "$DOCKER_BUILD_LOG"
        rm -f "$backend_compose_config" "$frontend_compose_config"
        return 1
    fi
    chmod 600 "$backend_compose_config" "$frontend_compose_config" || {
        rm -f "$backend_compose_config" "$frontend_compose_config"
        return 1
    }

    local record_status=0
    PIB_UPDATE_DIR="$update_dir" PIB_BACKEND_DIR="$BACKEND_DIR" PIB_CEREBRA_DIR="$FRONTEND_DIR" \
    python3 "$BACKEND_DIR/setup/deployment_recovery.py" record \
      --backend-tag "$backend_tag" \
      --cerebra-tag "$frontend_tag" \
      --backend-version "$backend_version" \
      --cerebra-version "$frontend_version" \
      --hardware-variant "$PIB_HARDWARE_VARIANT" \
      --smart-chats "${PIB_SMART_CHATS:-1}" \
      --backend-compose-config "$backend_compose_config" \
      --cerebra-compose-config "$frontend_compose_config" || record_status=$?
    rm -f "$backend_compose_config" "$frontend_compose_config"
    [ "$record_status" -eq 0 ] || return "$record_status"
}

function add_pib_to_docker_group() {
    sudo usermod -aG docker pib
}

function open_database_permissions() {
    # The SQLite database lives in the container volume the compose file configures
    # (SQLALCHEMY_DATABASE_URI=sqlite:////data/pibdata.db), not in the checkout: the
    # old host path pib_api/flask/pibdata.db has not existed since the DB moved, so
    # every fresh install ended with "step 33: Open database permissions: FAILED
    # rc=1" while the stack was healthy (measured on a fresh pib4advanced install,
    # PR-2180). Resolve the configured path inside the running container instead.
    require_nonempty BACKEND_DIR || return 1
    local container db_path
    container="$(sudo docker ps --filter "name=flask-app" --format '{{.Names}}' 2>/dev/null | head -1)"
    if [[ -z "$container" ]]; then
        print INFO "no flask-app container running - database permissions untouched"
        return 0
    fi
    db_path="$(sudo docker exec "$container" printenv SQLALCHEMY_DATABASE_URI 2>/dev/null || true)"
    db_path="${db_path#sqlite:}"
    # sqlite:////data/x.db -> /data/x.db (collapse the leading slashes)
    db_path="$(printf '%s' "${db_path}" | sed -E 's#^/*#/#')"
    if [[ -z "$db_path" || "$db_path" == "/" ]]; then
        print INFO "no SQLite database configured - database permissions untouched"
        return 0
    fi
    if sudo docker exec "$container" test -f "$db_path"; then
        print INFO "database $db_path is writable: $(sudo docker exec "$container" stat -c '%A %U:%G' "$db_path")"
        return 0
    fi
    print ERROR "database $db_path is missing in $container"
    return 1
}

run_step "Install Docker Engine" install_docker_engine || print ERROR "failed to install docker engine"
# The docker group only exists after the engine is installed, and
# docker_cleaner.service runs as User=pib, so the membership has to be granted
# before that unit is started.
run_step "Add user pib to the docker group" add_pib_to_docker_group || { print ERROR "failed to add user 'pib' to docker group"; return 1; }
run_step "Verify vendored pib-blockly" verify_vendored_blockly || print ERROR "failed to verify vendored pib-blockly sources"
if [ "${PIB_SMART_CHATS:-1}" != "0" ]; then
  run_step "Set up Hermes view service" setup_hermes_view_service || print ERROR "failed to setup hermes view service"
fi
run_step "Build and start containers" start_container || print ERROR "failed to start containers"
run_step "Set up Docker cleaner service" setup_docker_cleaner_service || print ERROR "failed to setup docker cleaner service"
run_step "Set up update watchdog helper" setup_update_watchdog_helper || print ERROR "failed to setup update watchdog helper"
run_step "Set up host-side update service" setup_update_service || print ERROR "failed to setup host-side update service"
run_step "Set up host-side display web service" setup_display_web_service || print ERROR "failed to setup host-side display web service"
run_step "Open database permissions" open_database_permissions || print ERROR "failed to open database permissions"
