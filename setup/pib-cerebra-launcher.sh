#!/bin/bash
#
# Cerebra launcher behind the desktop shortcut and the pib-cerebra:// URL handler.
#
# The desktop entry is a non-executable Type=Link: PCManFM shows an "Execute File"
# prompt for Type=Application entries even with mode 755 (PR-2449). So the URL
# scheme carries the click - pib-cerebra.desktop calls this script with the URI,
# the script maps it to the Cerebra URL and starts Chromium in app mode on its own
# profile: no tabs, no address bar, normal window frame.
#
# A second click while the app window is up must not open a second window, so the
# running browser is tracked by a pidfile and identified by its --user-data-dir in
# /proc/<pid>/cmdline (same guard as setup/display_web_runner.sh). Chromium's own
# single-instance behaviour is not relied on.
#
# PIB_CEREBRA_CHROMIUM, PIB_CEREBRA_USER_DATA_DIR, PIB_CEREBRA_PID_FILE,
# PIB_CEREBRA_LOG_FILE and PIB_CEREBRA_STARTUP_POLLS let the unit tests point this
# at a stub browser and a scratch profile.

set -Eeuo pipefail

CHROMIUM_BIN="${PIB_CEREBRA_CHROMIUM:-chromium}"
USER_DATA_DIR="${PIB_CEREBRA_USER_DATA_DIR:-$HOME/.local/share/pib-cerebra/chromium}"
STATE_DIR="$(dirname "$USER_DATA_DIR")"
PID_FILE="${PIB_CEREBRA_PID_FILE:-$STATE_DIR/chromium.pid}"
LOG_FILE="${PIB_CEREBRA_LOG_FILE:-$STATE_DIR/launcher.log}"
STARTUP_POLLS="${PIB_CEREBRA_STARTUP_POLLS:-10}"
# The desktop manager starts this script without the session environment.
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/1000}"
export WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}"

log() {
    mkdir -p "$STATE_DIR" 2>/dev/null || true
    printf '[%s] %s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$*" >>"$LOG_FILE" 2>/dev/null || true
}

die() {
    log "error: $1"
    printf 'pib-cerebra: %s\n' "$1" >&2
    exit "${2:-1}"
}

# Maps the URI the desktop entry names onto the page Cerebra is served on.
cerebra_url_for() {
    case "${1:-}" in
        pib-cerebra://open | pib-cerebra://open/ | "")
            printf 'http://localhost\n'
            ;;
        *)
            return 1
            ;;
    esac
}

browser_pid_if_running() {
    local pid="" state="" cmdline=""
    if [ ! -f "$PID_FILE" ]; then
        return 1
    fi
    pid=$(tr -cd '0-9' <"$PID_FILE" || true)
    if [ -z "$pid" ]; then
        return 1
    fi
    if ! kill -0 "$pid" 2>/dev/null; then
        return 1
    fi
    state=$(ps -o s= -p "$pid" 2>/dev/null || true)
    state=${state//[[:space:]]/}
    if [ -z "$state" ] || [ "$state" = "Z" ]; then
        return 1
    fi
    if [ ! -r "/proc/$pid/cmdline" ]; then
        return 1
    fi
    cmdline=$(tr '\0' ' ' <"/proc/$pid/cmdline" 2>/dev/null || true)
    case "$cmdline" in
        *"--user-data-dir=${USER_DATA_DIR}"*) ;;
        *) return 1 ;;
    esac
    printf '%s\n' "$pid"
}

start_browser() {
    local url="$1"
    local pid="" attempt=0 state="" code=0
    if ! command -v "$CHROMIUM_BIN" >/dev/null 2>&1; then
        die "Chromium is not available on PATH ($CHROMIUM_BIN)"
    fi
    mkdir -p "$USER_DATA_DIR" || die "cannot create the Chromium profile $USER_DATA_DIR"

    # setsid(2) in the child, then exec, so $! is the browser itself and the leader
    # of its process group. The dedicated user-data-dir keeps the app window out of
    # the profile of a manually opened Chromium. --password-store=basic is the same
    # choice x-www-browser.desktop makes: the robot has no desktop keyring, and
    # without the flag Chromium asks for a password store in this fresh profile.
    python3 -c 'import errno, os, sys
try:
    os.setsid()
except OSError as exc:
    if exc.errno != errno.EPERM:
        raise
os.execvp(sys.argv[1], sys.argv[1:])' \
        "$CHROMIUM_BIN" \
        --app="$url" \
        --start-maximized \
        --no-first-run \
        --password-store=basic \
        --ozone-platform=wayland \
        --user-data-dir="$USER_DATA_DIR" >>"$LOG_FILE" 2>&1 &
    pid=$!

    while [ "$attempt" -lt "$STARTUP_POLLS" ]; do
        if ! kill -0 "$pid" 2>/dev/null; then
            code=0
            wait "$pid" || code=$?
            die "Chromium exited immediately with status ${code}"
        fi
        state=$(ps -o s= -p "$pid" 2>/dev/null || true)
        state=${state//[[:space:]]/}
        if [ "$state" = "Z" ]; then
            code=0
            wait "$pid" || code=$?
            die "Chromium exited immediately with status ${code}"
        fi
        attempt=$((attempt + 1))
        sleep 0.05
    done

    printf '%s\n' "$pid" >"$PID_FILE"
    log "Chromium started pid=$pid url=$url"
}

if ! URL=$(cerebra_url_for "${1:-}"); then
    die "unsupported Cerebra URI: ${1:-}" 2
fi

if EXISTING=$(browser_pid_if_running); then
    log "Chromium already running pid=$EXISTING; not starting another window"
    exit 0
fi

start_browser "$URL"
