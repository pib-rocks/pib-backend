#!/usr/bin/env bash
# Run the full backend test suite from the tests/ directory (Pi or dev host).
#
# Usage (from repo tests/ directory):
#   ./run_all_tests.sh
#   ./run_all_tests.sh --skip-docker
#   ./run_all_tests.sh --include-frontend
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
# The venv lives inside the repository by default, which means the robot's update
# runner (git clean) deletes it between runs and every run pays for a rebuild. Set
# PIB_TEST_VENV_DIR to keep it somewhere the updater leaves alone.
VENV_DIR="${PIB_TEST_VENV_DIR:-${REPO_ROOT}/.test-venv}"
RESULTS_DIR="${SCRIPT_DIR}/results/run-$(date +%Y%m%d-%H%M%S)"

SKIP_DOCKER=0
SKIP_JEST=0
SKIP_ROBOT=0
INCLUDE_FRONTEND=0

usage() {
    cat <<EOF
Usage: $(basename "$0") [OPTIONS]

Run pytest, Jest (Blockly), and Robot E2E tests. Intended for use on the Pi
from the tests/ directory; also works on a dev machine with Docker and Python.

Options:
  --skip-docker       Skip live Docker deployment tests (pytest -m docker)
  --skip-jest         Skip Blockly generator tests
  --skip-robot        Skip Robot Framework E2E suites
  --include-frontend  Also run tests/frontend/ (needs Cerebra :4200 + rfbrowser)
  -h, --help          Show this help

Environment:
  RUN_DOCKER_TESTS=1  Required for live Docker tests (set automatically unless --skip-docker)
  ROS2_TEST_MOCK=true Set for Robot E2E without ROS hardware (set automatically)
  PIB_ROBOT_URL       Live pytest E2E robot address (tests/e2e/test_*_e2e.py).
                      Required for those modules; they do not use http://localhost
                      unless this variable is set to it. Example on the robot:
                      PIB_ROBOT_URL=http://localhost ./run_all_tests.sh
                      On an 8 GB Pi, prefer driving the browser from another host:
                      PIB_ROBOT_URL=http://<robot-ip> ./run_all_tests.sh
  PIB_MIN_AVAILABLE_MEM_MB
                      Minimum MemAvailable (MiB) required before starting live
                      browser E2E suites (default: 1500, 0 disables the check).
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --skip-docker) SKIP_DOCKER=1; shift ;;
        --skip-jest) SKIP_JEST=1; shift ;;
        --skip-robot) SKIP_ROBOT=1; shift ;;
        --include-frontend) INCLUDE_FRONTEND=1; shift ;;
        -h | --help) usage; exit 0 ;;
        *) echo "Unknown option: $1" >&2; usage; exit 2 ;;
    esac
done

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

section() {
    echo ""
    echo "========== $1 =========="
}

failures=0
run_step() {
    local label=$1
    shift
    section "${label}"
    if "$@"; then
        echo -e "${GREEN}OK:${NC} ${label}"
    else
        echo -e "${RED}FAILED:${NC} ${label}" >&2
        failures=$((failures + 1))
    fi
}

ensure_venv() {
    section "Python virtualenv"
    # An existing directory is not a usable venv: an interrupted `python3 -m venv` leaves
    # one behind without bin/, and sourcing bin/activate then aborts the whole run.
    if [[ ! -x "${VENV_DIR}/bin/python" ]] || ! "${VENV_DIR}/bin/python" -c "" >/dev/null 2>&1; then
        if [[ -e "${VENV_DIR}" || -L "${VENV_DIR}" ]]; then
            echo "Rebuilding unusable ${VENV_DIR} ..."
            rm -rf "${VENV_DIR}"
        else
            echo "Creating ${VENV_DIR} ..."
        fi
        python3 -m venv "${VENV_DIR}"
    fi
    # shellcheck source=/dev/null
    source "${VENV_DIR}/bin/activate"
    pip install -q --upgrade pip setuptools
    # --prefer-binary: use prebuilt wheels instead of compiling C extensions
    # (e.g. grpcio) from source, which is slow and fragile on arm64 / Raspberry Pi.
    pip install -q --prefer-binary -r "${SCRIPT_DIR}/integration/requirements.txt" \
        -r "${SCRIPT_DIR}/infrastructure/requirements.txt" \
        -r "${SCRIPT_DIR}/requirements-camera.txt" \
        -r "${SCRIPT_DIR}/requirements-unit.txt" \
        playwright \
        lark
    pip install -q -e "${REPO_ROOT}/pib_hermes_config" \
        -e "${REPO_ROOT}/pib_capability" \
        -e "${REPO_ROOT}/pib_joint_curve" \
        -e "${REPO_ROOT}/pib_mcp_server" \
        -e "${REPO_ROOT}/public_api_client"
    playwright install chromium 2>/dev/null || true
    if [[ ${SKIP_ROBOT} -eq 0 ]] || [[ ${INCLUDE_FRONTEND} -eq 1 ]]; then
        pip install -q --prefer-binary -r "${SCRIPT_DIR}/requirements-robot.txt"
    fi
    echo -e "${GREEN}OK:${NC} venv ready"
}

check_flask() {
    section "Flask preflight"
    if curl -sf --max-time 5 "http://localhost:5000/motor" >/dev/null; then
        echo -e "${GREEN}OK:${NC} Flask responding on :5000"
        # A run on the robot itself needs no address: the live pytest E2E suite
        # reads PIB_ROBOT_URL and deliberately refuses to guess localhost, so a
        # workstation run stops instead of testing the wrong machine. The
        # preflight above can only pass where the stack answers locally, which
        # is exactly the robot case - derive the address from it and say so.
        if [[ -z "${PIB_ROBOT_URL:-}" ]]; then
            export PIB_ROBOT_URL="http://localhost"
            echo -e "${GREEN}OK:${NC} PIB_ROBOT_URL derived from the local stack: ${PIB_ROBOT_URL}"
        fi
        return 0
    fi
    echo -e "${YELLOW}WARN:${NC} Flask not reachable on http://localhost:5000 — Robot E2E may fail"
    return 0
}

# rosapi answers the parameter and service calls that every live UI suite depends on
# (the microphone page reads /doa_publisher:preset through it, poses and the voice
# assistant call services). Measured on the robot: after a few hours rosapi stops
# answering while /rosbridge_websocket keeps accepting connections and topics keep
# flowing, so thirteen suites failed with 10-90 s timeouts that read like broken
# features (PR-2176). Restart the bridge before the run instead of debugging it after.
check_ros_bridge() {
    section "ROS bridge preflight"
    local probe
    probe="$("${VENV_DIR}/bin/python" - <<'PY' 2>&1
import sys

try:
    import roslibpy
except ImportError:
    print("SKIP roslibpy missing")
    sys.exit(0)

client = roslibpy.Ros(host="localhost", port=9090)
try:
    client.run(timeout=10)
except Exception as exc:  # noqa: BLE001
    print(f"DOWN websocket: {type(exc).__name__}: {exc}")
    sys.exit(1)
if not client.is_connected:
    print("DOWN websocket not connected")
    sys.exit(1)

service = roslibpy.Service(client, "/rosapi/nodes", "rosapi_msgs/Nodes")
try:
    # Only "the service answers" counts: right after a bridge restart rosapi replies
    # with an empty node list while the graph is still populating, and requiring nodes
    # here turned a healthy bridge into a failed preflight step (PR-2176).
    service.call(roslibpy.ServiceRequest(), timeout=20)
except Exception as exc:  # noqa: BLE001
    print(f"DOWN rosapi: {type(exc).__name__}: {exc}")
    sys.exit(1)
finally:
    client.terminate()

print("OK rosapi answering")
PY
)"
    case "${probe}" in
        OK*)
            echo -e "${GREEN}OK:${NC} rosapi answering"
            return 0
            ;;
        SKIP*)
            echo -e "${YELLOW}WARN:${NC} rosapi not probed (${probe#SKIP })"
            return 0
            ;;
    esac
    local container
    container="$(docker ps --filter "name=rosbridge" --format '{{.Names}}' 2>/dev/null | head -1)"
    if [[ -z "${container}" ]]; then
        echo -e "${YELLOW}WARN:${NC} ${probe} — no rosbridge container to restart"
        return 0
    fi
    echo -e "${YELLOW}WARN:${NC} ${probe} — restarting ${container}"
    docker restart "${container}" >/dev/null
    local waited=0
    while (( waited < 120 )); do
        sleep 5
        waited=$(( waited + 5 ))
        if "${VENV_DIR}/bin/python" - <<'PY' >/dev/null 2>&1
import sys

import roslibpy

client = roslibpy.Ros(host="localhost", port=9090)
client.run(timeout=10)
try:
    service = roslibpy.Service(client, "/rosapi/nodes", "rosapi_msgs/Nodes")
    service.call(roslibpy.ServiceRequest(), timeout=15)
finally:
    client.terminate()
PY
        then
            echo -e "${GREEN}OK:${NC} rosapi answering again after ${waited}s"
            return 0
        fi
    done
    echo -e "${RED}FAILED:${NC} rosapi still not answering after restarting ${container}" >&2
    return 1
}

# A venv that pip resolved without one of these turns into a collection ERROR in
# the middle of a long run: the traceback names a test module, not the missing
# package (measured on the robot, where 'cv2' was absent and the failure read like
# a broken test). Name the package here instead, before the run starts.
check_test_dependencies() {
    local missing
    missing="$("${VENV_DIR}/bin/python" - <<'PY' 2>&1
import importlib
required = ["pytest", "marshmallow", "playwright", "cv2", "yaml", "requests"]
missing = [name for name in required if importlib.util.find_spec(name) is None]
print(" ".join(missing))
PY
)"
    if [[ -n "${missing}" ]]; then
        echo -e "${RED}FAILED:${NC} missing test dependencies: ${missing}" >&2
        echo "Rebuild the venv: rm -rf ${VENV_DIR} && ./run_all_tests.sh" >&2
        return 1
    fi
    echo -e "${GREEN}OK:${NC} test dependencies present"
    return 0
}

# Headless Chromium plus the robot stack can exhaust an 8 GB Raspberry Pi and let the
# kernel OOM-killer terminate PipeWire or a test browser mid-run, turning RAM exhaustion
# into random UI failures (PR-2179). Refuse to start the live browser suites when free
# headroom is already below the threshold and name the remedy explicitly.
check_memory_headroom() {
    local min_mb="${PIB_MIN_AVAILABLE_MEM_MB:-1500}"
    local meminfo="${PIB_MEMINFO_FILE:-/proc/meminfo}"

    if [[ ! "${min_mb}" =~ ^[0-9]+$ ]]; then
        echo -e "${RED}FAILED:${NC} PIB_MIN_AVAILABLE_MEM_MB must be a non-negative integer (got '${min_mb}')" >&2
        return 1
    fi
    if [[ "${min_mb}" -eq 0 ]]; then
        echo -e "${YELLOW}WARN:${NC} memory preflight disabled (PIB_MIN_AVAILABLE_MEM_MB=0)"
        return 0
    fi
    if [[ ! -r "${meminfo}" ]]; then
        echo -e "${YELLOW}WARN:${NC} ${meminfo} not readable — skipping memory preflight"
        return 0
    fi

    local avail_kb swap_total_kb swap_free_kb avail_mb swap_used_mb swap_total_mb
    avail_kb="$(awk '/^MemAvailable:/ {print $2; exit}' "${meminfo}")"
    if [[ -z "${avail_kb}" ]]; then
        echo -e "${YELLOW}WARN:${NC} MemAvailable missing in ${meminfo} — skipping memory preflight"
        return 0
    fi
    swap_total_kb="$(awk '/^SwapTotal:/ {print $2; exit}' "${meminfo}")"
    swap_free_kb="$(awk '/^SwapFree:/ {print $2; exit}' "${meminfo}")"
    avail_mb=$(( avail_kb / 1024 ))
    swap_total_mb=$(( ${swap_total_kb:-0} / 1024 ))
    swap_used_mb=$(( (${swap_total_kb:-0} - ${swap_free_kb:-0}) / 1024 ))

    if (( avail_mb < min_mb )); then
        echo -e "${RED}FAILED:${NC} insufficient memory for live E2E suites: MemAvailable=${avail_mb} MiB < required ${min_mb} MiB (swap used ${swap_used_mb}/${swap_total_mb} MiB)." >&2
        echo "Running headless Chromium alongside the robot stack risks an OOM kill (PipeWire / browser)." >&2
        echo "Run live E2E from another host with PIB_ROBOT_URL=http://<robot-ip>, free memory, or override PIB_MIN_AVAILABLE_MEM_MB." >&2
        return 1
    fi
    echo -e "${GREEN}OK:${NC} memory headroom ${avail_mb} MiB available (minimum ${min_mb} MiB; swap used ${swap_used_mb}/${swap_total_mb} MiB)"
    return 0
}

run_pytest_integration() {
    cd "${REPO_ROOT}"
    rm -rf /tmp/pytest-of-* /tmp/pytest-* 2>/dev/null || true
    # Live pytest modules read PIB_ROBOT_URL. Do not default it to localhost:
    # an unset address has to fail those modules instead of dialing the wrong host.
    local log
    log="$(mktemp)"
    # --continue-on-collection-errors: one unimportable module must never cancel the whole
    # stage. The modules that could not be collected are listed again after the run.
    PYTHONPATH="${REPO_ROOT}:${REPO_ROOT}/pib_api/flask:${REPO_ROOT}/pib_hermes_config:${REPO_ROOT}/pib_mcp_server:${REPO_ROOT}/public_api_client" \
        pytest "${SCRIPT_DIR}" -q \
        --ignore="${SCRIPT_DIR}/blockly_generator" \
        --continue-on-collection-errors \
        -m "not docker" 2>&1 | tee "${log}"
    local status=${PIPESTATUS[0]}
    local collect_errors
    # A collection error is reported as "ERROR <file>.py[ - reason]"; per-test errors carry a
    # "::" node id and captured log records have padding after ERROR, so both are excluded.
    collect_errors="$(grep -E '^ERROR [^[:space:]]+\.py([[:space:]]|$)' "${log}" || true)"
    if [[ -n "${collect_errors}" ]]; then
        echo ""
        echo -e "${YELLOW}Modules that failed to collect:${NC}"
        echo "${collect_errors}"
    fi
    rm -f "${log}"
    return "${status}"
}

run_pytest_docker() {
    cd "${REPO_ROOT}"
    export RUN_DOCKER_TESTS=1
    pytest "${SCRIPT_DIR}/infrastructure/test_docker_deployment.py" -m docker -q
}

run_jest() {
    cd "${SCRIPT_DIR}/blockly_generator"
    # Dependencies are locked in package-lock.json. When node_modules is present
    # and jest actually starts, use that tree as-is (fast path). Install with
    # npm ci when it is missing or broken, so a half-removed or stale tree
    # reinstalls itself instead of failing the run. Jest is started via
    # `node .../jest.js` so no executable bit on node_modules/.bin is required.
    local jest_cmd='set -e
if [[ ! -d node_modules ]] || ! node node_modules/jest/bin/jest.js --version >/dev/null 2>&1; then npm ci; fi
node node_modules/jest/bin/jest.js --config jest.config.js'
    if command -v docker >/dev/null 2>&1; then
        docker run --rm \
            -v "${REPO_ROOT}:/work" \
            -w "/work/tests/blockly_generator" \
            --user "$(id -u):$(id -g)" \
            -e HOME=/tmp \
            -e npm_config_cache=/tmp/.npm \
            node:18-bookworm \
            bash -lc "${jest_cmd}"
        return $?
    fi
    if command -v node >/dev/null 2>&1; then
        bash -c "${jest_cmd}"
        return $?
    fi
    echo "Neither docker nor node found — cannot run Jest" >&2
    return 1
}

run_robot_e2e() {
    cd "${REPO_ROOT}"
    export ROS2_TEST_MOCK=true
    mkdir -p "${RESULTS_DIR}"
    local suites=(
        "${SCRIPT_DIR}/e2e/system_e2e.robot"
        "${SCRIPT_DIR}/e2e/safety_scenarios.robot"
        "${SCRIPT_DIR}/e2e/infrastructure_recovery.robot"
    )
    if [[ ${SKIP_DOCKER} -eq 0 ]]; then
        export RUN_DOCKER_TESTS=1
    fi
    robot --outputdir "${RESULTS_DIR}" "${suites[@]}"
}

run_robot_frontend() {
    cd "${REPO_ROOT}"
    # `import Browser` succeeds even when the Node.js wrapper dependencies are
    # missing, so check for the actual node_modules directory instead.
    local browser_wrapper
    browser_wrapper="$(python -c 'import os, Browser; print(os.path.join(os.path.dirname(Browser.__file__), "wrapper", "node_modules"))' 2>/dev/null)"
    if [[ -z "${browser_wrapper}" ]] || [[ ! -d "${browser_wrapper}" ]]; then
        echo "Installing Browser library node dependencies ..."
        # --skip-browsers: do not download Playwright's bundled Chromium (the
        # download is unsupported on Raspberry Pi / arm64). The tests use the
        # system Chromium via the BROWSER_EXECUTABLE variable in
        # tests/resources/frontend_keywords.robot instead.
        rfbrowser init --skip-browsers || rfbrowser init
    fi
    mkdir -p "${RESULTS_DIR}"
    robot --outputdir "${RESULTS_DIR}" "${SCRIPT_DIR}/frontend/"
}

main() {
    echo "Repo:    ${REPO_ROOT}"
    echo "Results: ${RESULTS_DIR}"
    cd "${SCRIPT_DIR}"

    ensure_venv
    run_step "Test dependencies" check_test_dependencies
    check_flask
    if [[ -n "${PIB_ROBOT_URL:-}" || ${INCLUDE_FRONTEND} -eq 1 ]]; then
        section "Memory preflight"
        if ! check_memory_headroom; then
            echo -e "${RED}FAILED:${NC} Memory preflight — aborting before live E2E suites to avoid an OOM kill." >&2
            exit 1
        fi
    fi
    # Only meaningful where the live suites run: they read the robot over rosbridge.
    if [[ ${SKIP_ROBOT} -eq 0 && -n "${PIB_ROBOT_URL:-}" ]]; then
        run_step "ROS bridge preflight" check_ros_bridge
    fi

    run_step "Pytest (integration + compose)" run_pytest_integration

    if [[ ${SKIP_DOCKER} -eq 0 ]]; then
        if command -v docker >/dev/null 2>&1; then
            run_step "Pytest (live Docker)" run_pytest_docker
        else
            echo -e "${YELLOW}SKIP:${NC} live Docker tests (docker not installed)"
        fi
    else
        echo -e "${YELLOW}SKIP:${NC} live Docker tests (--skip-docker)"
    fi

    if [[ ${SKIP_JEST} -eq 0 ]]; then
        run_step "Jest (Blockly generators)" run_jest
    else
        echo -e "${YELLOW}SKIP:${NC} Jest (--skip-jest)"
    fi

    if [[ ${SKIP_ROBOT} -eq 0 ]]; then
        run_step "Robot (E2E + infrastructure)" run_robot_e2e
    else
        echo -e "${YELLOW}SKIP:${NC} Robot (--skip-robot)"
    fi

    if [[ ${INCLUDE_FRONTEND} -eq 1 ]]; then
        run_step "Robot (frontend / Cerebra)" run_robot_frontend
    fi

    section "Summary"
    if [[ ${failures} -eq 0 ]]; then
        echo -e "${GREEN}All test steps passed.${NC}"
        exit 0
    fi
    echo -e "${RED}${failures} test step(s) failed.${NC}" >&2
    exit 1
}

main "$@"
