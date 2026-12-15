# Test-only image for the device-free unit suite (PR-2407).
#
# Deliberately separate from pib_api/flask/Dockerfile: that one is the shipped
# production image and must stay slim, so pytest, the camera wheels and the test
# pins live here instead. Everything below mirrors the `unit` job in
# .github/workflows/tests.yml, so CI and the robot run one recipe
# (tests/run_unit_suite.sh) against one environment - no host Python, no venv.
#
# Build from the repository root:
#   docker build -f tests/Dockerfile -t pib-backend-tests:local .
# Run:
#   docker compose -f docker-compose.test.yml run --rm unit
FROM python:3.12-slim

ENV PIP_ROOT_USER_ACTION=ignore \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PIP_NO_CACHE_DIR=1 \
    PYTHONPATH=/src \
    PYTHONDONTWRITEBYTECODE=1

# libgomp1: pinocchio - pib-sdk's kinematics backend - links the GNU OpenMP
# runtime. Without it importing pib_sdk fails at test time, not at build time.
# curl + ca-certificates: fetch the OAK model release asset below.
# git: tests/unit/test_revision_service.py, test_setup_step_log.py and
# test_update_releases.py run `git init`/`git tag` against real temporary repos;
# without the binary eight tests die with FileNotFoundError: 'git'.
# procps: setup/display_web_runner.sh reads `ps -o s= -p` to prove the stub
# browser is running. Without it the runner treats a live browser as dead and
# the idempotent-open scenario fails on a container artefact, not a bug.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        libgomp1 curl ca-certificates git procps \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src

# The third-party set first, in the same files and the same order as the CI unit
# job, so source edits do not invalidate the pip layer.
# - pib_api/flask/requirements.txt: tests/unit/conftest.py imports the Flask app
#   at collection time.
# - tests/requirements-unit.txt: setuptools (test_hand_tracking.py runs setup.py
#   install), tinkerforge, httpx.
# - the explicit pins below are the ones the job adds on top (numpy is imported
#   by the device-free camera tests, mcp/websocket-client by pib_mcp_server).
# - tests/requirements-camera.txt: depthai, depthai-nodes and opencv are imported
#   at module level by tests/unit/test_camera_*.py, so a missing wheel has to
#   fail collection rather than silently skip.
# - pib-sdk: the kinematics tests solve for real. Same pin as the ROS side,
#   read from pib_sdk_version.txt so the image cannot drift.
COPY pib_api/flask/requirements.txt /tmp/req/flask-app.txt
COPY tests/requirements-unit.txt tests/requirements-camera.txt /tmp/req/
COPY pib_sdk_version.txt /tmp/req/pib_sdk_version.txt
RUN pip install -r /tmp/req/flask-app.txt \
    && pip install -r /tmp/req/requirements-unit.txt \
    && pip install pytest==8.3.4 "numpy>=1.26,<3" mcp==2.3.0 websocket-client==1.9.2 pyyaml \
    && pip install -r /tmp/req/requirements-camera.txt \
    && pip install "pib-sdk==$(cat /tmp/req/pib_sdk_version.txt)"

# Compiled OAK blobs are not in git; they are the models-2026-09-15 release
# asset. Tag, name and sha256 are the defaults in setup/setup-pib.sh
# (PIB_MODEL_ASSET_*_DEFAULT) and in the CI unit job.
#
# models/manifest.yaml is copied first and excluded from the extraction on
# purpose: the archive is a snapshot of the store and carries its own, older
# manifest, while the branch's manifest is the checksum source of truth the
# camera tests assert against.
#
# Both failure modes name the asset instead of leaving a cryptic collection
# error behind. Override with --build-arg PIB_MODEL_ASSET_URL=<mirror>.
ARG PIB_MODEL_ASSET_TAG=model-registry-2026-09-15
ARG PIB_MODEL_ASSET_NAME=models-2026-09-15.tar.gz
ARG PIB_MODEL_ASSET_URL=https://github.com/pib-rocks/pib-backend/releases/download/model-registry-2026-09-15/models-2026-09-15.tar.gz
ARG PIB_MODEL_ASSET_SHA256=07357ec99e0b91014285aad2e6a03fcd1e6ca95fd7ed686670f7ab73c1f3ff02
COPY models/ /src/models/
RUN set -euo pipefail; \
    archive="$(mktemp)"; \
    if ! curl -fsSL -o "${archive}" "${PIB_MODEL_ASSET_URL}"; then \
        echo "ERROR: cannot download the OAK model asset ${PIB_MODEL_ASSET_NAME}" >&2; \
        echo "ERROR: tag ${PIB_MODEL_ASSET_TAG}, url ${PIB_MODEL_ASSET_URL}" >&2; \
        echo "ERROR: tests/unit/test_imitation_archives.py and test_task_archives.py read models/<model_id>/<model_id>.blob." >&2; \
        echo "ERROR: rebuild with --build-arg PIB_MODEL_ASSET_URL=<reachable mirror>." >&2; \
        exit 1; \
    fi; \
    if ! echo "${PIB_MODEL_ASSET_SHA256}  ${archive}" | sha256sum -c -; then \
        echo "ERROR: ${PIB_MODEL_ASSET_NAME} failed its pinned sha256 check (${PIB_MODEL_ASSET_SHA256})." >&2; \
        echo "ERROR: refusing to bake an unverified model asset into the test image." >&2; \
        exit 1; \
    fi; \
    tar -xzf "${archive}" -C /src/models --exclude=manifest.yaml; \
    rm -f "${archive}"

# The rest of the tree the suite reads: tests/, ros_packages/, pib_api/, setup/,
# docs/, docker-compose.yaml. Never the host's data directory.
COPY . /src/

# Run as a normal user, not root. CI's runner is not root either, and one unit
# test proves it: tests/unit/test_display_startup.py skips
# test_a_socket_the_user_may_not_open_is_unusable under `geteuid() == 0`, because
# root ignores the 0o000 socket mode it sets up. That skip is outside the
# allowlist in tests/unit/conftest.py, so a root run fails the session even when
# every test passes. /src is owned by the user so a test that writes into the
# tree (never into host data) still works.
RUN useradd --create-home --uid 1000 --shell /bin/bash pibtest \
    && chown -R pibtest:pibtest /src
ENV HOME=/home/pibtest
USER pibtest

# ENTRYPOINT, not just CMD: `docker run pib-backend-tests:local -k camera` and
# `docker compose run unit -q` forward their args to the canonical recipe, which
# appends them to its pytest invocation.
ENTRYPOINT ["bash", "tests/run_unit_suite.sh"]
