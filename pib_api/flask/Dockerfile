# 3.12 matches the unit-test job and matches the ROS images (ros:jazzy ships 3.12),
# so the API side speaks one Python version. hermes-agent (below) refuses 3.10.
FROM python:3.12-slim

WORKDIR /app

# pip runs as root in an image build; silence the warning it prints for every install.
ENV PIP_ROOT_USER_ACTION=ignore \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PIP_NO_CACHE_DIR=1

ARG APP_VERSION
ARG PIB_SDK_VERSION=0.11.0
# Compose/build-arg supplies the release tag; empty ARG (plain docker build) falls back to dev.
# PIB_SDK_VERSION mirrors repo-root pib_sdk_version.txt for GET /api/version visibility.
RUN printf '%s\n' "${APP_VERSION:-dev}" > /etc/pib_version \
    && printf '%s\n' "${PIB_SDK_VERSION}" > /etc/pib_required_pib_sdk_version

# Pinocchio (pib-sdk's kinematics backend) links against the GNU OpenMP runtime, which the slim
# base image does not carry. Without it the solver fails at import time, not at build time.
RUN apt-get update \
    && apt-get install -y --no-install-recommends libgomp1 \
    && rm -rf /var/lib/apt/lists/*

# The pinned third-party set first, in one resolve.
COPY ./pib_api/flask/requirements.txt /app
# pib-sdk carries the inverse solver the kinematics endpoint wraps; pinned to the same version as
# the ROS side. Same resolve as the rest of the third-party set - the `pin` wheel vendors
# pinocchio, only libgomp1 above has to come from the base image.
RUN pip install -r requirements.txt "pib-sdk==${PIB_SDK_VERSION}"

# hermes_constants and hermes_cli are import-safe (stdlib only). --no-deps
# keeps this from re-resolving Flask's pinned set; hermes-agent pins a newer
# requests than this image. The voice image installs the same version with
# its own dependency set.
RUN pip install --no-deps hermes-agent==0.19.0

# In-repo packages without dependencies; --no-deps keeps pip from re-resolving the environment.
COPY ./pib_blockly/pib_blockly_client /tmp/pib_blockly_client
# Shared with the voice assistant so both resolve the same Hermes profiles dir.
COPY ./pib_hermes_config /tmp/pib_hermes_config
COPY ./pib_capability /tmp/pib_capability
COPY ./pib_joint_curve /tmp/pib_joint_curve
RUN pip install --no-deps /tmp/pib_blockly_client /tmp/pib_hermes_config /tmp/pib_capability /tmp/pib_joint_curve

COPY ./pib_api/flask/ .

RUN flask --app run db upgrade
RUN flask --app run seed_db

CMD ["gunicorn", "--workers", "1", "--threads", "8", "--bind", "0.0.0.0:5000", "--timeout", "600", "run:app"]
