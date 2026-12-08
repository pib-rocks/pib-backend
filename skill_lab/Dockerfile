# pib Skill Lab service: Claude planning, the MuJoCo twin, training and the job queue.
# Built from the repository root: docker compose build skill-lab
FROM python:3.12-slim

ENV PIP_ROOT_USER_ACTION=ignore \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PIP_NO_CACHE_DIR=1 \
    PYTHONUNBUFFERED=1

RUN apt-get update && apt-get install --no-install-recommends -y libgomp1 && rm -rf /var/lib/apt/lists/*

WORKDIR /app/skill_lab
COPY ./skill_lab/requirements.txt ./requirements.txt
RUN pip install -r requirements.txt \
    && pip install torch --index-url https://download.pytorch.org/whl/cpu

# The key store client (the Claude key comes from Cerebra's System > Keys)
COPY ./pib_api/client /tmp/pib_api_client
RUN pip install --no-deps /tmp/pib_api_client && rm -rf /tmp/pib_api_client

COPY ./skill_lab /app/skill_lab
# the guided object scan, shared with the ROS node (ros_packages/object_scan)
COPY ./ros_packages/object_scan/object_scan /app/object_scan_pkg/object_scan
ENV PYTHONPATH=/app/skill_lab:/app/object_scan_pkg

EXPOSE 8090
HEALTHCHECK --interval=30s --timeout=5s --start-period=40s CMD python -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8090/health', timeout=4)"
CMD ["python", "-m", "skill_lab"]
