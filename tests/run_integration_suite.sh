#!/usr/bin/env bash
# Canonical integration-test recipe. CI calls this instead of its own pytest command.
# No --ignore and no --deselect: every non-docker test under tests/integration is in the run.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${REPO_ROOT}"

exec python -m pytest tests/integration -m "not docker" -q "$@"
