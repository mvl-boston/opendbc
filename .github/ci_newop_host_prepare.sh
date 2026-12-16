#!/usr/bin/env bash
# Build mvl-boston/openpilot (PARENT_MVL_BRANCH) with this PR in opendbc_repo/.
set -euxo pipefail
cd "${GITHUB_WORKSPACE}"
./tools/op.sh setup
# shellcheck disable=SC1091
source .venv/bin/activate
scons -j"$(python -c 'import os; print(os.cpu_count() or 1)')" ${SCONS_TARGETS}
cd opendbc_repo
export UV_PROJECT_ENVIRONMENT="${GITHUB_WORKSPACE}/.venv"
uv sync --all-extras --inexact