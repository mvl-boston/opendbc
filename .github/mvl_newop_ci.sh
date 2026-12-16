#!/usr/bin/env bash
# Actions on mvl-boston/opendbc: build paired openpilot (PARENT_MVL_BRANCH) and overlay this checkout.
set -euo pipefail

if [ -n "${MVL_NEWOP_CI_DONE:-}" ]; then
  return 0 2>/dev/null || exit 0
fi
export MVL_NEWOP_CI_DONE=1

parent="${PARENT_MVL_BRANCH:-newop}"
ws="${GITHUB_WORKSPACE:?}"
odbc="${ws}"
targets="${SCONS_TARGETS:-openpilot/common/ openpilot/cereal/ openpilot/selfdrive/pandad/ msgq_repo/ opendbc_repo}"
op="${ws}/openpilot_parent"

if [ -d "$op/tools" ] && [ -d "$op/opendbc_repo" ]; then
  export MVL_OPEND_ROOT="$op"
else
  git clone --recurse-submodules -b "$parent" "https://github.com/mvl-boston/openpilot.git" "$op"
  rm -rf "$op/opendbc_repo"
  mkdir -p "$op/opendbc_repo"
  cp -a "$odbc/." "$op/opendbc_repo/"
  cd "$op"
  ./tools/op.sh setup
  # shellcheck disable=SC1091
  source .venv/bin/activate
  scons -j"$(python -c 'import os; print(os.cpu_count() or 1)')" ${targets}
  export MVL_OPEND_ROOT="$op"
fi

export UV_PROJECT_ENVIRONMENT="${MVL_OPEND_ROOT}/.venv"
export PYTHONPATH="${MVL_OPEND_ROOT}"
export OPENPILOT_PARENT_TESTS=1
ln -sfn "${UV_PROJECT_ENVIRONMENT}" "${ws}/.venv"

if [ -n "${GITHUB_ENV:-}" ]; then
  {
    echo "UV_PROJECT_ENVIRONMENT=${UV_PROJECT_ENVIRONMENT}"
    echo "PYTHONPATH=${PYTHONPATH}"
    echo "OPENPILOT_PARENT_TESTS=1"
  } >>"$GITHUB_ENV"
fi