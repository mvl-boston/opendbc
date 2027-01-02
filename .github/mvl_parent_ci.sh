#!/usr/bin/env bash
# Paired mvl-boston/openpilot ref for GitHub Actions (sourced from setup.sh).
PARENT_MVL_BRANCH=000-mdx-pedaltest

set -euo pipefail
[ -n "${MVL_PARENT_CI_DONE:-}" ] && return 0
export MVL_PARENT_CI_DONE=1

workspace=$GITHUB_WORKSPACE
op="${RUNNER_TEMP:-/tmp}/mvl_openpilot_parent"
rm -rf "$op"
git clone -b "$PARENT_MVL_BRANCH" --recurse-submodules https://github.com/mvl-boston/openpilot.git "$op"

# GHA ubuntu images often ship a Microsoft apt source that 403s and breaks apt-get update.
mvl_ci_prepare_apt() {
  [ "$(uname -s)" = Linux ] || return 0
  command -v sudo >/dev/null 2>&1 || return 0
  sudo rm -f /etc/apt/sources.list.d/microsoft-prod.list \
    /etc/apt/sources.list.d/microsoft.list \
    /etc/apt/sources.list.d/packages-microsoft-prod.list 2>/dev/null || true
}

mvl_sync_opendbc_workspace() {
  # openpilot setup checks out the submodule at PARENT_MVL_BRANCH; overlay the PR tree
  # so imports, ty, and the editable install all see the same sources.
  rsync -a --delete "$workspace/" "$op/opendbc_repo/"
  if [ -d "$op/opendbc" ]; then
    rsync -a --delete "$workspace/opendbc/" "$op/opendbc/"
  fi
}

(
  cd "$op"
  mvl_ci_prepare_apt
  ./tools/op.sh setup
  # shellcheck disable=SC1091
  source .venv/bin/activate
  mvl_sync_opendbc_workspace
  uv pip install --reinstall -e opendbc_repo
  if command -v nproc >/dev/null 2>&1; then
    jobs=$(nproc)
  elif [ "$(uname -s)" = "Darwin" ]; then
    jobs=$(sysctl -n hw.ncpu)
  else
    jobs=4
  fi
  scons -j"$jobs" openpilot/common/ openpilot/cereal/ openpilot/selfdrive/pandad/ msgq_repo/ opendbc_repo
)
export UV_PROJECT_ENVIRONMENT=$op/.venv PYTHONPATH=$op OPENPILOT_PARENT_TESTS=1
ln -sfn "$op/.venv" "$workspace/.venv"
[ -n "${GITHUB_ENV:-}" ] && printf 'UV_PROJECT_ENVIRONMENT=%s\nPYTHONPATH=%s\nOPENPILOT_PARENT_TESTS=1\n' "$op/.venv" "$op" >>"$GITHUB_ENV"