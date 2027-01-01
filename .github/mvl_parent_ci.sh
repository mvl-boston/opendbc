#!/usr/bin/env bash
# Paired mvl-boston/openpilot ref for GitHub Actions (sourced from setup.sh).
set -euo pipefail

MVL_CI_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null && pwd)"
# shellcheck disable=SC1091
source "$MVL_CI_DIR/mvl_parent_ci.env"
[ -n "${MVL_PARENT_CI_DONE:-}" ] && return 0
export MVL_PARENT_CI_DONE=1

workspace=$GITHUB_WORKSPACE
op="${RUNNER_TEMP:-/tmp}/mvl_openpilot_parent"
rm -rf "$op"
git clone -b "$PARENT_MVL_BRANCH" --recurse-submodules https://github.com/mvl-boston/openpilot.git "$op"
# Use the PR checkout as opendbc_repo so safety gcov data and gcovr share one tree.
rm -rf "$op/opendbc_repo"
ln -sfn "$workspace" "$op/opendbc_repo"

# GHA ubuntu images often ship a Microsoft apt source that 403s and breaks apt-get update.
mvl_ci_prepare_apt() {
  [ "$(uname -s)" = Linux ] || return 0
  command -v sudo >/dev/null 2>&1 || return 0
  sudo rm -f /etc/apt/sources.list.d/microsoft-prod.list \
    /etc/apt/sources.list.d/microsoft.list \
    /etc/apt/sources.list.d/packages-microsoft-prod.list 2>/dev/null || true
}

(
  cd "$op"
  mvl_ci_prepare_apt
  ./tools/op.sh setup
  # shellcheck disable=SC1091
  source .venv/bin/activate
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
if [ -n "${GITHUB_ENV:-}" ]; then
  printf 'UV_PROJECT_ENVIRONMENT=%s\nPYTHONPATH=%s\nOPENPILOT_PARENT_TESTS=1\n' "$op/.venv" "$op" >>"$GITHUB_ENV"
  printf 'PARENT_MVL_BRANCH=%s\nCAR_DIFF_REFS_REF=%s\nGIT_REF=origin/%s\n' \
    "$PARENT_MVL_BRANCH" "$CAR_DIFF_REFS_REF" "$PARENT_MVL_BRANCH" >>"$GITHUB_ENV"
fi
