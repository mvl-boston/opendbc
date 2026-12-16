#!/bin/bash
set -e

BASEDIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null && pwd)"

if [ "${GITHUB_REPOSITORY:-}" = "mvl-boston/opendbc" ] && [ -n "${GITHUB_ACTIONS:-}" ]; then
  # shellcheck disable=SC1091
  source "$BASEDIR/.github/mvl_parent_ci.sh"
fi

# TODO: why doesn't uv do this?
export PYTHONPATH="${PYTHONPATH:-$BASEDIR}"

# *** dependencies install ***
if ! command -v uv &>/dev/null; then
  echo "'uv' is not installed. Installing 'uv'..."
  curl -LsSf https://astral.sh/uv/install.sh | sh

  # must source this after install on some platforms
  if [ -f $HOME/.local/bin/env ]; then
    source $HOME/.local/bin/env
  fi
fi

export UV_PROJECT_ENVIRONMENT="$BASEDIR/.venv"
uv sync --all-extras --all-groups --inexact
source "$PYTHONPATH/.venv/bin/activate"
