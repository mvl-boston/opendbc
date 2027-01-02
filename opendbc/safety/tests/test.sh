#!/usr/bin/env bash
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null && pwd)"
cd $DIR

source ../../../setup.sh

# Fork Actions loads opendbc from openpilot's opendbc_repo; gcov paths must match this checkout.
REPO_ROOT="$(cd "$DIR/../../.." && pwd)"
if [ "${OPENPILOT_PARENT_TESTS:-}" = "1" ]; then
  uv pip install -e "$REPO_ROOT"
  # openpilot's PYTHONPATH points at its opendbc overlay; prefer this checkout so
  # gcc -I and gcov paths match gcovr -r "$DIR/..".
  export PYTHONPATH="$REPO_ROOT"
fi

# TODO: get UBSan and coverage without running the tests twice.
# Run UBSan separately so its checks do not count as coverage branches.
SAFETY_COVERAGE=0 python -m unittest discover -s .

# reset coverage data, including metadata from previous builds
rm -f ./libsafety/*.gcda ./libsafety/*.gcno ./libsafety/_coverage_*

# run safety tests and generate coverage data
SAFETY_COVERAGE=1 python -m unittest discover -s .

# NOTE: we accept that these tools will have slight differences,
# and in return, we get to use the stock toolchain instead of
# installing LLVM on all users' machines
if [ "$(uname)" = "Darwin" ]; then
  GCOV_EXEC="xcrun llvm-cov gcov"
else
  GCOV_EXEC="gcov"
fi

# generate and open report
if [ "${1:-}" == "--report" ]; then
  mkdir -p coverage-out
  gcovr -r "$DIR/.." --object-directory="$DIR/libsafety" --gcov-executable "$GCOV_EXEC" --html-nested coverage-out/index.html
  sensible-browser coverage-out/index.html
fi

# test coverage (libsafety .gcda lives under tests/libsafety/)
GCOV="gcovr -r \"$DIR/..\" --object-directory=\"$DIR/libsafety\" --gcov-executable \"$GCOV_EXEC\" -d --fail-under-line=100 --fail-under-branch=100 --txt-metric branch -e ^libsafety"
if ! GCOV_OUTPUT="$(eval $GCOV)"; then
  echo -e "FAILED:\n$GCOV_OUTPUT"
  exit 1
else
  echo "SUCCESS: All checked files have 100% line and branch coverage!"
fi
