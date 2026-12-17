#!/usr/bin/env python3
"""Reorder nanobind includes before libstdc++ headers in msgq Python bindings.

GCC 15 on Ubuntu 24.04 defines _POSIX_C_SOURCE / _XOPEN_SOURCE via <cerrno> etc.
before Python.h (via nanobind), which trips -Werror macro redefinition when
building openpilot's msgq_repo in CI.
"""

from __future__ import annotations

import sys
from pathlib import Path


def patch_include_order(path: Path) -> bool:
  lines = path.read_text(encoding="utf-8").splitlines(keepends=True)
  include_end = 0
  for i, line in enumerate(lines):
    if line.startswith("#include"):
      include_end = i + 1
    elif include_end and line.strip():
      break

  block = lines[:include_end]
  rest = lines[include_end:]
  if not any("nanobind" in line for line in block):
    return False

  first_nb = next(i for i, line in enumerate(block) if "nanobind" in line)
  first_std = next(
    (i for i, line in enumerate(block) if line.startswith("#include <") and "nanobind" not in line),
    len(block),
  )
  if first_nb < first_std:
    return False

  nanobind_includes = [line for line in block if "nanobind" in line]
  std_includes = [
    line for line in block if line.startswith("#include <") and "nanobind" not in line
  ]
  local_includes = [line for line in block if line.startswith('#include "')]
  blanks = [line for line in block if line.strip() == ""]

  new_block = nanobind_includes + ["\n"] + std_includes
  if local_includes:
    new_block += ["\n"] + local_includes
  if blanks:
    new_block += ["\n"]
  path.write_text("".join(new_block + rest), encoding="utf-8")
  return True


def main() -> int:
  root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("msgq_repo")
  targets = [
    root / "msgq/ipc_py.cc",
    root / "msgq/visionipc/visionipc_py.cc",
  ]
  changed = 0
  for target in targets:
    if not target.is_file():
      print(f"skip missing {target}", file=sys.stderr)
      continue
    if patch_include_order(target):
      print(f"patched {target}")
      changed += 1
    else:
      print(f"unchanged {target}")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())