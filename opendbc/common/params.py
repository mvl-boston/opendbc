"""File-backed params storage compatible with openpilot.common.params usage in opendbc."""

from __future__ import annotations

import os
import re
from pathlib import Path

_KEY_RE = re.compile(r"^[A-Za-z0-9_]+$")


class UnknownKeyName(Exception):
  pass


def _params_dir(d: str) -> Path:
  if d:
    return Path(d)
  if root := os.environ.get("OPENPILOT_PARAMS_ROOT"):
    return Path(root)
  if comma := os.environ.get("COMMA_CACHE"):
    return Path(comma) / "params"
  return Path("/tmp/opendbc_params")


class Params:
  def __init__(self, d: str = ""):
    self.d = str(_params_dir(d))
    self._dir = Path(self.d)
    self._dir.mkdir(parents=True, exist_ok=True)

  def check_key(self, key: str) -> str:
    if not _KEY_RE.fullmatch(key):
      raise UnknownKeyName(key)
    return key

  def get_param_path(self, key: str = "") -> str:
    if key:
      self.check_key(key)
      return str(self._dir / key)
    return self.d

  def get(self, key: str, block: bool = False, return_default: bool = False):
    del block, return_default
    path = Path(self.get_param_path(key))
    try:
      data = path.read_text().strip()
    except FileNotFoundError:
      return None
    if not data:
      return None
    try:
      return float(data)
    except ValueError:
      return data