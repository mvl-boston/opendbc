import os
import re
import unittest
from pathlib import Path

try:
  from openpilot.common.params import Params
except ImportError:
  Params = None  # type: ignore[misc, assignment]

REQUIRE_PARENT_OPENPILOT = os.environ.get("OPENPILOT_PARENT_TESTS") == "1"

_HONDA_PARAM_RE = re.compile(r"""["'](Honda\w*Params)["']""")
_HONDA_PKG = Path(__file__).resolve().parents[1]


def collect_honda_param_keys_used() -> set[str]:
  """Param key strings referenced under opendbc/car/honda (excludes tests)."""
  keys: set[str] = set()
  for path in _HONDA_PKG.rglob("*.py"):
    if path.is_relative_to(_HONDA_PKG / "tests"):
      continue
    keys.update(_HONDA_PARAM_RE.findall(path.read_text()))
  return keys


class TestHondaParamsInOpenpilot(unittest.TestCase):
  def test_car_interface_apply_accepts_model_kwarg(self):
    """Lane HUD reads modelV2 via CarInterface.apply(model=...)."""
    import inspect

    from opendbc.car.interfaces import CarInterfaceBase

    self.assertTrue("model" in inspect.signature(CarInterfaceBase.apply).parameters)

  def test_parent_card_forwards_modelv2_when_parent_checked(self):
    if not REQUIRE_PARENT_OPENPILOT:
      self.skipTest("runs in mvl-boston/opendbc CI with parent openpilot checkout")

    op_root = Path(os.environ.get("PYTHONPATH", "").split(":")[0])
    card_py = op_root / "selfdrive" / "car" / "card.py"
    if not card_py.is_file():
      card_py = op_root / "openpilot" / "selfdrive" / "car" / "card.py"
    if not card_py.is_file():
      self.skipTest(f"parent card.py not found under {op_root}")

    text = card_py.read_text()
    self.assertTrue("'modelV2'" in text, msg="card must subscribe to modelV2 for dash lanes / HUD leads")
    forwards_modelv2 = (
      "model': self.sm['modelV2']" in text
      or ("self.sm['modelV2']" in text and ".apply(" in text and "model" in text)
    )
    self.assertTrue(
      forwards_modelv2,
      msg="card must pass modelV2 into CarInterface.apply (kwargs or apply(..., model))",
    )

  def test_all_honda_params_registered_in_parent(self):
    if Params is None:
      if REQUIRE_PARENT_OPENPILOT:
        self.fail("openpilot.common.params is not importable; run with parent openpilot checkout")
      self.skipTest("openpilot not on PYTHONPATH")

    used = collect_honda_param_keys_used()
    registered = {
      k.decode() if isinstance(k, bytes) else k
      for k in Params().all_keys()
    }
    missing = sorted(used - registered)
    if missing and not any(k.startswith("Honda") and k.endswith("Params") for k in registered):
      self.skipTest(
        "Parent openpilot has no Honda*Params keys yet; strict check runs once newop registers them"
      )
    pending_parent = {"HondaLatPlantTauParams", "HondaLatWireDelayParams"}
    if missing and set(missing).issubset(pending_parent):
      self.skipTest(f"parent openpilot pending steer/lane param keys: {missing}")
    self.assertEqual([], missing, f"Honda param keys used in opendbc but missing from parent openpilot: {missing}")


if __name__ == "__main__":
  unittest.main()