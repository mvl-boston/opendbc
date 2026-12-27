import unittest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.honda.values import CAR
from opendbc.car.interfaces import get_torque_params

try:
  from opendbc.car.honda.interface import CarInterface
except ModuleNotFoundError:
  CarInterface = None


class TestHondaTorqueFleetLateral(unittest.TestCase):
  def test_torque_data_covers_all_honda_platforms(self):
    params = get_torque_params()
    for car in CAR:
      self.assertTrue(car in params, msg=f"missing torque_data seed for {car}")


@unittest.skipIf(CarInterface is None, "requires openpilot checkout (see .github/workflows/tests.yml)")
class TestHondaTorqueFleetInterface(unittest.TestCase):
  def _params(self, candidate):
    assert CarInterface is not None  # class skipIf when capnp missing
    return CarInterface.get_params(candidate, gen_empty_fingerprint(), [], False, False, False)

  def test_every_honda_uses_torque_lateral(self):
    for car in CAR:
      cp = self._params(car)
      self.assertEqual(cp.lateralTuning.which(), "torque", msg=car)
      self.assertGreater(cp.lateralTuning.torque.latAccelFactor, 0.0, msg=car)

  def test_fleet_steer_delay_stock_seed(self):
    """lagd refines delay; no per-car hardcodes in interface."""
    for car in (CAR.ACURA_MDX_3G, CAR.HONDA_ACCORD_9G, CAR.ACURA_RLX_PRE_MMR, CAR.HONDA_CIVIC_2022):
      cp = self._params(car)
      self.assertAlmostEqual(cp.steerActuatorDelay, 0.15, msg=car)


if __name__ == "__main__":
  unittest.main()
