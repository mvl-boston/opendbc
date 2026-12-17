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
    return CarInterface.get_params(candidate, gen_empty_fingerprint(), [], False, False, False)

  def test_every_honda_uses_torque_lateral(self):
    for car in CAR:
      cp = self._params(car)
      self.assertEqual(cp.lateralTuning.which(), "torque", msg=car)
      self.assertGreater(cp.lateralTuning.torque.latAccelFactor, 0.0, msg=car)

  def test_fleet_default_steer_delay_seed(self):
    for car in (CAR.ACURA_MDX_3G, CAR.HONDA_CIVIC_2022, CAR.ACURA_INTEGRA):
      cp = self._params(car)
      self.assertAlmostEqual(cp.steerActuatorDelay, 0.15, msg=car)

  def test_custom_steer_and_bridge_use_torque(self):
    for car in (CAR.HONDA_ACCORD_9G, CAR.ACURA_TLX_1G, CAR.ACURA_RLX_PRE_MMR):
      cp = self._params(car)
      self.assertEqual(cp.lateralTuning.which(), "torque", msg=car)
      self.assertAlmostEqual(cp.steerActuatorDelay, 0.3, msg=car)


if __name__ == "__main__":
  unittest.main()
