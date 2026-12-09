import unittest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.honda.values import CAR
from opendbc.car.interfaces import get_torque_params

try:
  from opendbc.car.honda.interface import CarInterface
except ModuleNotFoundError:
  CarInterface = None

# Fleet-tested Hondas that must use torque lateral + torque_data seeds (HondaLateralModel path).
TORQUE_LATERAL_FLEET = (
  CAR.HONDA_PRELUDE_6G,
  CAR.HONDA_ACCORD_11G,
  CAR.ACURA_RDX_3G,
  CAR.HONDA_PILOT,
  CAR.HONDA_PILOT_4G,
  CAR.ACURA_TLX_2G_MMR,
  CAR.HONDA_ODYSSEY_5G_MMR,
  CAR.ACURA_ADX,
  CAR.ACURA_MDX_4G,
  CAR.HONDA_PASSPORT_4G,
  CAR.HONDA_PILOT_4G_MMR,
  CAR.ACURA_MDX_3G,
  CAR.HONDA_CIVIC_2022,
  CAR.ACURA_INTEGRA,
  CAR.HONDA_CRV_6G,
  CAR.ACURA_MDX_4G_MMR,
  CAR.ACURA_RDX_3G_MMR,
  CAR.HONDA_FIT_4G,
)

# Custom steer / bridge platforms stay on PID until explicitly migrated.
PID_LATERAL_FLEET = (
  CAR.HONDA_ACCORD_9G,
  CAR.ACURA_TLX_1G,
  CAR.ACURA_RLX_HYBRID,
)


class TestHondaTorqueFleetLateral(unittest.TestCase):
  def test_torque_data_covers_fleet(self):
    params = get_torque_params()
    for car in TORQUE_LATERAL_FLEET:
      self.assertIn(car, params, msg=f"missing torque_data seed for {car}")

@unittest.skipIf(CarInterface is None, "requires openpilot checkout (see .github/workflows/tests.yml)")
class TestHondaTorqueFleetInterface(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    from opendbc.car.fingerprints import FW_VERSIONS, _FINGERPRINTS
    cls.fw = FW_VERSIONS
    cls.fingerprints = _FINGERPRINTS

  def _params(self, candidate):
    fingerprint = self.fingerprints[candidate][0]
    return CarInterface.get_params(candidate, fingerprint, self.fw.get(candidate, []), False, False, False)

  def test_fleet_uses_torque_lateral(self):
    for car in TORQUE_LATERAL_FLEET:
      cp = self._params(car)
      self.assertEqual(cp.lateralTuning.which(), "torque", msg=car)
      self.assertGreater(cp.lateralTuning.torque.latAccelFactor, 0.0, msg=car)

  def test_fleet_default_steer_delay_seed(self):
    # Same day-one delay seed as the generic torque Hondas (lagd refines LiveDelay when it calibrates).
    for car in (CAR.ACURA_MDX_3G, CAR.HONDA_CIVIC_2022, CAR.ACURA_INTEGRA):
      cp = self._params(car)
      self.assertAlmostEqual(cp.steerActuatorDelay, 0.15, msg=car)

  def test_custom_steer_platforms_remain_pid(self):
    for car in PID_LATERAL_FLEET:
      cp = self._params(car)
      self.assertEqual(cp.lateralTuning.which(), "pid", msg=car)


if __name__ == "__main__":
  unittest.main()