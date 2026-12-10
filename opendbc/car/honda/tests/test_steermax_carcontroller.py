import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

from opendbc.car.honda.carcontroller import CarController
from opendbc.car.honda.values import CAR, CarControllerParams


class TestSteermaxCarController(unittest.TestCase):
  def _make_controller(self, fingerprint=CAR.HONDA_PILOT_4G_MMR):
    CP = MagicMock()
    CP.carFingerprint = fingerprint
    CP.minEnableSpeed = 0.0
    CP.minSteerSpeed = 0.0
    CP.openpilotLongitudinalControl = True
    params = CarControllerParams(CP)
    ctrl = CarController.__new__(CarController)
    ctrl.CP = CP
    ctrl.params = params
    ctrl.frame = 5000
    ctrl.steer_stage = 0
    ctrl.new_torque_percent = 0.0
    ctrl.last_time_frame = 0
    ctrl.test_on = True
    ctrl.steerstatus_counter = 10
    ctrl.last_torque = 0.0
    return ctrl

  def test_steermax_ceiling_uses_lookup_v(self):
    ctrl = self._make_controller()
    expected = ctrl.params.STEER_LOOKUP_V[-1]
    # Avoid stage-3 frame timer firing in this isolated call (frame >> last_time_frame).
    ctrl.last_time_frame = ctrl.frame
    apply_torque, limited = ctrl._steermax_apply_torque(True)
    self.assertAlmostEqual(ctrl.new_torque_percent, 0.98, places=2)
    self.assertEqual(apply_torque, -round(limited * expected))

  def test_steermax_long_accel_respects_min_enable_speed(self):
    ctrl = self._make_controller(CAR.HONDA_CIVIC_2022)
    ctrl.CP.minEnableSpeed = 10.0
    CS = SimpleNamespace(
      steer_control_active=True,
      out=SimpleNamespace(steerFaultTemporary=False, vEgo=0.0),
    )
    accel = ctrl._steermax_long_accel(CS)
    self.assertGreater(accel, 0.0)
    self.assertAlmostEqual(accel, (11.0 - 0.0) / 3.0, places=4)

  def test_steermax_long_accel_fault_disables_test(self):
    ctrl = self._make_controller()
    CS = SimpleNamespace(
      steer_control_active=False,
      out=SimpleNamespace(steerFaultTemporary=True, vEgo=5.0),
    )
    for _ in range(12):
      accel = ctrl._steermax_long_accel(CS)
    self.assertFalse(ctrl.test_on)
    self.assertEqual(accel, -0.5)


if __name__ == "__main__":
  unittest.main()