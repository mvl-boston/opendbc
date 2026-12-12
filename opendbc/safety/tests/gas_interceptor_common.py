"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import unittest

from opendbc.safety.tests.common import CANPackerSafety, CarSafetyTest
from opendbc.safety.tests.libsafety import libsafety_py


class GasInterceptorSafetyTest(CarSafetyTest):

  INTERCEPTOR_THRESHOLD = 0

  def test_gas_pressed_bits(self):
    self.skipTest("interceptor encodes gas from raw bytes, not a single DBC signal")

  cnt_gas_cmd = 0
  cnt_user_gas = 0

  packer: CANPackerSafety

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "GasInterceptorSafetyTest" or cls.__name__.endswith("Base"):
      raise unittest.SkipTest

  def _interceptor_gas_cmd(self, gas: int):
    values: dict[str, float | int] = {"PEDAL_COUNTER": self.__class__.cnt_gas_cmd & 0xF}
    if gas > 0:
      values["GAS_COMMAND"] = gas * 255.
      values["GAS_COMMAND2"] = gas * 255.
    self.__class__.cnt_gas_cmd += 1
    return self.packer.make_can_msg_safety("GAS_COMMAND", 0, values)

  def _interceptor_user_gas(self, gas: int):
    values = {"INTERCEPTOR_GAS": gas, "INTERCEPTOR_GAS2": gas,
              "PEDAL_COUNTER": self.__class__.cnt_user_gas}
    self.__class__.cnt_user_gas += 1
    return self.packer.make_can_msg_safety("GAS_SENSOR", 0, values)

  # Skip non-interceptor user gas tests
  def test_prev_gas(self):
    pass

  def test_no_disengage_on_gas(self):
    pass

  def test_prev_gas_interceptor(self):
    self._rx(self._interceptor_user_gas(0x0))
    self.assertFalse(self.safety.get_gas_interceptor_prev())
    self._rx(self._interceptor_user_gas(0x1000))
    self.assertTrue(self.safety.get_gas_interceptor_prev())
    self._rx(self._interceptor_user_gas(0x0))

  def test_no_disengage_on_gas_interceptor(self):
    self.safety.set_controls_allowed(True)
    for g in range(0x1000):
      self._rx(self._interceptor_user_gas(g))
      # Test we allow lateral, but not longitudinal
      self.assertTrue(self.safety.get_controls_allowed())
      self.assertEqual(g <= self.INTERCEPTOR_THRESHOLD, self.safety.get_longitudinal_allowed())
      # Make sure we can re-gain longitudinal actuation
      self._rx(self._interceptor_user_gas(0))
      self.assertTrue(self.safety.get_longitudinal_allowed())

  def test_allow_engage_with_gas_interceptor_pressed(self):
    self._rx(self._interceptor_user_gas(0x1000))
    self.safety.set_controls_allowed(True)
    self._rx(self._interceptor_user_gas(0x1000))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._interceptor_user_gas(0))

  def test_gas_interceptor_safety_check(self):
    for gas in range(0, 4000, 100):
      for controls_allowed in [True, False]:
        self.safety.set_controls_allowed(controls_allowed)
        if controls_allowed:
          send = True
        else:
          send = gas == 0
        self.assertEqual(send, self._tx(self._interceptor_gas_cmd(gas)))

  def test_gas_interceptor_low_byte_only(self):
    msg = self._interceptor_gas_cmd(0)
    msg[0].data[1] = 1
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertEqual(controls_allowed, self._tx(msg))

  def _gas_sensor_rx_check_builders(self, builders):
    """GAS_SENSOR uses PEDAL_COUNTER (byte 4), not the DBC COUNTER signal the generic rx tests auto-step."""
    out = []
    for i, m, build in builders:
      if m.addr != 0x201:
        out.append((i, m, build))
        continue
      counter_state = [-1]

      def pedal_build(values=None, _build=build, _m=m, _state=counter_state):
        vals = dict(values or {})
        if "PEDAL_COUNTER" not in vals:
          _state[0] = (_state[0] + 1) % (_m.max_counter + 1)
          vals["PEDAL_COUNTER"] = _state[0]
        return _build(vals)

      out.append((i, m, pedal_build))
    return out

  def _rx_check_builders(self):
    return self._gas_sensor_rx_check_builders(super()._rx_check_builders())

  def test_gas_sensor_pedal_counter_byte(self):
    # honda_get_counter reads the low nibble of byte 4; the last byte's counter nibble must not be used.
    gas_sensor_idx = next(i for i, m, _ in self._rx_check_builders() if m.addr == 0x201)
    self._reset_safety_hooks()
    for pedal_cnt in range(16):
      dat = bytearray(b"\x00" * 6)
      dat[4] = pedal_cnt & 0xF
      dat[5] = 0xF0  # high nibble would be 3 in the generic last-byte counter path
      msg = libsafety_py.make_CANPacket(0x201, 0, bytes(dat))
      self.assertTrue(self._rx(msg), pedal_cnt)
      if pedal_cnt > 0:
        self.assertEqual(0, self.safety.safety_a.state.rx_status[gas_sensor_idx].wrong_counters, pedal_cnt)
