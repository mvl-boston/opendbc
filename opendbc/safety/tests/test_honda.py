#!/usr/bin/env python3
import functools
import unittest
import numpy as np
from collections.abc import Callable

from opendbc.car.honda.values import HondaSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.car.structs import CarParams
from opendbc.safety.tests.gas_interceptor_common import GasInterceptorSafetyTest

from opendbc.sunnypilot.car.honda.values_ext import HondaSafetyFlagsSP

HONDA_N_COMMON_TX_MSGS = [[0xE4, 0], [0x194, 0], [0x1FA, 0], [0x30C, 0], [0x33D, 0]]
class Btn:
  NONE = 0
  MAIN = 1
  CANCEL = 2
  SET = 3
  RESUME = 4

# Honda safety has several different configurations tested here:
#  * Nidec
#    * normal (PCM-enable)
#    * alt SCM messages  (PCM-enable)
#    * gas interceptor (button-enable)
#    * gas interceptor with alt SCM messages (button-enable)
#  * Bosch
#    * Bosch with Longitudinal Support
#  * Bosch Radarless
#    * Bosch Radarless with Longitudinal Support
#  * Bosch CANFD
#    * Bosch CANFD with Longitudinal Support


class HondaButtonEnableBase(common.CarSafetyTest):
  _acc_state_msg: Callable[..., libsafety_py.CANPacket]
  _button_msg: Callable[..., libsafety_py.CANPacket]

  # override these inherited tests since we're using button enable
  def test_disable_control_allowed_from_cruise(self):
    pass

  def test_enable_control_allowed_from_cruise(self):
    pass

  def test_cruise_engaged_prev(self):
    pass

  def test_buttons_with_main_off(self):
    for btn in (Btn.SET, Btn.RESUME, Btn.CANCEL):
      self.safety.set_controls_allowed(1)
      self._rx(self._acc_state_msg(False))
      self._rx(self._button_msg(btn, main_on=False))
      self.assertFalse(self.safety.get_controls_allowed())

  def test_set_resume_buttons(self):
    """
      Both SET and RES should enter controls allowed on their falling edge.
    """
    for main_on in (True, False):
      self._rx(self._acc_state_msg(main_on))
      for btn_prev in range(8):
        for btn_cur in range(8):
          self._rx(self._button_msg(Btn.NONE))
          self.safety.set_controls_allowed(0)
          for _ in range(10):
            self._rx(self._button_msg(btn_prev))
            self.assertFalse(self.safety.get_controls_allowed())

          # should enter controls allowed on falling edge and not transitioning to cancel or main
          should_enable = (main_on and
                           btn_cur != btn_prev and
                           btn_prev in (Btn.RESUME, Btn.SET) and
                           btn_cur not in (Btn.CANCEL, Btn.MAIN))

          self._rx(self._button_msg(btn_cur, main_on=main_on))
          self.assertEqual(should_enable, self.safety.get_controls_allowed(), msg=f"{main_on=} {btn_prev=} {btn_cur=}")

  def test_main_cancel_buttons(self):
    """
      Both MAIN and CANCEL should exit controls immediately.
    """
    for btn in (Btn.MAIN, Btn.CANCEL):
      self.safety.set_controls_allowed(1)
      self._rx(self._button_msg(btn, main_on=True))
      self.assertFalse(self.safety.get_controls_allowed())


class HondaPcmEnableBase(common.CarSafetyTest):
  _acc_state_msg: Callable[..., libsafety_py.CANPacket]
  _button_msg: Callable[..., libsafety_py.CANPacket]

  def test_buttons(self):
    """
      Buttons should only cancel in this configuration,
      since our state is tied to the PCM's cruise state.
    """
    for controls_allowed in (True, False):
      for main_on in (True, False):
        # not a valid state
        if controls_allowed and not main_on:
          continue

        for btn in (Btn.SET, Btn.RESUME, Btn.CANCEL):
          self.safety.set_controls_allowed(controls_allowed)
          self._rx(self._acc_state_msg(main_on))

          # btn + none for falling edge
          self._rx(self._button_msg(btn, main_on=main_on))
          self._rx(self._button_msg(Btn.NONE, main_on=main_on))

          if btn == Btn.CANCEL:
            self.assertFalse(self.safety.get_controls_allowed())
          else:
            self.assertEqual(controls_allowed, self.safety.get_controls_allowed())
class HondaBase(common.CarSafetyTest):
  MAX_BRAKE = 255
  PT_BUS: int  # must be set when inherited
  STEER_BUS: int  # must be set when inherited
  BUTTONS_BUS: int  # must be set when inherited, tx on this bus, rx on PT_BUS

  RELAY_MALFUNCTION_ADDRS = {0: (0xE4, 0x194)}  # STEERING_CONTROL

  cnt_speed = 0
  cnt_button = 0
  cnt_brake = 0
  cnt_powertrain_data = 0
  cnt_acc_state = 0

  def _powertrain_data_msg(self, cruise_on=None, brake_pressed=None, gas_pressed=None):
    # preserve the state
    if cruise_on is None:
      # or'd with controls allowed since the tests use it to "enable" cruise
      cruise_on = self.safety.get_cruise_engaged_prev() or self.safety.get_controls_allowed()
    if brake_pressed is None:
      brake_pressed = self.safety.get_brake_pressed_prev()
    if gas_pressed is None:
      gas_pressed = self.safety.get_gas_pressed_prev()

    values = {
      "ACC_STATUS": cruise_on,
      "BRAKE_PRESSED": brake_pressed,
      "PEDAL_GAS": gas_pressed,
    }
    return self.packer.make_can_msg_safety("POWERTRAIN_DATA", self.PT_BUS, values)

  def _pcm_status_msg(self, enable):
    return self._powertrain_data_msg(cruise_on=enable)

  def _speed_msg(self, speed):
    values = {"XMISSION_SPEED": speed}
    return self.packer.make_can_msg_safety("ENGINE_DATA", self.PT_BUS, values)

  def _acc_state_msg(self, main_on):
    values = {"MAIN_ON": main_on}
    return self.packer.make_can_msg_safety("SCM_FEEDBACK", self.PT_BUS, values)

  def _button_msg(self, buttons, main_on=False, bus=None):
    bus = self.PT_BUS if bus is None else bus
    values = {"CRUISE_BUTTONS": buttons}
    return self.packer.make_can_msg_safety("SCM_BUTTONS", bus, values)

  def _user_brake_msg(self, brake):
    return self._powertrain_data_msg(brake_pressed=brake)

  def _user_gas_msg(self, gas):
    return self._powertrain_data_msg(gas_pressed=gas)

  def _lateral_steer_msg(self):
    return self._send_steer_msg(1)

  def _send_steer_msg(self, steer):
    values = {"STEER_TORQUE": steer}
    return self.packer.make_can_msg_safety("STEERING_CONTROL", self.STEER_BUS, values)

  def test_disengage_on_main(self):
    self.safety.set_controls_allowed(1)
    self._rx(self._acc_state_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._acc_state_msg(False))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_steer_safety_check(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._send_steer_msg(0x0000)))
      self.assertEqual(controls_allowed, self._tx(self._send_steer_msg(0x1000)))
      self.assertEqual(controls_allowed, self._tx(self._send_steer_msg(1)))

  def test_vehicle_moving(self):
    # XMISSION_SPEED is 0.01 kph per bit: 0.01 sets only the low byte, 2.56 only the high byte
    for speed in (0.01, 2.56):
      # a brake press that was already pressed only disengages while moving
      self._rx(self._speed_msg(0))
      self._rx(self._user_brake_msg(1))
      self.safety.set_controls_allowed(1)
      self._rx(self._speed_msg(speed))
      self._rx(self._user_brake_msg(1))
      self.assertFalse(self.safety.get_controls_allowed())

  def _lkas_button_msg(self, lkas_button=False, setting_btn=0):
    values = {"CRUISE_SETTING": 1 if lkas_button else setting_btn, "COUNTER": self.cnt_button % 4}
    self.__class__.cnt_button += 1
    return self.packer.make_can_msg_safety("SCM_BUTTONS", self.PT_BUS, values)

  def test_enable_control_allowed_with_mads_button(self):
    """Tests MADS button state transitions and internal button press state."""
    for enable_mads in (True, False):
      with self.subTest("enable_mads", mads_enabled=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)

        # Verify initial state
        self._rx(self._lkas_button_msg(False, 0))
        self.assertEqual(0, self.safety.get_mads_button_press())  # NOT_PRESSED
        self.assertFalse(self.safety.get_controls_allowed_lateral())

        # Verify press sets correct internal state
        self._rx(self._lkas_button_msg(False, 1))
        self.assertEqual(1, self.safety.get_mads_button_press())  # PRESSED
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

        # Verify release sets correct internal state
        self._rx(self._lkas_button_msg(False, 0))
        self.assertEqual(0, self.safety.get_mads_button_press())  # NOT_PRESSED
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

        # Test invalid values - should not change button press state
        for invalid_setting in (2, 3):
          self._rx(self._lkas_button_msg(False, invalid_setting))
          self.assertEqual(0, self.safety.get_mads_button_press())  # Should remain NOT_PRESSED
          self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

        # Verify we can still transition after invalid values
        self._rx(self._lkas_button_msg(False, 1))
        self.assertEqual(1, self.safety.get_mads_button_press())
        self._rx(self._lkas_button_msg(False, 0))
        self.assertEqual(0, self.safety.get_mads_button_press())
# ********************* Honda Nidec **********************
class TestHondaNidecSafetyBase(HondaBase):
  DBC = "honda_civic_touring_2016_can_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hondaNidec

  TX_MSGS = HONDA_N_COMMON_TX_MSGS
  FWD_BLACKLISTED_ADDRS = {2: [0xE4, 0x194, 0x33D, 0x30C]}
  RELAY_MALFUNCTION_ADDRS = {0: (0xE4, 0x194, 0x33D, 0x30C)}

  PT_BUS = 0
  STEER_BUS = 0
  BUTTONS_BUS = 0

  MAX_GAS = 198

  BRAKE_SIG = "COMPUTER_BRAKE"

  def _send_brake_msg(self, brake, aeb_req=0, bus=0):
    values = {self.BRAKE_SIG: brake, "AEB_REQ_1": aeb_req}
    return self.packer.make_can_msg_safety("BRAKE_COMMAND", bus, values)

  def _rx_brake_msg(self, brake, aeb_req=0):
    return self._send_brake_msg(brake, aeb_req, bus=2)

  def _send_acc_hud_msg(self, pcm_gas, pcm_speed):
    # Used to control ACC on Nidec without pedal
    values = {"PCM_GAS": pcm_gas, "PCM_SPEED": pcm_speed}
    return self.packer.make_can_msg_safety("ACC_HUD", 0, values)

  def _driver_gas_on(self):
    self._rx(self._user_gas_msg(1))

  def _driver_gas_off(self):
    self._rx(self._user_gas_msg(0))

  def test_alt_steer_safety_check(self):
    # CR-V and RDX steer with 0x194
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(common.make_msg(0, 0x194, dat=b'\x10\x00\x00\x00')))

  def test_brake_switch_debounce(self):
    # brake switch alone counts as brake pressed once set for two frames
    self._rx(self.packer.make_can_msg_safety("POWERTRAIN_DATA", self.PT_BUS, {"BRAKE_SWITCH": 1}))
    self.assertFalse(self.safety.get_brake_pressed_prev())
    self._rx(self.packer.make_can_msg_safety("POWERTRAIN_DATA", self.PT_BUS, {"BRAKE_SWITCH": 1}))
    self.assertTrue(self.safety.get_brake_pressed_prev())

  def test_acc_hud_safety_check(self):
    for controls_allowed in [True, False]:
      self.safety.set_controls_allowed(controls_allowed)
      for pcm_gas in range(255):
        for pcm_speed in range(100):
          send = (controls_allowed and pcm_gas <= self.MAX_GAS) or (pcm_gas == 0 and pcm_speed == 0)
          self.assertEqual(send, self._tx(self._send_acc_hud_msg(pcm_gas, pcm_speed)))

  def test_acc_hud_gas_pressed_passthrough(self):
    # the carcontroller mirrors the driver's pedal onto ACC_HUD during a gas override; blocking it
    # makes the PCM drop ACC_STATUS, so the speed/gas checks are waived while the pedal is pressed
    self.safety.set_controls_allowed(True)
    self._driver_gas_on()
    self.assertTrue(self.safety.get_gas_pressed_prev())
    for pcm_gas in (0, 1, self.MAX_GAS, 255):
      for pcm_speed in (0, 1, 99):
        self.assertTrue(self._tx(self._send_acc_hud_msg(pcm_gas, pcm_speed)))

    # pedal released: back to the standard limits
    self._driver_gas_off()
    self.assertFalse(self.safety.get_gas_pressed_prev())
    self.assertTrue(self._tx(self._send_acc_hud_msg(self.MAX_GAS, 99)))
    self.assertFalse(self._tx(self._send_acc_hud_msg(self.MAX_GAS + 1, 0)))
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._send_acc_hud_msg(1, 0)))

  def test_fwd_hook(self):
    # normal operation, not forwarding AEB
    self.FWD_BLACKLISTED_ADDRS[2].append(0x1FA)
    self.safety.set_honda_fwd_brake(False)
    super().test_fwd_hook()

    # forwarding AEB brake signal
    self.FWD_BLACKLISTED_ADDRS = {2: [0xE4, 0x194, 0x33D, 0x30C]}
    self.safety.set_honda_fwd_brake(True)
    super().test_fwd_hook()

  def test_honda_fwd_brake_latching(self):
    # Shouldn't fwd stock Honda requesting brake without AEB
    self.assertTrue(self._rx(self._rx_brake_msg(self.MAX_BRAKE, aeb_req=0)))
    self.assertFalse(self.safety.get_honda_fwd_brake())

    # Now allow controls and request some brake
    openpilot_brake = round(self.MAX_BRAKE / 2.0)
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._send_brake_msg(openpilot_brake)))

    # Still shouldn't fwd stock Honda brake until it's more than openpilot's
    for stock_honda_brake in range(self.MAX_BRAKE + 1):
      self.assertTrue(self._rx(self._rx_brake_msg(stock_honda_brake, aeb_req=1)))
      should_fwd_brake = stock_honda_brake >= openpilot_brake
      self.assertEqual(should_fwd_brake, self.safety.get_honda_fwd_brake())

    # Shouldn't stop fwding until AEB event is over
    for stock_honda_brake in range(self.MAX_BRAKE + 1)[::-1]:
      self.assertTrue(self._rx(self._rx_brake_msg(stock_honda_brake, aeb_req=1)))
      self.assertTrue(self.safety.get_honda_fwd_brake())

    self.assertTrue(self._rx(self._rx_brake_msg(0, aeb_req=0)))
    self.assertFalse(self.safety.get_honda_fwd_brake())

  def test_brake_safety_check(self):
    for fwd_brake in [False, True]:
      self.safety.set_honda_fwd_brake(fwd_brake)
      for brake in np.arange(0, self.MAX_BRAKE + 10, 1):
        for controls_allowed in [True, False]:
          self.safety.set_controls_allowed(controls_allowed)
          if (not controls_allowed) and (brake != 0):
            self._tx(self._send_brake_msg(0))  # drop one-shot grace from the engaged sample
          if fwd_brake:
            send = False  # block openpilot brake msg when fwd'ing stock msg
          elif controls_allowed:
            send = self.MAX_BRAKE >= brake >= 0
          else:
            send = brake == 0
          self.assertEqual(send, self._tx(self._send_brake_msg(brake)))

    # Inactive brake must pass when gas blocks longitudinal actuation
    self.safety.set_honda_fwd_brake(False)
    self.safety.set_controls_allowed(True)
    self.safety.set_gas_pressed_prev(True)
    self.assertFalse(self.safety.get_longitudinal_allowed())
    self.assertTrue(self._tx(self._send_brake_msg(0)))
    self.assertFalse(self._tx(self._send_brake_msg(1)))

  def test_brake_release_ramp_when_longitudinal_not_allowed(self):
    # once longitudinal is disallowed the only nonzero brake frames that pass are a ramp down from the
    # last value the bus saw, at least 32 counts per frame, matching the carcontroller release law
    def disallow(by_gas):
      if by_gas:
        self._driver_gas_on()
        self.assertTrue(self.safety.get_controls_allowed())
      else:
        self.safety.set_controls_allowed(False)
      self.assertFalse(self.safety.get_longitudinal_allowed())

    for by_gas in (True, False):
      self.safety.set_controls_allowed(True)
      self._driver_gas_off()
      self.assertTrue(self._tx(self._send_brake_msg(148)))
      disallow(by_gas)

      if by_gas:
        # one grace frame at the pre-override level, then holding or raising is blocked
        self.assertTrue(self._tx(self._send_brake_msg(148)))
        self.assertFalse(self._tx(self._send_brake_msg(148)))
      else:
        self.assertTrue(self._tx(self._send_brake_msg(148)))
        self.assertFalse(self._tx(self._send_brake_msg(148)))
      self.assertFalse(self._tx(self._send_brake_msg(150)))
      # a rejected frame does not move the reference: this is still a 32 step from 148
      self.assertTrue(self._tx(self._send_brake_msg(116)))
      self.assertTrue(self._tx(self._send_brake_msg(84)))
      # too small a step is blocked, and does not move the reference
      self.assertFalse(self._tx(self._send_brake_msg(70)))
      self.assertFalse(self._tx(self._send_brake_msg(68)))
      self.assertTrue(self._tx(self._send_brake_msg(52)))
      self.assertTrue(self._tx(self._send_brake_msg(20)))
      self.assertTrue(self._tx(self._send_brake_msg(0)))
      # the ramp is over: nothing nonzero passes until longitudinal is allowed again
      self.assertFalse(self._tx(self._send_brake_msg(16)))
      self.assertFalse(self._tx(self._send_brake_msg(1)))
      self.assertTrue(self._tx(self._send_brake_msg(0)))

      # the ramp can go straight to 0 too
      self.safety.set_controls_allowed(True)
      self._driver_gas_off()
      self.assertTrue(self._tx(self._send_brake_msg(100)))
      disallow(by_gas)
      self.assertTrue(self._tx(self._send_brake_msg(0)))
      self.assertFalse(self._tx(self._send_brake_msg(84)))

    # forwarding stock AEB still blocks the ramp
    self.safety.set_controls_allowed(True)
    self._driver_gas_off()
    self.assertTrue(self._tx(self._send_brake_msg(100)))
    self.safety.set_controls_allowed(False)
    self.safety.set_honda_fwd_brake(True)
    self.assertFalse(self._tx(self._send_brake_msg(68)))
    self.safety.set_honda_fwd_brake(False)
    self.assertTrue(self._tx(self._send_brake_msg(68)))

  def test_brake_release_grace_blocked_over_max(self):
    self.safety.set_controls_allowed(True)
    self._driver_gas_off()
    self.assertTrue(self._tx(self._send_brake_msg(self.MAX_BRAKE)))
    self._driver_gas_on()
    self.assertFalse(self.safety.get_longitudinal_allowed())
    self.assertFalse(self._tx(self._send_brake_msg(self.MAX_BRAKE + 1)))

  def test_brake_release_grace_one_frame(self):
    # gas reaches the panda one tick before carState; a hold at the pre-override level may repeat once
    self.safety.set_controls_allowed(True)
    self._driver_gas_off()
    self.assertTrue(self._tx(self._send_brake_msg(121)))
    self._driver_gas_on()
    self.assertFalse(self.safety.get_longitudinal_allowed())
    self.assertTrue(self._tx(self._send_brake_msg(121)))
    self.assertFalse(self._tx(self._send_brake_msg(122)))
    self.assertTrue(self._tx(self._send_brake_msg(89)))

  def test_brake_release_grace_unrestricted_one_frame(self):
    # panda drops longitudinal before carcontroller: one violating frame at any brake count may pass
    self.safety.set_controls_allowed(True)
    self._driver_gas_off()
    self.assertTrue(self._tx(self._send_brake_msg(50)))
    self._driver_gas_on()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_longitudinal_allowed())
    self.assertTrue(self._tx(self._send_brake_msg(51)))
    self.assertFalse(self._tx(self._send_brake_msg(52)))
    self.assertTrue(self._tx(self._send_brake_msg(19)))
    # cancel/disengage: controls_allowed already false on panda (route 239 event 6 class)
    self.safety.set_controls_allowed(True)
    self._driver_gas_off()
    self.assertTrue(self._tx(self._send_brake_msg(50)))
    self.safety.set_controls_allowed(False)
    self.assertFalse(self.safety.get_longitudinal_allowed())
    self.assertTrue(self._tx(self._send_brake_msg(51)))
    self.assertFalse(self._tx(self._send_brake_msg(52)))
    self.assertTrue(self._tx(self._send_brake_msg(19)))
    self.safety.set_controls_allowed(True)
    self._driver_gas_off()
    self.assertTrue(self._tx(self._send_brake_msg(30)))
    self._driver_gas_on()
    self.assertTrue(self._tx(self._send_brake_msg(29)))
    self.assertFalse(self._tx(self._send_brake_msg(31)))
    # grace never lifts the magnitude bound, and is not re-armed by the rejected frame
    self.safety.set_controls_allowed(True)
    self._driver_gas_off()
    self.assertTrue(self._tx(self._send_brake_msg(100)))
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._send_brake_msg(self.MAX_BRAKE + 1)))
    self.assertTrue(self._tx(self._send_brake_msg(self.MAX_BRAKE)))
    self.assertFalse(self._tx(self._send_brake_msg(self.MAX_BRAKE)))
    # grace is armed by a pass while allowed, not by the ramp: 0 while disallowed does not re-arm
    self.assertTrue(self._tx(self._send_brake_msg(0)))
    self.assertFalse(self._tx(self._send_brake_msg(10)))

  def test_block_aeb(self):
    for controls_allowed in [True, False]:
      self.safety.set_controls_allowed(controls_allowed)
      for aeb_signals in ({"AEB_REQ_1": 1}, {"AEB_REQ_2": 1}, {"AEB_STATUS": 1}):
        values = {"COMPUTER_BRAKE": 0, **aeb_signals}
        msg = self.packer.make_can_msg_safety("BRAKE_COMMAND", self.PT_BUS, values)
        self.assertFalse(self._tx(msg), msg=aeb_signals)
      self.assertTrue(self._tx(self._send_brake_msg(0)))
class TestHondaNidecPcmSafety(HondaPcmEnableBase, TestHondaNidecSafetyBase):
  """
    Covers the Honda Nidec safety mode
  """

  def test_nidec_brake_fwd_without_stock_longitudinal(self):
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x1FA))

  def test_fwd_hook_does_not_block_scm_on_nidec(self):
    # only radarless / CAN FD block forwarded SCM_BUTTONS while OP streams replacements
    self.safety.set_controls_allowed(True)
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x296))

  def test_nidec_pcm_tx_whitelist_includes_1a6(self):
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._tx(common.make_msg(0, 0x1A6, 8)))

  def test_nidec_pcm_tx_excludes_gas_interceptor_packet(self):
    self.safety.set_controls_allowed(1)
    self.assertFalse(self._tx(common.make_msg(0, 0x200, 6)))

  def test_nidec_tx_includes_acc_hud(self):
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._tx(self._send_acc_hud_msg(0, 0)))

  def test_brake_violation_blocks_when_longitudinal_still_allowed(self):
    self.safety.set_controls_allowed(True)
    self._driver_gas_off()
    self.assertTrue(self._tx(self._send_brake_msg(50)))
    self.assertTrue(self.safety.get_longitudinal_allowed())
    self.assertFalse(self._tx(self._send_brake_msg(self.MAX_BRAKE + 1)))

  # Nidec doesn't disengage on falling edge of cruise. See comment in safety_honda.h
  def test_disable_control_allowed_from_cruise(self):
    pass
class TestHondaNidecGasInterceptorSafety(GasInterceptorSafetyTest, HondaButtonEnableBase, TestHondaNidecSafetyBase):
  """
    Covers the Honda Nidec safety mode with a gas interceptor, switches to a button-enable car
  """

  TX_MSGS = HONDA_N_COMMON_TX_MSGS + [[0x200, 0]]
  INTERCEPTOR_THRESHOLD = 492
  GAS_PRESSED_THRESHOLD = 492

  def setUp(self):
    self._safety_param_sp = HondaSafetyFlagsSP.GAS_INTERCEPTOR
    super().setUp()

  def _driver_gas_on(self):
    self._rx(self._interceptor_user_gas(self.INTERCEPTOR_THRESHOLD + 1))

  def _driver_gas_off(self):
    self._rx(self._interceptor_user_gas(0))

  def test_nidec_pcm_tx_excludes_gas_interceptor_packet(self):
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._tx(common.make_msg(0, 0x200, 6)))


class TestHondaNidecPcmAltSafety(TestHondaNidecPcmSafety):
  """
    Covers the Honda Nidec safety mode with alt SCM messages
  """
  DBC = "acura_ilx_2016_can_generated"

  SAFETY_PARAM = HondaSafetyFlags.NIDEC_ALT

  def test_nidec_alt_tx_includes_scm(self):
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._tx(self._button_msg(Btn.NONE)))

  def test_spam_cancel_safety_check(self):
    self.safety.set_controls_allowed(0)
    self.assertTrue(self._tx(self._button_msg(Btn.CANCEL)))
    self.assertFalse(self._tx(self._button_msg(Btn.RESUME)))

  def _acc_state_msg(self, main_on):
    values = {"MAIN_ON": main_on}
    return self.packer.make_can_msg_safety("SCM_BUTTONS", self.PT_BUS, values)

  def _button_msg(self, buttons, main_on=False, bus=None):
    bus = self.PT_BUS if bus is None else bus
    values = {"CRUISE_BUTTONS": buttons, "MAIN_ON": main_on}
    return self.packer.make_can_msg_safety("SCM_BUTTONS", bus, values)


class TestHondaNidecAltGasInterceptorSafety(GasInterceptorSafetyTest, HondaButtonEnableBase, TestHondaNidecSafetyBase):
  """
    Covers the Honda Nidec safety mode with alt SCM messages and gas interceptor, switches to a button-enable car
  """
  DBC = "acura_ilx_2016_can_generated"
  SAFETY_PARAM = HondaSafetyFlags.NIDEC_ALT

  TX_MSGS = HONDA_N_COMMON_TX_MSGS + [[0x200, 0]]
  INTERCEPTOR_THRESHOLD = 492
  GAS_PRESSED_THRESHOLD = 492

  def setUp(self):
    self._safety_param_sp = HondaSafetyFlagsSP.GAS_INTERCEPTOR
    super().setUp()

  def _driver_gas_on(self):
    self._rx(self._interceptor_user_gas(self.INTERCEPTOR_THRESHOLD + 1))

  def _driver_gas_off(self):
    self._rx(self._interceptor_user_gas(0))

  def _acc_state_msg(self, main_on):
    values = {"MAIN_ON": main_on, "COUNTER": self.cnt_acc_state % 4}
    self.__class__.cnt_acc_state += 1
    return self.packer.make_can_msg_safety("SCM_BUTTONS", self.PT_BUS, values)

  def _button_msg(self, buttons, main_on=False, bus=None):
    bus = self.PT_BUS if bus is None else bus
    values = {"CRUISE_BUTTONS": buttons, "MAIN_ON": main_on, "COUNTER": self.cnt_button % 4}
    self.__class__.cnt_button += 1
    return self.packer.make_can_msg_safety("SCM_BUTTONS", bus, values)


class TestHondaNidecStockLongitudinalSafety(HondaPcmEnableBase, TestHondaNidecSafetyBase):
  TX_MSGS = [[0xE4, 0], [0x194, 0], [0x33D, 0], [0x296, 0]]
  FWD_BLACKLISTED_ADDRS = {2: [0xE4, 0x194, 0x33D]}
  RELAY_MALFUNCTION_ADDRS = {0: (0xE4, 0x194, 0x33D)}

  def setUp(self):
    super().setUp()
    self.safety.set_current_safety_param_sp(HondaSafetyFlagsSP.STOCK_LONGITUDINAL)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hondaNidec, 0)
    self.safety.init_tests()

  # Nidec doesn't disengage on falling edge of cruise. See comment in safety_honda.h
  def test_disable_control_allowed_from_cruise(self):
    pass

  def _send_brake_msg(self, brake, aeb_req=0, bus=0):
    pass

  def _rx_brake_msg(self, brake, aeb_req=0):
    pass

  def _send_acc_hud_msg(self, pcm_gas, pcm_speed):
    pass

  def test_acc_hud_safety_check(self):
    pass

  def test_acc_hud_gas_pressed_passthrough(self):
    pass

  def test_stock_longitudinal_brake_fwd(self):
    # stock longitudinal does not blacklist forwarding 0x1FA from the camera
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x1FA))

  def test_fwd_hook(self):
    pass

  def test_honda_fwd_brake_latching(self):
    pass

  def test_brake_safety_check(self):
    pass

  def test_brake_release_ramp_when_longitudinal_not_allowed(self):
    pass

  def test_brake_release_grace_one_frame(self):
    pass

  def test_brake_release_grace_unrestricted_one_frame(self):
    pass

  def test_brake_release_grace_blocked_over_max(self):
    pass

  def test_block_aeb(self):
    pass


class TestHondaNidecPcmRlxBridgeSafety(TestHondaNidecPcmAltSafety):
  """
    Covers the Honda Nidec safety mode for the RLX steer-bus bridge: a bridge panda relays the stock
    camera's LKAS_HUD onto the powertrain bus, so 0x33D on bus 0 is a checked RX message rather than
    a relay malfunction
  """
  DBC = "acura_rlx_2017_can_generated"
  SAFETY_PARAM = HondaSafetyFlags.NIDEC_ALT | HondaSafetyFlags.RLX_STEER_BRIDGE
  TX_MSGS = [[0xE4, 0], [0x194, 0], [0x1FA, 0], [0x30C, 0], [0x33D, 0]]

  FWD_BLACKLISTED_ADDRS = {2: [0xE4, 0x194, 0x30C]}
  RELAY_MALFUNCTION_ADDRS = {0: (0xE4, 0x194, 0x30C)}

  BRAKE_SIG = "COMPUTER_BRAKE_HYBRID"
  cnt_lkas_hud = 0

  def setUp(self):
    super().setUp()
    self.safety.set_current_safety_param_sp(HondaSafetyFlagsSP.NIDEC_HYBRID)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hondaNidec, self.SAFETY_PARAM)
    self.safety.init_tests()

  def _send_brake_msg(self, brake, aeb_req=0, bus=0):
    values = {"COMPUTER_BRAKE_HYBRID": brake, "AEB_REQ_1": aeb_req}
    return self.packer.make_can_msg_safety("BRAKE_COMMAND", bus, values)

  def _lkas_hud_msg(self, lkas_problem=False, bus=0):
    values = {"LKAS_PROBLEM": lkas_problem, "COUNTER": self.cnt_lkas_hud % 4}
    self.__class__.cnt_lkas_hud += 1
    return self.packer.make_can_msg_safety("LKAS_HUD", bus, values)

  def test_steer_safety_check(self):
    # the RLX's 4 byte STEERING_CONTROL only has a 12 bit torque field
    self.safety.set_controls_allowed(0)
    self.assertTrue(self._tx(self._send_steer_msg(0x0000)))
    self.assertFalse(self._tx(self._send_steer_msg(0x0100)))

  def test_rlx_bridge_tx_whitelist(self):
    # RLX steer-bridge uses a dedicated TX list without SCM_BUTTONS (0x1A6)
    self.safety.set_controls_allowed(1)
    self.assertFalse(self._tx(common.make_msg(0, 0x1A6, 8)))

  def test_rlx_bridge_tx_excludes_interceptor_packet(self):
    self.safety.set_controls_allowed(1)
    self.assertFalse(self._tx(common.make_msg(0, 0x200, 6)))

  def test_rlx_bridge_configured_tx_msgs(self):
    cfg = self.safety.safety_a.setup.current_safety_config
    addrs = {(cfg.tx_msgs[i].addr, cfg.tx_msgs[i].bus) for i in range(cfg.tx_msgs_len)}
    self.assertEqual({(0xE4, 0), (0x194, 0), (0x1FA, 0), (0x30C, 0), (0x33D, 0)}, addrs)

  def test_rlx_bridge_tx_includes_acc_hud(self):
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._tx(self._send_acc_hud_msg(0, 0)))

  def test_nidec_pcm_tx_whitelist_includes_1a6(self):
    self.safety.set_controls_allowed(1)
    self.assertFalse(self._tx(common.make_msg(0, 0x1A6, 8)))

  def test_nidec_alt_tx_includes_scm(self):
    pass

  def test_spam_cancel_safety_check(self):
    pass

  def test_fwd_hook(self):
    # normal operation, not forwarding AEB. LKAS_HUD is no longer statically blocked
    self.FWD_BLACKLISTED_ADDRS = {2: [0xE4, 0x194, 0x30C, 0x1FA]}
    self.safety.set_honda_fwd_brake(False)
    HondaBase.test_fwd_hook(self)

    # forwarding AEB brake signal
    self.FWD_BLACKLISTED_ADDRS = {2: [0xE4, 0x194, 0x30C]}
    self.safety.set_honda_fwd_brake(True)
    HondaBase.test_fwd_hook(self)

  def test_lkas_hud_rx_check(self):
    # the bridged stock camera LKAS_HUD is expected on the powertrain bus and never a relay malfunction
    self.safety.set_controls_allowed(True)
    for lkas_problem in (False, True):
      self.assertTrue(self._rx(self._lkas_hud_msg(lkas_problem)))
    self.assertFalse(self.safety.get_relay_malfunction())
    self.assertTrue(self.safety.get_controls_allowed())

    # a bad checksum is rejected and disengages
    msg = self._lkas_hud_msg()
    msg[0].data[4] ^= 0x1
    self.assertFalse(self._rx(msg))
    self.assertFalse(self.safety.get_controls_allowed())

    # so are repeated counter skips
    for i in range(common.MAX_WRONG_COUNTERS + 1):
      self.__class__.cnt_lkas_hud += 1
      if i < common.MAX_WRONG_COUNTERS:
        self.safety.set_controls_allowed(True)
        self._rx(self._lkas_hud_msg())
      else:
        self.assertFalse(self._rx(self._lkas_hud_msg()))
        self.assertFalse(self.safety.get_controls_allowed())

    # recover with good messages
    for _ in range(2):
      self._rx(self._lkas_hud_msg())
    self.assertTrue(self._rx(self._lkas_hud_msg()))


# ********************* Honda Bosch **********************
class TestHondaBoschSafetyBase(HondaBase):
  DBC = "honda_civic_hatchback_ex_2017_can_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hondaBosch

  PT_BUS = 1
  STEER_BUS = 0
  BUTTONS_BUS = 1

  TX_MSGS = [[0xE4, 0], [0xE5, 0], [0x296, 1], [0x33D, 0], [0x33DA, 0], [0x33DB, 0]]
  FWD_BLACKLISTED_ADDRS = {2: [0xE4, 0xE5, 0x33D, 0x33DA, 0x33DB]}
  RELAY_MALFUNCTION_ADDRS = {0: (0xE4, 0xE5, 0x33D, 0x33DA, 0x33DB)}  # STEERING_CONTROL, BOSCH_SUPPLEMENTAL_1

  def _alt_brake_msg(self, brake):
    values = {"BRAKE_PRESSED": brake}
    return self.packer.make_can_msg_safety("BRAKE_MODULE", self.PT_BUS, values)

  def test_spam_cancel_safety_check(self):
    self.safety.set_controls_allowed(0)
    self.assertTrue(self._tx(self._button_msg(Btn.CANCEL, bus=self.BUTTONS_BUS)))
    self.assertFalse(self._tx(self._button_msg(Btn.RESUME, bus=self.BUTTONS_BUS)))
    self.assertFalse(self._tx(self._button_msg(Btn.SET, bus=self.BUTTONS_BUS)))

  def test_cancel_spam_skips_non_buttons_bus(self):
    # PT buttons are on bus 1; SCM on bus 0 is not subject to cancel-only filtering
    self.safety.set_controls_allowed(0)
    resume = libsafety_py.make_CANPacket(0x296, 0, bytes([Btn.RESUME << 5, 0, 0, 0]))
    self.assertTrue(self.safety.safety_test_tx_hook(resume))


class TestHondaBoschAltBrakeSafetyBase(TestHondaBoschSafetyBase):
  """
    Base Bosch safety test class with an alternate brake message
  """
  SAFETY_PARAM = HondaSafetyFlags.ALT_BRAKE

  def _user_brake_msg(self, brake):
    return self._alt_brake_msg(brake)

  def test_alt_brake_rx_hook(self):
    self.safety.set_honda_alt_brake_msg(1)
    self.safety.set_controls_allowed(1)
    msg = self._alt_brake_msg(0)
    self.assertTrue(self._rx(msg))
    msg[0].data[2] = msg[0].data[2] & 0xF0  # invalidate checksum
    self.assertFalse(self._rx(msg))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_alt_disengage_on_brake(self):
    self.safety.set_honda_alt_brake_msg(1)
    self.safety.set_controls_allowed(1)
    self._rx(self._alt_brake_msg(1))
    self.assertFalse(self.safety.get_controls_allowed())

    self.safety.set_honda_alt_brake_msg(0)
    self.safety.set_controls_allowed(1)
    self._rx(self._alt_brake_msg(1))
    self.assertTrue(self.safety.get_controls_allowed())
class TestHondaBoschSafety(HondaPcmEnableBase, TestHondaBoschSafetyBase):
  """
    Covers the Honda Bosch safety mode with stock longitudinal
  """

  def test_fwd_hook_never_blocks_scm_on_stock_bosch(self):
    self.safety.set_controls_allowed(True)
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x296))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x295))

  def test_supplemental_control(self):
    self.assertTrue(self._tx(common.make_msg(0, 0xE5, dat=(0x10800004).to_bytes(8, "little"))))

  def test_steering_control_blocked_on_pt_bus_without_bypass(self):
    # the direct-to-EPS copy on the powertrain bus is only allowlisted with HondaSafetyFlags.BOSCH_PT_STEER_BYPASS
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self.packer.make_can_msg_safety("STEERING_CONTROL", 0, {"STEER_TORQUE": 0})))
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("STEERING_CONTROL", 1, {"STEER_TORQUE": 0})))


class TestHondaBoschAltBrakeSafety(HondaPcmEnableBase, TestHondaBoschAltBrakeSafetyBase):
  """
    Covers the Honda Bosch safety mode with stock longitudinal and an alternate brake message
  """
class TestHondaBoschPtSteerBypassSafety(HondaPcmEnableBase, TestHondaBoschSafetyBase):
  """
    Covers the Honda Bosch safety mode with stock longitudinal where STEERING_CONTROL is additionally sent
    directly on the powertrain bus, racing the radar's own copy (RDX 3G MMR, MDX 4G, Odyssey 5G MMR, TLX 2G)
  """
  SAFETY_PARAM = HondaSafetyFlags.BOSCH_PT_STEER_BYPASS

  TX_MSGS = [[0xE4, 0], [0xE4, 1], [0xE5, 0], [0x296, 1], [0x33D, 0], [0x33DA, 0], [0x33DB, 0]]

  def test_steer_safety_check_pt_bus(self):
    # the direct-to-EPS copy is held to the same torque gate as the one towards the radar
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for bus in (0, 1):
        values = {"STEER_TORQUE": 0x1000}
        self.assertEqual(controls_allowed, self._tx(self.packer.make_can_msg_safety("STEERING_CONTROL", bus, values)), bus)
        values = {"STEER_TORQUE": 0}
        self.assertTrue(self._tx(self.packer.make_can_msg_safety("STEERING_CONTROL", bus, values)), bus)

  def test_radar_steering_control_on_pt_bus_is_not_a_relay_malfunction(self):
    # the stock radar keeps transmitting 0xE4 on the powertrain bus the whole time, so unlike the camera-side copy
    # (0xE4 on bus 0) seeing it there must neither flag a relay malfunction nor stop our transmissions
    self.assertFalse(self.safety.get_relay_malfunction())
    for _ in range(10):
      self._rx(self.packer.make_can_msg_safety("STEERING_CONTROL", 1, {"STEER_TORQUE": 0}))
    self.assertFalse(self.safety.get_relay_malfunction())
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self.packer.make_can_msg_safety("STEERING_CONTROL", 1, {"STEER_TORQUE": 0x100})))
    self._rx(self.packer.make_can_msg_safety("STEERING_CONTROL", 0, {"STEER_TORQUE": 0}))
    self.assertTrue(self.safety.get_relay_malfunction())
class TestHondaBoschLongSafety(HondaButtonEnableBase, TestHondaBoschSafetyBase):
  """
    Covers the Honda Bosch safety mode with longitudinal control
  """
  SAFETY_PARAM = HondaSafetyFlags.BOSCH_LONG

  NO_GAS = -30000
  MAX_GAS = 2000
  MAX_ACCEL = 2.0  # accel is used for brakes, but openpilot can set positive values
  MIN_ACCEL = -3.5

  STEER_BUS = 1
  TX_MSGS = [[0xE4, 1], [0x1DF, 1], [0x1EF, 1], [0x1FA, 1], [0x30C, 1], [0x33D, 1], [0x33DA, 1], [0x33DB, 1], [0x39F, 1], [0x18DAB0F1, 1]]
  FWD_BLACKLISTED_ADDRS = {}
  # 0x1DF is to test that radar is disabled
  RELAY_MALFUNCTION_ADDRS = {1: (0xE4, 0x1DF, 0x33D, 0x33DA, 0x33DB)}  # STEERING_CONTROL, ACC_CONTROL

  def _send_gas_brake_msg(self, gas, accel):
    values = {
      "GAS_COMMAND": gas,
      "ACCEL_COMMAND": accel,
      "BRAKE_REQUEST": accel < 0,
    }
    return self.packer.make_can_msg_safety("ACC_CONTROL", self.PT_BUS, values)

  def _rx_check_builders(self):
    cfg = self.safety.safety_a.setup.current_safety_config
    builders = []
    for i in range(cfg.rx_checks_len):
      msgs = [m for m in cfg.rx_checks[i].msg if m.addr in self.packer.dbc.addr_to_msg]
      if not msgs:
        continue
      builders += [(i, m, functools.partial(self._rx_check_msg, m.addr, m.bus)) for m in msgs]
    return builders

  # Longitudinal doesn't need to send buttons
  def test_spam_cancel_safety_check(self):
    pass

  def test_diagnostics(self):
    tester_present = libsafety_py.make_CANPacket(0x18DAB0F1, self.PT_BUS, b"\x02\x3E\x80\x00\x00\x00\x00\x00")
    self.assertTrue(self._tx(tester_present))

    not_tester_present = libsafety_py.make_CANPacket(0x18DAB0F1, self.PT_BUS, b"\x03\xAA\xAA\x00\x00\x00\x00\x00")
    self.assertFalse(self._tx(not_tester_present))

    # the radar disable requests are only allowed on CAN FD
    ext_diag = libsafety_py.make_CANPacket(0x18DAB0F1, self.PT_BUS, b"\x02\x10\x03\x00\x00\x00\x00\x00")
    self.assertFalse(self._tx(ext_diag))
    comm_control_disable = libsafety_py.make_CANPacket(0x18DAB0F1, self.PT_BUS, b"\x03\x28\x83\x03\x00\x00\x00\x00")
    self.assertFalse(self._tx(comm_control_disable))

    trailing_garbage = libsafety_py.make_CANPacket(0x18DAB0F1, self.PT_BUS, b"\x02\x3E\x80\x00\x01\x02\x03\x04")
    self.assertFalse(self._tx(trailing_garbage))
    trailing_byte_four = libsafety_py.make_CANPacket(0x18DAB0F1, self.PT_BUS, b"\x02\x3E\x80\x00\x01\x00\x00\x00")
    self.assertFalse(self._tx(trailing_byte_four))

  def test_bosch_0x201_len8_not_gas_interceptor(self):
    # Bosch reuses 0x201 with an 8-byte payload; only the 6-byte interceptor packet updates gas state
    for counter in range(4):
      dat = bytearray(8)
      dat[7] = counter << 4
      msg = libsafety_py.make_CANPacket(0x201, self.PT_BUS, bytes(dat))
      self.assertEqual(counter & 0x3, self.safety.safety_test_get_counter(msg))
      self.safety.safety_test_rx_hook(msg)
    msg = libsafety_py.make_CANPacket(0x201, self.PT_BUS, b"\xff\xff\xff\xff\x00\x00\x00\x80")
    self.safety.safety_test_rx_hook(msg)
    self.assertFalse(self.safety.get_gas_pressed_prev())

  def test_gas_safety_check(self):
    for controls_allowed in [True, False]:
      for gas in np.arange(self.NO_GAS, self.MAX_GAS + 2000, 100):
        accel = 0 if gas < 0 else gas / 1000
        self.safety.set_controls_allowed(controls_allowed)
        send = (controls_allowed and 0 <= gas <= self.MAX_GAS) or gas == self.NO_GAS
        self.assertEqual(send, self._tx(self._send_gas_brake_msg(gas, accel)), (controls_allowed, gas, accel))

  def test_brake_safety_check(self):
    for controls_allowed in [True, False]:
      for accel in np.arange(self.MIN_ACCEL - 1, self.MAX_ACCEL + 1, 0.01):
        accel = round(accel, 2)  # floats might not hit exact boundary conditions without rounding
        self.safety.set_controls_allowed(controls_allowed)
        send = self.MIN_ACCEL <= accel <= self.MAX_ACCEL if controls_allowed else accel == 0
        self.assertEqual(send, self._tx(self._send_gas_brake_msg(self.NO_GAS, accel)), (controls_allowed, accel))

  def test_block_aeb(self):
    for controls_allowed in [True, False]:
      self.safety.set_controls_allowed(controls_allowed)
      for aeb_signals in ({"AEB_STATUS": 1}, {"AEB_PREPARE": 1}, {"AEB_BRAKING": 1}):
        values = {"GAS_COMMAND": self.NO_GAS, "ACCEL_COMMAND": 0, **aeb_signals}
        msg = self.packer.make_can_msg_safety("ACC_CONTROL", self.PT_BUS, values)
        self.assertFalse(self._tx(msg), msg=aeb_signals)
      self.assertTrue(self._tx(self._send_gas_brake_msg(self.NO_GAS, 0)))
class TestHondaBoschRadarlessSafetyBase(TestHondaBoschSafetyBase):
  """Base class for radarless Honda Bosch"""
  DBC = "honda_bosch_radarless_generated"

  PT_BUS = 0
  STEER_BUS = 0
  BUTTONS_BUS = 2  # camera controls ACC, need to send buttons on bus 2

  TX_MSGS = [[0xE4, 0], [0x296, 2], [0x33D, 0], [0x6CD5554, 0], [0xF31AA54, 0], [0x6CD5557, 0]]
  FWD_BLACKLISTED_ADDRS = {2: [0xE4, 0x33D, 0x6CD5554, 0xF31AA54, 0x6CD5557]}
  # STEERING_CONTROL, LANE_PATH, LKAS_HUD_2, HUD_OBJECTS
  RELAY_MALFUNCTION_ADDRS = {0: (0xE4, 0x33D, 0x6CD5554, 0xF31AA54, 0x6CD5557)}

  def test_buttons_fwd(self):
    # SCM_BUTTONS (0x296) forwards to the camera unless OP's replacement button stream is flowing
    # (engaged + a recent OP SCM_BUTTONS tx on the camera bus). The camera needs the message content
    # beyond the buttons, so the block fails safe back to forwarding when OP stops sending (e.g. it
    # refuses to engage even though the panda's button state machine allowed controls).
    self.safety.set_controls_allowed(False)
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x296))

    # engaged but OP not sending buttons: keep forwarding
    self.safety.set_controls_allowed(True)
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x296))

    # OP button stream flowing: block the stock buttons
    self.assertTrue(self._tx(self._button_msg(Btn.NONE, bus=2)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x296))

    # never blocked while disengaged
    self.safety.set_controls_allowed(False)
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x296))
    self.safety.set_controls_allowed(True)
    self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x296))

    # freshness decays after 10 stock button frames without an OP tx
    for _ in range(10):
      self._rx(self._button_msg(Btn.NONE, main_on=True))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x296))

    # still blocked with a single fresh count left (kills >0 vs >1 mutation)
    self.assertTrue(self._tx(self._button_msg(Btn.NONE, bus=2)))
    for _ in range(9):
      self._rx(self._button_msg(Btn.NONE, main_on=True))
    self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x296))


class TestHondaBoschRadarlessSafety(HondaPcmEnableBase, TestHondaBoschRadarlessSafetyBase):
  """
    Covers the Honda Bosch Radarless safety mode with stock longitudinal
  """
  SAFETY_PARAM = HondaSafetyFlags.RADARLESS
class TestHondaBoschRadarlessAltBrakeSafety(HondaPcmEnableBase, TestHondaBoschRadarlessSafetyBase, TestHondaBoschAltBrakeSafetyBase):
  """
    Covers the Honda Bosch Radarless safety mode with stock longitudinal and an alternate brake message
  """
  SAFETY_PARAM = HondaSafetyFlags.RADARLESS | HondaSafetyFlags.ALT_BRAKE
class TestHondaBoschRadarlessLongSafety(common.LongitudinalAccelSafetyTest, HondaButtonEnableBase,
                                        TestHondaBoschRadarlessSafetyBase):
  """
    Covers the Honda Bosch Radarless safety mode with longitudinal control
  """
  SAFETY_PARAM = HondaSafetyFlags.RADARLESS | HondaSafetyFlags.BOSCH_LONG

  TX_MSGS = [[0xE4, 0], [0x33D, 0], [0x1C8, 0], [0x30C, 0], [0x296, 2], [0x6CD5554, 0], [0xF31AA54, 0], [0x6CD5557, 0]]
  FWD_BLACKLISTED_ADDRS = {2: [0xE4, 0x33D, 0x1C8, 0x30C, 0x6CD5554, 0xF31AA54, 0x6CD5557]}
  RELAY_MALFUNCTION_ADDRS = {0: (0xE4, 0x1C8, 0x30C, 0x33D, 0x6CD5554, 0xF31AA54, 0x6CD5557)}

  def _accel_msg(self, accel):
    values = {
      "ACCEL_COMMAND": accel,
    }
    return self.packer.make_can_msg_safety("ACC_CONTROL", self.PT_BUS, values)

  def test_block_aeb(self):
    for controls_allowed in [True, False]:
      self.safety.set_controls_allowed(controls_allowed)
      for aeb_signals in ({"AEB_STATUS": 1}, {"AEB_PREPARE": 1}, {"AEB_BRAKING": 1}):
        values = {"ACCEL_COMMAND": 0, **aeb_signals}
        msg = self.packer.make_can_msg_safety("ACC_CONTROL", self.PT_BUS, values)
        self.assertFalse(self._tx(msg), msg=aeb_signals)
      self.assertTrue(self._tx(self._accel_msg(0)))

  # Longitudinal doesn't need to send buttons
  def test_spam_cancel_safety_check(self):
    pass


class TestHondaBoschRadarlessLongNoEngineDataMsgSafety(TestHondaBoschRadarlessLongSafety):
  """
    Covers the Honda Bosch Radarless safety mode with longitudinal control and no engine_data message
  """

  SAFETY_PARAM = HondaSafetyFlags.RADARLESS | HondaSafetyFlags.BOSCH_LONG | HondaSafetyFlags.NO_ENGINE_DATA_MSG

  def _rx_check_builders(self):
    # ABS_SENSOR movement uses raw wheel bytes; skip 0x20E in the generic padding test
    return [(i, m, b) for i, m, b in super()._rx_check_builders() if m.addr != 0x20E]

  def test_abs_sensor_dedup(self):
    # repeated ABS_SENSOR with the same counter/checksum must not re-sample movement
    self._abs_tick = 0
    self._abs_counter = 0
    self.assertFalse(self.safety.get_vehicle_moving())
    msg = self._speed_msg(4)
    self.assertTrue(self._rx(msg))
    self.assertTrue(self.safety.get_vehicle_moving())
    self.assertTrue(self._rx(msg))
    self.assertTrue(self.safety.get_vehicle_moving())

  def _abs_msg(self, fl=0, fr=0, rl=0, rr=0):
    self._abs_counter = (getattr(self, "_abs_counter", 0) + 1) % 4
    return self.packer.make_can_msg_safety("ABS_SENSOR", self.PT_BUS, {
      "ABS_SENSOR_FL": fl,
      "ABS_SENSOR_FR": fr,
      "ABS_SENSOR_RL": rl,
      "ABS_SENSOR_RR": rr,
      "COUNTER": self._abs_counter,
    })

  def test_vehicle_moving_any_wheel(self):
    # each raw wheel byte independently drives movement on ABS_SENSOR cars
    for fl, fr, rl, rr in ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1)):
      self.safety.init_tests()
      self._abs_counter = 0
      self.assertTrue(self._rx(self._abs_msg(0, 0, 0, 0)))
      self.assertTrue(self._rx(self._abs_msg(0, 0, 0, 0)))
      self.assertFalse(self.safety.get_vehicle_moving())
      self.assertTrue(self._rx(self._abs_msg(fl, fr, rl, rr)))
      self.assertTrue(self.safety.get_vehicle_moving(), (fl, fr, rl, rr))

  def _abs_sensor_packet(self, counter: int, fl: int, fr: int, rl: int, rr: int, checksum_nibble: int | None = None):
    template = self.packer.make_can_msg_safety("ABS_SENSOR", self.PT_BUS, {
      "ABS_SENSOR_FL": fl,
      "ABS_SENSOR_FR": fr,
      "ABS_SENSOR_RL": rl,
      "ABS_SENSOR_RR": rr,
      "COUNTER": counter,
    })
    dat = bytearray(bytes(template[0].data)[:8])
    if checksum_nibble is not None:
      dat[7] = (dat[7] & 0xF0) | (checksum_nibble & 0xF)
    return libsafety_py.make_CANPacket(0x20E, self.PT_BUS, bytes(dat))

  def test_abs_sensor_same_counter_different_checksum(self):
    # the dedup key folds counter and checksum; reusing only one half must not suppress a new movement sample
    self.safety.init_tests()
    self.assertTrue(self._rx(self._abs_sensor_packet(0, 0, 0, 0, 0)))
    self.assertFalse(self.safety.get_vehicle_moving())
    self.assertTrue(self._rx(self._abs_sensor_packet(1, 1, 0, 0, 0)))
    self.assertTrue(self.safety.get_vehicle_moving())
    self.assertTrue(self._rx(self._abs_sensor_packet(2, 0, 0, 0, 0)))
    self.assertTrue(self.safety.get_vehicle_moving())

  def test_vehicle_moving(self):
    # Brake disengage while moving uses ABS_SENSOR deltas, not XMISSION_SPEED bit semantics
    for steps in (1, 4):
      self._abs_tick = 0
      self._abs_counter = 0
      self._rx(self._speed_msg(0))
      self._rx(self._user_brake_msg(1))
      self.safety.set_controls_allowed(1)
      for _ in range(steps):
        self._rx(self._speed_msg(1))
      self._rx(self._user_brake_msg(1))
      self.assertFalse(self.safety.get_controls_allowed())

  # ABS_SENSOR values increase with movement. Change in sum of units per message approximates units of XMISSION_SPEED.
  def _speed_msg(self, speed):
    self._abs_tick = getattr(self, '_abs_tick', 0) + speed
    self._abs_counter = (getattr(self, '_abs_counter', 0) + 1) % 4
    values = {
      "ABS_SENSOR_FL": (self._abs_tick // 4) % 256,
      "ABS_SENSOR_FR": (self._abs_tick // 4) % 256,
      "ABS_SENSOR_RL": (self._abs_tick // 4) % 256,
      "ABS_SENSOR_RR": ((self._abs_tick // 4) + (self._abs_tick % 4)) % 256,
      "COUNTER": self._abs_counter,
    }
    return self.packer.make_can_msg_safety("ABS_SENSOR", self.PT_BUS, values)


class TestHondaBoschCANFDSafetyBase(TestHondaBoschSafetyBase):
  """Base class for CANFD Honda Bosch"""
  DBC = "honda_common_canfd_generated"

  PT_BUS = 0
  STEER_BUS = 0
  BUTTONS_BUS = 0

  TX_MSGS = [[0xE4, 0], [0x296, 0], [0x296, 2], [0x33D, 0]]
  FWD_BLACKLISTED_ADDRS = {2: [0xE4, 0x33D]}
  RELAY_MALFUNCTION_ADDRS = {0: (0xE4, 0x33D)}

  def test_buttons_fwd(self):
    # SCM_BUTTONS (0x296) forwards to the camera unless OP's replacement button stream is flowing
    # (engaged + a recent OP SCM_BUTTONS tx on the camera bus); see the radarless variant of this test
    self.safety.set_controls_allowed(True)
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x296))

    self.assertTrue(self._tx(self._button_msg(Btn.NONE, bus=2)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x296))

    self.safety.set_controls_allowed(False)
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x296))

    self.safety.set_controls_allowed(True)
    for _ in range(10):
      self._rx(self._button_msg(Btn.NONE, main_on=True))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x296))

    self.assertTrue(self._tx(self._button_msg(Btn.NONE, bus=2)))
    for _ in range(9):
      self._rx(self._button_msg(Btn.NONE, main_on=True))
    self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x296))

  def test_fwd_hook_scm_block_requires_pt_bus_and_addr(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._button_msg(Btn.NONE, bus=2)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x296))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x295))
    # engaged with a fresh OP stream, but not the PT bus / SCM addr pair that gets blocked
    self.safety.safety_fwd_hook(1, 0x296)

  def test_radar_diag_response_fwd(self):
    # the radar's UDS responses (0x18DAF1B0) never forward to the camera: the radar disable handshake
    # happens after the relay is open on CAN FD
    self.safety.set_controls_allowed(False)
    self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x18DAF1B0))
    self.safety.set_controls_allowed(True)
    self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x18DAF1B0))

  def test_buttons_tx_camera_bus(self):
    # Buttons to the camera (bus 2): cancel-only while disengaged, any button while engaged
    # (OP takes over SCM_BUTTONS towards the camera when engaged)
    self.safety.set_controls_allowed(0)
    self.assertTrue(self._tx(self._button_msg(Btn.CANCEL, bus=2)))
    self.assertFalse(self._tx(self._button_msg(Btn.RESUME, bus=2)))
    self.assertFalse(self._tx(self._button_msg(Btn.SET, bus=2)))
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._tx(self._button_msg(Btn.NONE, bus=2)))
    self.assertTrue(self._tx(self._button_msg(Btn.RESUME, bus=2)))

  def test_spam_cancel_safety_check(self):
    super().test_spam_cancel_safety_check()
    # CAN FD routes cancel-only checks to the camera bus as well as the PT buttons bus
    self.safety.set_controls_allowed(0)
    self.assertTrue(self._tx(self._button_msg(Btn.CANCEL, bus=2)))
    self.assertFalse(self._tx(self._button_msg(Btn.RESUME, bus=2)))
    self.assertTrue(self._tx(self._button_msg(Btn.CANCEL, bus=0)))
    self.assertFalse(self._tx(self._button_msg(Btn.RESUME, bus=0)))

  def test_cancel_spam_skips_non_buttons_bus(self):
    # Bus 1 is neither PT buttons nor the CAN-FD camera bus
    self.safety.set_controls_allowed(0)
    resume = libsafety_py.make_CANPacket(0x296, 1, bytes([Btn.RESUME << 5, 0, 0, 0]))
    self.assertTrue(self.safety.safety_test_tx_hook(resume))
    cancel = libsafety_py.make_CANPacket(0x296, 2, bytes([Btn.CANCEL << 5, 0, 0, 0]))
    self.assertTrue(self.safety.safety_test_tx_hook(cancel))
    resume_bus2 = libsafety_py.make_CANPacket(0x296, 2, bytes([Btn.RESUME << 5, 0, 0, 0]))
    self.assertFalse(self.safety.safety_test_tx_hook(resume_bus2))


class TestHondaBoschCANFDRadarVisionSafety(HondaPcmEnableBase, TestHondaBoschCANFDSafetyBase):
  """
    Covers CAN-FD RadarVision stock ACC: only STEERING_CONTROL on bus 0 (panda-delayed bypass)
  """
  SAFETY_PARAM = HondaSafetyFlags.BOSCH_CANFD | HondaSafetyFlags.BOSCH_PT_STEER_BYPASS | HondaSafetyFlags.BOSCH_PT_STEER_BYPASS_BUS0
  TX_MSGS = [[0xE4, 0]]
  FWD_BLACKLISTED_ADDRS = {2: [0xE4]}
  RELAY_MALFUNCTION_ADDRS = {0: (0xE4,)}

  def test_no_lkas_hud_tx(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("LKAS_HUD", 0, {})))

  def test_buttons_fwd(self):
    # Steer-only: OP never TXes SCM_BUTTONS, so stock forwarding on bus 0 is unchanged
    self.safety.set_controls_allowed(True)
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x296))
    self.assertFalse(self._tx(self._button_msg(Btn.NONE, bus=2)))

  def test_fwd_hook_scm_block_requires_pt_bus_and_addr(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._button_msg(Btn.NONE, bus=2)))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x295))

  def test_buttons_tx_camera_bus(self):
    self.safety.set_controls_allowed(0)
    self.assertFalse(self._tx(self._button_msg(Btn.CANCEL, bus=2)))
    self.assertFalse(self._tx(self._button_msg(Btn.RESUME, bus=2)))
    self.safety.set_controls_allowed(1)
    self.assertFalse(self._tx(self._button_msg(Btn.NONE, bus=2)))

  def test_spam_cancel_safety_check(self):
    self.safety.set_controls_allowed(0)
    self.assertFalse(self._tx(self._button_msg(Btn.CANCEL, bus=self.BUTTONS_BUS)))
    self.assertFalse(self._tx(self._button_msg(Btn.RESUME, bus=self.BUTTONS_BUS)))
    self.assertFalse(self._tx(self._button_msg(Btn.CANCEL, bus=2)))

  def test_cancel_spam_skips_non_buttons_bus(self):
    # Hook-only (mutation baseline): same cancel-spam rules as stock CAN-FD on the buttons buses.
    self.safety.set_controls_allowed(0)
    resume = libsafety_py.make_CANPacket(0x296, 1, bytes([Btn.RESUME << 5, 0, 0, 0]))
    self.assertTrue(self.safety.safety_test_tx_hook(resume))
    cancel = libsafety_py.make_CANPacket(0x296, 2, bytes([Btn.CANCEL << 5, 0, 0, 0]))
    self.assertTrue(self.safety.safety_test_tx_hook(cancel))
    resume_bus2 = libsafety_py.make_CANPacket(0x296, 2, bytes([Btn.RESUME << 5, 0, 0, 0]))
    self.assertFalse(self.safety.safety_test_tx_hook(resume_bus2))
    # Allowlist: steer-only mode never TXes SCM_BUTTONS on any bus.
    self.assertFalse(self._tx(self._button_msg(Btn.CANCEL, bus=1)))
    self.assertFalse(self._tx(self._button_msg(Btn.CANCEL, bus=2)))


class TestHondaBoschCANFDSafety(HondaPcmEnableBase, TestHondaBoschCANFDSafetyBase):
  """
    Covers the Honda Bosch CANFD safety mode with stock longitudinal
  """
  SAFETY_PARAM = HondaSafetyFlags.BOSCH_CANFD
class TestHondaBoschCANFDAltBrakeSafety(HondaPcmEnableBase, TestHondaBoschCANFDSafetyBase, TestHondaBoschAltBrakeSafetyBase):
  """
    Covers the Honda Bosch CANFD safety mode with stock longitudinal and an alternate brake message
  """
  SAFETY_PARAM = HondaSafetyFlags.BOSCH_CANFD | HondaSafetyFlags.ALT_BRAKE


class TestHondaBoschCANFDLongSafety(TestHondaBoschLongSafety, TestHondaBoschCANFDSafetyBase):
  """
    Covers the Honda Bosch CANFD safety mode with longitudinal control
  """

  DBC = "honda_common_canfd_generated"
  PT_BUS = 0
  STEER_BUS = 0
  BUTTONS_BUS = 0

  TX_MSGS = [[0xE4, 0], [0x1DF, 0], [0x1EF, 0], [0x30C, 0], [0x33D, 0], [0x39F, 0], [0x296, 2], [0x18DAB0F1, 0], [0x310, 0], [0x310, 2]]
  FWD_BLACKLISTED_ADDRS = {2: [0xE4, 0x1DF, 0x33D]}
  RELAY_MALFUNCTION_ADDRS = {0: (0xE4, 0x1DF, 0x33D)}  # STEERING_CONTROL / ACC_CONTROL / LKAS_HUD

  SAFETY_PARAM = HondaSafetyFlags.BOSCH_CANFD | HondaSafetyFlags.BOSCH_LONG

  def test_diagnostics(self):
    # CAN FD silences the radar from CarController after the relay opens, so exactly the extended
    # diagnostic session and the suppressed-response CommunicationControl disable are allowed too
    tester_present = libsafety_py.make_CANPacket(0x18DAB0F1, self.PT_BUS, b"\x02\x3E\x80\x00\x00\x00\x00\x00")
    self.assertTrue(self._tx(tester_present))
    ext_diag = libsafety_py.make_CANPacket(0x18DAB0F1, self.PT_BUS, b"\x02\x10\x03\x00\x00\x00\x00\x00")
    self.assertTrue(self._tx(ext_diag))
    comm_control_disable = libsafety_py.make_CANPacket(0x18DAB0F1, self.PT_BUS, b"\x03\x28\x83\x03\x00\x00\x00\x00")
    self.assertTrue(self._tx(comm_control_disable))

    # anything else stays blocked, including re-enabling the radar and non-zero trailing bytes
    comm_control_enable = libsafety_py.make_CANPacket(0x18DAB0F1, self.PT_BUS, b"\x03\x28\x80\x03\x00\x00\x00\x00")
    self.assertFalse(self._tx(comm_control_enable))
    not_tester_present = libsafety_py.make_CANPacket(0x18DAB0F1, self.PT_BUS, b"\x03\xAA\xAA\x00\x00\x00\x00\x00")
    self.assertFalse(self._tx(not_tester_present))
    trailing_bytes = libsafety_py.make_CANPacket(0x18DAB0F1, self.PT_BUS, b"\x02\x10\x03\x00\x00\x00\x00\x01")
    self.assertFalse(self._tx(trailing_bytes))
    trailing_byte_four = libsafety_py.make_CANPacket(0x18DAB0F1, self.PT_BUS, b"\x02\x10\x03\x00\x01\x00\x00\x00")
    self.assertFalse(self._tx(trailing_byte_four))


class TestHondaNidecHybridSafety(TestHondaNidecPcmSafety):
  """
    Covers the Honda Nidec safety mode with hybrid brake
  """

  BRAKE_SIG = "COMPUTER_BRAKE_HYBRID"
  DBC = "honda_clarity_hybrid_2018_can_generated"

  def setUp(self):
    self._safety_param_sp = HondaSafetyFlagsSP.NIDEC_HYBRID
    super().setUp()


if __name__ == "__main__":
  unittest.main()
