"""Regression for Bosch inactive/override observations below the set speed.

The production Honda controller already depends on openpilot Params; skip in
standalone opendbc installs without that integration, never mock the controller.
"""
from unittest.mock import Mock

import pytest

pytest.importorskip('openpilot.common.params')

from opendbc.car import structs, gen_empty_fingerprint
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR


@pytest.mark.parametrize('long_state,gas_pressed,brake_pressed,speed,error', [
  ('off', False, False, 15., 0.),
  ('stopping', False, False, 15., 0.),
  ('pid', True, False, 15., 1.),
  ('pid', False, True, 15., 1.),
  ('pid', False, False, 0., 1.),
  ('pid', False, False, 15., 0.),
  ('pid', False, False, 15., .5),
])
def test_bosch_wind_learning_requires_valid_observation(tmp_path, monkeypatch, long_state, gas_pressed, brake_pressed, speed, error):
  monkeypatch.setenv('PARAMS_ROOT', str(tmp_path / 'params'))
  fp = gen_empty_fingerprint()
  cp = CarInterface.get_params(CAR.HONDA_INSIGHT, fp, [], False, False, False)
  sp = CarInterface.get_params_sp(cp, CAR.HONDA_INSIGHT, fp, [], False, False, False)
  cp.openpilotLongitudinalControl = True
  ci = CarInterface(cp, sp)
  ci.CC.param_writer.put_many = Mock()
  state, _ = ci.update([])
  state.canValid, state.standstill = True, speed == 0.
  state.vEgo, state.aEgo = speed, -error
  state.cruiseState.speed = 30.
  state.gasPressed, state.brakePressed = gas_pressed, brake_pressed
  command = structs.CarControl.new_message(enabled=True, longActive=long_state == 'pid', orientationNED=[0., 0., 0.])
  command.actuators.longControlState = long_state
  before = ci.CC.windfactor
  # Constructing CAN messages does not transmit them.
  for _ in range(32):
    ci.apply(command.as_reader(), structs.CarControlSP(), 0)
  eligible = long_state == 'pid' and not gas_pressed and not brake_pressed and speed > 0 and error != 0
  if eligible:
    assert ci.CC.windfactor > before
  else:
    assert ci.CC.windfactor == before


def _insight(tmp_path, monkeypatch, signed=False):
  from opendbc.car.honda.tests.insight_helpers import eps, startup

  monkeypatch.setenv('PARAMS_ROOT', str(tmp_path / 'params'))
  ci = CarInterface(*startup([eps()], alpha=True, InsightGasOffsetDriveEnabled=int(signed)))
  ci.CC.param_writer.put_many = Mock()
  ci.CC.insight_gas_offset_panda_ready = ci.CC.insight_gas_offset_panda_authority = signed
  return ci


def _acc_tick(ci, accel, measured, *, enabled=True, active=True, pitch=0., **changes):
  command = structs.CarControl.new_message(enabled=enabled, longActive=active, orientationNED=[] if pitch is None else [0., pitch, 0.])
  command.actuators.longControlState = 'pid'
  command.actuators.accel = accel
  messages = []
  for _ in range(2):
    now = (ci.CC.frame + 1) * 10_000_000
    state, _ = ci.update([(now, [])])
    state.vEgo, state.aEgo, state.cruiseState.speed = 15., measured, 30.
    state.canValid, state.standstill = True, False
    state.gasPressed = state.brakePressed = state.stockAeb = state.brakeHoldActive = state.parkingBrake = False
    for key, value in changes.items():
      setattr(state, key, value)
    ci.CS.lowspeed_source = 54.
    _, frames = ci.apply(command.as_reader(), structs.CarControlSP(), now)
    messages.extend(data for address, data, _ in frames if address == 0x1df)
  assert len(messages) <= 1
  return int.from_bytes(messages[0][:2], 'big', signed=True) if messages else None


@pytest.mark.parametrize('signed', [False, True])
def test_insight_brake_latch_and_coast_cannot_train_wind(tmp_path, monkeypatch, signed):
  ci = _insight(tmp_path, monkeypatch, signed)
  before = ci.CC.windfactor
  # No driver brake pedal. Exercise positive and negative acceleration errors,
  # including the same pedal force on the two sides of the hysteresis latch.
  for accel, measured, braking in [(-.14, -.5, False), (-.5, -1., True), (-.14, .1, True), (-.07, -.4, False)]:
    assert _acc_tick(ci, accel, measured) == -30000
    assert ci.CC.insight_braking == braking
    assert ci.CC.windfactor == before


@pytest.mark.parametrize('invalid', [
  dict(canValid=False), dict(standstill=True), dict(stockAeb=True), dict(brakeHoldActive=True), dict(parkingBrake=True),
  dict(gasPressed=True), dict(brakePressed=True), dict(active=False), dict(enabled=False),
  dict(pitch=None), dict(pitch=float('nan')), dict(pitch=float('inf')), dict(measured=float('nan')), dict(measured=float('inf')),
])
def test_insight_invalid_samples_do_not_teach_wind(tmp_path, monkeypatch, invalid):
  ci = _insight(tmp_path, monkeypatch)
  before = ci.CC.windfactor
  _acc_tick(ci, .5, **(dict(measured=-.1) | invalid))
  assert ci.CC.windfactor == before
  for _ in range(15):
    assert _acc_tick(ci, .5, -.1) > 0
  assert ci.CC.windfactor > before


def test_insight_signed_wind_uses_packed_positive_gas(tmp_path, monkeypatch):
  ci = _insight(tmp_path, monkeypatch, True)
  before = ci.CC.windfactor
  ci.CC.insight_gas_offset_panda_ready = False
  assert _acc_tick(ci, 1., 0.) is None
  ci.CC.insight_gas_offset_panda_ready = True
  ci.CC.insight_gas_offset_panda_authority = False
  assert _acc_tick(ci, 1., 0.) > 0
  assert ci.CC.windfactor == before
  ci.CC.insight_gas_offset_panda_authority = True
  ci.CC.bosch_last_gas = 0.
  for expected in (-68, -8):
    assert _acc_tick(ci, 1., 0.) == expected
    assert ci.CC.windfactor == before
  assert _acc_tick(ci, 1., 0.) == 52
  assert ci.CC.windfactor == before
  for _ in range(13):
    assert _acc_tick(ci, 1., 0.) > 0
  assert ci.CC.windfactor > before


def test_insight_positive_demand_with_zero_packed_gas_cannot_train_wind(tmp_path, monkeypatch):
  ci = _insight(tmp_path, monkeypatch)
  before = ci.CC.windfactor
  ci.CC.gasfactor = .01
  assert _acc_tick(ci, -.06, -.5) == 0
  assert sum(ci.CC.insight_coast_parts) > 0.
  assert ci.CC.windfactor == before


def test_insight_governor_and_saturation_still_limit_learning(tmp_path, monkeypatch):
  ci = _insight(tmp_path, monkeypatch)
  before = ci.CC.windfactor
  for _ in range(16):
    assert _acc_tick(ci, .5, 0., vEgo=29.) > 0
  assert ci.CC.windfactor == before
  assert _acc_tick(ci, 2., 0.) > 0
  assert ci.CC.windfactor == before
  assert _acc_tick(ci, 2., 2.5) > 0
  assert ci.CC.windfactor < before


@pytest.mark.parametrize('signed, ceiling', [(True, 1472), (False, 1600)])
def test_insight_actual_gas_limit_not_force_limit(tmp_path, monkeypatch, signed, ceiling):
  ci = _insight(tmp_path, monkeypatch, signed)
  ci.CC.gasfactor = 2.5
  ci.CC.bosch_last_gas = 1600.
  before = ci.CC.windfactor
  for _ in range(22):
    assert _acc_tick(ci, 1., 0.) == ceiling
    assert 0. < sum(ci.CC.insight_coast_parts) < 2.
  assert ci.CC.windfactor == before
  assert _acc_tick(ci, 1., 1.5) == ceiling
  assert ci.CC.windfactor < before


@pytest.mark.parametrize('interruption', ['brake', 'camera', 'no_send', 'authority', 'driver', 'signed'])
def test_insight_waits_for_new_propulsion_history(tmp_path, monkeypatch, interruption):
  ci = _insight(tmp_path, monkeypatch, True)
  for _ in range(20):
    _acc_tick(ci, .5, 0.)
  before = ci.CC.windfactor
  if interruption == 'brake':
    assert _acc_tick(ci, -1., 0.) == -30000
  elif interruption == 'camera':
    _acc_tick(ci, .5, 0., pitch=None)
  elif interruption == 'no_send':
    ci.CC.insight_gas_offset_panda_ready = False
    assert _acc_tick(ci, .5, 0.) is None
    ci.CC.insight_gas_offset_panda_ready = True
  elif interruption == 'authority':
    ci.CC.insight_gas_offset_panda_authority = False
    _acc_tick(ci, .5, 0.)
    ci.CC.insight_gas_offset_panda_authority = True
  elif interruption == 'driver':
    _acc_tick(ci, .5, 0., gasPressed=True)
  else:
    assert -128 <= _acc_tick(ci, -.04, 0.) < 0
  assert ci.CC.windfactor == before
  ci.CC.bosch_last_gas = 500.
  # Bosch A declares 250 ms. The first 13 consecutive words span 240 ms.
  for _ in range(13):
    assert _acc_tick(ci, .5, 0.) > 0
    assert ci.CC.windfactor == before
  assert _acc_tick(ci, .5, 0.) > 0
  assert ci.CC.windfactor > before
