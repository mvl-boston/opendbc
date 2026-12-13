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
  active = long_state == 'pid'
  command = structs.CarControl.new_message(enabled=active, longActive=active)
  command.actuators.longControlState = long_state
  command.actuators.accel = .4
  before = ci.CC.windfactor
  # Allow a half second of positive gas. Stop on the first eligible 50 Hz tick.
  for i in range(51):
    now = (i + 1) * 10_000_000
    state, _ = ci.update([(now, [])])
    state.canValid, state.standstill = True, speed == 0.
    state.vEgo, state.aEgo = speed, command.actuators.accel - error
    state.cruiseState.speed = 30.
    state.gasPressed, state.brakePressed = gas_pressed, brake_pressed
    ci.apply(command.as_reader(), structs.CarControlSP(), now)
    if i < 50:
      assert ci.CC.windfactor == before
  eligible = long_state == 'pid' and not gas_pressed and not brake_pressed and speed > 0 and error != 0
  if eligible:
    assert ci.CC.windfactor > before
  else:
    assert ci.CC.windfactor == before


def test_insight_steady_wind_step_is_one_third_of_civic(tmp_path, monkeypatch):
  # Peter's #8 comparison, including the Insight's propulsion settling time.
  steps = {}
  for model in (CAR.HONDA_INSIGHT, CAR.HONDA_CIVIC_BOSCH):
    monkeypatch.setenv('PARAMS_ROOT', str(tmp_path / str(model)))
    fp = gen_empty_fingerprint()
    cp = CarInterface.get_params(model, fp, [], True, False, False)
    sp = CarInterface.get_params_sp(cp, model, fp, [], True, False, False)
    ci = CarInterface(cp, sp)
    ci.CC.param_writer.put_many = Mock()
    cc = structs.CarControl.new_message(enabled=True, longActive=True)
    cc.hudControl.setSpeed = 30.
    cc.actuators.longControlState = 'pid'
    cc.actuators.accel = .5
    for i in range(51):
      now = (i + 1) * 10_000_000
      cs, _ = ci.update([(now, [])])
      cs.canValid, cs.standstill, cs.vEgo, cs.aEgo = True, False, 15., 0.
      cs.cruiseState.speed = 0.
      before = ci.CC.windfactor
      ci.apply(cc.as_reader(), structs.CarControlSP(), now)
    steps[model] = ci.CC.windfactor / before - 1.
  assert steps[CAR.HONDA_INSIGHT] > 0.
  assert steps[CAR.HONDA_CIVIC_BOSCH] == pytest.approx(3. * steps[CAR.HONDA_INSIGHT])
