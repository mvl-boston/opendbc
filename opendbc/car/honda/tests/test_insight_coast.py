from unittest.mock import Mock

import pytest

from opendbc.car.honda.insight_coast import InsightCoastEstimator, SETTLE_TICKS, WIND_BOUNDS, WIND_LEARN_SPEED
from opendbc.car.honda.nidec_long_helpers import InsightCoastLog


def tick(model, i, measured=-0.7, offset=-0.014, coasting=True):
  return model.update(i * 2, coasting=coasting, pitch=-0.014, offset=offset, drag=0.1, measured=measured)


def test_pitch_correction_and_first_sample():
  model = InsightCoastEstimator()
  for i in range(SETTLE_TICKS):
    assert tick(model, i) == pytest.approx(-0.451144)
  assert model.factor == 1.0 and model.samples == 0
  assert tick(model, SETTLE_TICKS) == pytest.approx(-0.451144)
  assert model.factor == pytest.approx(1 + 0.1 / WIND_LEARN_SPEED)
  tick(model, SETTLE_TICKS + 1, measured=-0.3)
  assert model.factor == pytest.approx(1.) and model.samples == 2


@pytest.mark.parametrize('bad', [{'coasting': False}, {'offset': float('nan')}, {'offset': 0.031}, {'measured': float('inf')}])
def test_interruptions_require_another_settling_period(bad):
  model = InsightCoastEstimator()
  for i in range(SETTLE_TICKS):
    tick(model, i)
  assert tick(model, SETTLE_TICKS, **bad) is None
  for i in range(SETTLE_TICKS + 1, SETTLE_TICKS * 2 + 1):
    tick(model, i)
  tick(model, SETTLE_TICKS * 2 + 2)  # skipped frame
  assert model.samples == 0 and model.factor == 1.


@pytest.mark.parametrize("measured, expected", [(-2., WIND_BOUNDS[1]), (0., WIND_BOUNDS[0])])
def test_coast_factor_bounds(measured, expected):
  model = InsightCoastEstimator()
  for i in range(25000):
    tick(model, i, measured=measured)
  assert model.factor == expected


def test_error_summary_includes_only_settled_samples_and_resets():
  model = InsightCoastEstimator()
  for i in range(SETTLE_TICKS + 1):
    tick(model, i, measured=-0.55)
  tick(model, SETTLE_TICKS + 1, coasting=False)
  assert model.finish_event() == " settled_samples=1 mean_abs_error=0.0989"
  assert model.finish_event() == " settled_samples=0"


def test_zero_force_is_inactive_gas():
  log = InsightCoastLog()
  assert log.update(0, True, False, 0., 14., 20., (0., 0., 0., 0.)).startswith("INSIGHT_COAST enter")
  assert "reason=gas" in log.update(2, True, False, 0.001, 14., 20., (0., 0., 0., 0.))


def test_coast_state_is_independent_of_saved_wind_and_acc_commands(tmp_path, monkeypatch):
  params = pytest.importorskip("openpilot.common.params")
  from opendbc.car import structs
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.tests.test_insight_atm import eps, startup

  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path))
  params.Params().put("HondaWindFactorParams", 2.358, block=True)
  pair = [CarInterface(*startup([eps()], alpha=True)) for _ in range(2)]
  for ci in pair:
    ci.CC.param_writer.put_many = Mock()
    assert ci.CC.insight_coast.factor == 1. and ci.CC.windfactor == pytest.approx(2.358)

  for i in range(200):
    outputs = []
    for valid, ci in zip((False, True), pair, strict=True):
      now = (i + 1) * 10_000_000
      state, _ = ci.update([(now, [])])
      state.canValid, state.vEgo, state.aEgo, state.standstill = True, 15., -0.5, False
      state.gasPressed = state.brakePressed = state.stockAeb = state.brakeHoldActive = state.parkingBrake = False
      cc = structs.CarControl.new_message(enabled=True, longActive=True, orientationNED=[0., -0.02, 0.])
      cc.insightPitchValid, cc.insightPitchOffset = valid, -0.014
      cc.actuators.longControlState = 'pid'
      cc.actuators.accel = 0.0 if i < 100 else (-1. if i < 160 else 0.7)
      cc.hudControl.setSpeed = 25.
      _, messages = ci.apply(cc.as_reader(), structs.CarControlSP(), now)
      outputs.append((messages, ci.CC.insight_braking, ci.CC._gas_learner_snapshot()))
    assert outputs[0] == outputs[1]
    if i == 99:
      settled = pair[1].CC.insight_coast.samples
      assert settled > 0
  assert pair[0].CC.insight_coast.samples == 0 and pair[1].CC.insight_coast.samples == settled
