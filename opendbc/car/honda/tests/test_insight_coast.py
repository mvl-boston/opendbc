import os
import tempfile
import unittest
from unittest.mock import Mock, patch

from opendbc.car.honda.insight_coast import (MARGIN_STEP, MAX_COAST_MARGIN, MAX_SPEED_DEFICIT, SETTLE_TICKS,
                                            WIND_BOUNDS, WIND_LEARN_SPEED, InsightCoastEstimator)
from opendbc.car.honda.nidec_long_helpers import InsightCoastLog, update_insight_braking


def tick(model, i, measured=-0.7, offset=-0.014, coasting=True):
  return model.update(i * 2, coasting=coasting, pitch=-0.014, offset=offset, drag=0.1, measured=measured)


def allowance(model, i, **changes):
  data = dict(valid=True, speed=15., steer=0., pitch=-.014, offset=-.014, drag=.1, force=-.14, target=-.45)
  return model.entry_margin(2 * i, **(data | changes))


class TestInsightCoast(unittest.TestCase):
  def test_pitch_correction_and_first_sample(self):
    model = InsightCoastEstimator()
    for i in range(SETTLE_TICKS):
      self.assertAlmostEqual(tick(model, i), -0.451144)
    assert model.factor == 1.0 and model.samples == 0
    self.assertAlmostEqual(tick(model, SETTLE_TICKS), -0.451144)
    self.assertAlmostEqual(model.factor, 1 + 0.1 / WIND_LEARN_SPEED)
    tick(model, SETTLE_TICKS + 1, measured=-0.3)
    self.assertAlmostEqual(model.factor, 1.)
    assert model.samples == 2

  def test_interruptions_require_another_settling_period(self):
    cases = [{'coasting': False}, {'offset': float('nan')}, {'offset': 0.031}, {'measured': float('inf')}]
    for bad in cases:
      with self.subTest(**bad):
        model = InsightCoastEstimator()
        for i in range(SETTLE_TICKS):
          tick(model, i)
        assert tick(model, SETTLE_TICKS, **bad) is None
        for i in range(SETTLE_TICKS + 1, SETTLE_TICKS * 2 + 1):
          tick(model, i)
        tick(model, SETTLE_TICKS * 2 + 2)  # skipped frame
        assert model.samples == 0 and model.factor == 1.

  def test_coast_factor_bounds(self):
    for measured, expected in [(-2., WIND_BOUNDS[1]), (0., WIND_BOUNDS[0])]:
      with self.subTest(measured=measured):
        model = InsightCoastEstimator()
        for i in range(25000):
          tick(model, i, measured=measured)
        assert model.factor == expected

  def test_error_summary_includes_only_settled_samples_and_resets(self):
    model = InsightCoastEstimator()
    for i in range(SETTLE_TICKS + 1):
      tick(model, i, measured=-0.55)
    tick(model, SETTLE_TICKS + 1, coasting=False)
    assert model.finish_event() == " settled_samples=1 mean_abs_error=0.0989"
    assert model.finish_event() == " settled_samples=0"

  def test_zero_force_is_inactive_gas(self):
    log = InsightCoastLog()
    assert log.update(0, True, False, 0., 14., 20., (0., 0., 0., 0.)).startswith("INSIGHT_COAST enter")
    assert "reason=gas" in log.update(2, True, False, 0.001, 14., 20., (0., 0., 0., 0.))

  def test_margin_only_changes_entry(self):
    model = InsightCoastEstimator()
    self.assertAlmostEqual(allowance(model, 0), MARGIN_STEP)
    for i in range(1, 30):
      margin = allowance(model, i)
    assert margin == MAX_COAST_MARGIN
    assert update_insight_braking(False, -.14, True)
    assert not update_insight_braking(False, -.14, True, coast_margin=margin)
    assert update_insight_braking(False, -.161, True, coast_margin=margin)
    assert not update_insight_braking(True, -1., False, coast_margin=margin)
    for force in (-1., -.14, -.04, -.02, -.019, 0., .1):
      assert update_insight_braking(True, force, True, coast_margin=margin) == update_insight_braking(True, force, True)

  def test_invalid_sample_clears_margin_and_reacquires_gradually(self):
    cases = [dict(valid=False), dict(speed=5.), dict(steer=-15.), dict(offset=.031),
             dict(pitch=float('inf')), dict(offset=float('nan')), dict(drag=-1.)]
    for bad in cases:
      with self.subTest(**bad):
        model = InsightCoastEstimator()
        for i in range(20):
          allowance(model, i)
        assert allowance(model, 20, **bad) == 0.
        assert allowance(model, 21) == MARGIN_STEP
        assert allowance(model, 23) == MARGIN_STEP

  def test_coast_fit_supplies_only_resistance_missing_from_propulsion_model(self):
    model = InsightCoastEstimator()
    target = -.59
    force = target + .45
    for i in range(30):
      margin = allowance(model, i, force=force, target=target)
    self.assertAlmostEqual(margin, .451144 - .45)
    # The same uncorrected pitch would predict less resistance than the propulsion model.
    assert allowance(model, 30, force=force, target=target, offset=0.) == 0.
    model.factor = 1.5
    for i in range(31, 60):
      margin = allowance(model, i, force=force, target=target)
    self.assertAlmostEqual(margin, .42658 + .24564 * 1.5 * .1 - .45)
    self.assertAlmostEqual(allowance(model, 60, force=force, target=target, speed=6.), margin / 2)
    self.assertAlmostEqual(allowance(model, 61, force=force, target=target, steer=12.5), margin / 2)

  def test_speed_feedback_ends_extra_coasting_without_a_timer(self):
    model = InsightCoastEstimator()
    for i in range(100):
      # The measured speed is falling as requested. There is no time limit.
      margin = allowance(model, i, speed=16. - i * .009)
      tick(model, i, measured=-.45)
    assert margin > 0.
    self.assertAlmostEqual(model.speed_deficit, 0., delta=1e-10)
    # Speed has stopped falling. Hand the decision back to the normal latch.
    for i in range(100, 112):
      margin = allowance(model, i, speed=16. - 99 * .009)
      tick(model, i, measured=0.)
    assert model.speed_deficit >= MAX_SPEED_DEFICIT and margin == 0.
    assert update_insight_braking(False, -.14, True, coast_margin=margin)
    tick(model, 112, coasting=False)
    assert allowance(model, 113) == MARGIN_STEP and model.speed_deficit == 0.


class TestInsightCoastController(unittest.TestCase):
  def setUp(self):
    # These checks use the full branch's Params and Honda interface.
    try:
      from openpilot.common.params import Params
    except ModuleNotFoundError as exc:
      if exc.name not in ("openpilot", "openpilot.common", "openpilot.common.params"):
        raise
      self.skipTest("Controller integration needs the companion openpilot checkout")
    directory = tempfile.TemporaryDirectory()
    self.addCleanup(directory.cleanup)
    override = patch.dict(os.environ, PARAMS_ROOT=directory.name)
    override.start()
    self.addCleanup(override.stop)
    self.params = Params()

  def test_saved_wind_cannot_seed_coast_and_commands_outside_transition_match(self):
    from opendbc.car import structs
    from opendbc.car.honda.interface import CarInterface
    from opendbc.car.honda.tests.test_insight_atm import eps, startup

    self.params.put("HondaWindFactorParams", 2.358, block=True)
    pair = [CarInterface(*startup([eps()], alpha=True)) for _ in range(2)]
    for ci in pair:
      ci.CC.param_writer.put_many = Mock()
      assert ci.CC.insight_coast.factor == 1.
      self.assertAlmostEqual(ci.CC.windfactor, 2.358)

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

  def test_brake_request_standard_gas(self):
    self.check_packed_request(False)

  def test_brake_request_signed_gas(self):
    self.check_packed_request(True)

  def check_packed_request(self, signed):
    from opendbc.can import CANParser
    from opendbc.car import Bus, structs
    from opendbc.car.honda.interface import CarInterface
    from opendbc.car.honda.tests.test_insight_atm import INSIGHT, eps, startup
    from opendbc.car.honda.values import DBC

    controllers = [CarInterface(*startup([eps()], alpha=True, InsightGasOffsetDriveEnabled=int(signed))) for _ in range(2)]
    parsers = [CANParser(DBC[INSIGHT][Bus.pt], [("ACC_CONTROL", 0)], 1) for _ in controllers]
    for ci in controllers:
      ci.CC.param_writer.put_many = Mock()
      ci.CC.gasalpha = .4
      ci.CC.insight_gas_offset_panda_ready = ci.CC.insight_gas_offset_panda_authority = signed

    def step(target, calibrated=True):
      results = []
      for ci, parser, corrected in zip(controllers, parsers, (False, calibrated), strict=True):
        control = structs.CarControl.new_message(enabled=True, longActive=True, orientationNED=[0., -.014, 0.])
        control.insightPitchValid, control.insightPitchOffset = corrected, -.014
        control.actuators.longControlState = "pid"
        control.actuators.accel = target
        for _ in range(2):
          now = (ci.CC.frame + 1) * 10_000_000
          state, _ = ci.update([(now, [])])
          state.canValid, state.vEgo, state.aEgo, state.standstill = True, 13.4, target, False
          state.gasPressed = state.brakePressed = state.stockAeb = state.brakeHoldActive = state.parkingBrake = False
          ci.CS.lowspeed_source = 48.
          _, frames = ci.apply(control.as_reader(), structs.CarControlSP(), now)
          acc = [m for m in frames if m[0] == 0x1df and m[2] == 1]
          if acc:
            parser.update([(now, acc)])
            results.append(dict(parser.vl["ACC_CONTROL"]))
      assert len(results) == 2
      assert all(msg["BRAKE_REQUEST"] == msg["BRAKE_LIGHTS"] for msg in results)
      assert results[0]["GAS_COMMAND"] == results[1]["GAS_COMMAND"]
      assert results[0]["ACCEL_COMMAND"] == results[1]["ACCEL_COMMAND"]
      self.assertAlmostEqual(results[0]["ACCEL_COMMAND"], target, delta=.005)
      return results

    for _ in range(25):
      step(0.)
    original, adjusted = step(-.45)
    assert original["BRAKE_REQUEST"] and not adjusted["BRAKE_REQUEST"]
    assert original["GAS_COMMAND"] == adjusted["GAS_COMMAND"] == -30000
    assert all(frame["BRAKE_REQUEST"] for frame in step(-.45, calibrated=False))
    for _ in range(25):
      step(0.)
    assert all(frame["BRAKE_REQUEST"] for frame in step(-1.5))
    assert all(frame["BRAKE_REQUEST"] for frame in step(-.45))
    assert not any(frame["BRAKE_REQUEST"] for frame in step(0.))
