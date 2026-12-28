import math
import unittest

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.honda import lat_accel_slowdown as las


class TestLatAccelSlowdown(unittest.TestCase):
  def test_target_speed_scales_with_sqrt_lat_ratio(self):
    v_pred = 20.0
    lat_pred = 4.0
    lat_cap = 1.0
    a = las.required_long_accel_for_point(20.0, 50.0, v_pred, lat_pred, lat_cap)
    self.assertIsNotNone(a)
    assert a is not None
    v_tgt = max(v_pred * math.sqrt(lat_cap / lat_pred), las.LAT_SLOW_MIN_SPEED_MPS)
    self.assertAlmostEqual(a, (v_tgt * v_tgt - 20.0 * 20.0) / (2.0 * 50.0))

  def test_no_cap_when_lateral_below_headroom(self):
    model = las.fake_model([1.0], [40.0], [15.0], [0.01])
    cap = las.raw_accel_cap_from_model(model, 15.0, max_lat_mps2=2.0)
    self.assertIsNone(cap)

  def test_cap_when_model_predicts_hard_turn(self):
    # High yaw rate far ahead forces braking cap below activate threshold.
    model = las.fake_model([2.0], [30.0], [25.0], [0.35])
    cap = las.raw_accel_cap_from_model(model, 25.0, max_lat_mps2=1.0)
    self.assertIsNotNone(cap)
    assert cap is not None
    self.assertLessEqual(cap, las.LAT_SLOW_DECEL_ACTIVATE)
    self.assertGreaterEqual(cap, las.LAT_SLOW_DECEL_FLOOR)

  def test_rate_limit_and_min_with_plan(self):
    ctrl = las.LatAccelSlowdown(dt=0.1)
    harsh = las.fake_model([1.0], [10.0], [20.0], [0.5])
    raw = las.raw_accel_cap_from_model(harsh, 20.0, 1.0)
    self.assertIsNotNone(raw)
    assert raw is not None
    first = ctrl.update(harsh, 20.0, 1.0, plan_accel=0.5)
    self.assertGreater(first, las.LAT_SLOW_DECEL_FLOOR)
    self.assertLessEqual(first, 0.5)

  def test_rate_limit_converges_toward_raw_cap(self):
    ctrl = las.LatAccelSlowdown(dt=0.1)
    harsh = las.fake_model([1.0], [10.0], [20.0], [0.5])
    raw = las.raw_accel_cap_from_model(harsh, 20.0, 1.0)
    assert raw is not None
    for _ in range(50):
      out = ctrl.update(harsh, 20.0, 1.0, plan_accel=0.5)
    self.assertAlmostEqual(out, min(0.5, ctrl.cap_state))
    self.assertAlmostEqual(ctrl.cap_state, max(raw, las.LAT_SLOW_DECEL_FLOOR), delta=0.15)

  def test_legacy_steering_angle_params_rejected(self):
    table = las.load_max_lat_accel_table({"HondaLatAccelFactor30Params": 14.26}.get, default_mps2=2.8)
    self.assertAlmostEqual(table["30"], 2.8)

  def test_mild_bend_below_measured_max_does_not_cap(self):
    # ~2.3 m/s² lateral at 13 m/s: fine when max_lat reflects the car (~2.8), not default 2.2.
    yaw = 2.3 / 13.0
    model = las.fake_model([1.0], [8.0], [13.0], [yaw])
    self.assertIsNone(las.raw_accel_cap_from_model(model, 13.0, max_lat_mps2=2.8))

  def test_short_lookahead_uses_min_brake_distance(self):
    v = 13.0
    lat = 2.5
    lat_cap = 0.9 * 2.2
    a_2m = las.required_long_accel_for_point(v, 2.0, v, lat, lat_cap)
    a_brake = las.required_long_accel_for_point(v, 35.0, v, lat, lat_cap)
    assert a_2m is not None and a_brake is not None
    self.assertGreater(a_brake, a_2m)  # longer distance → gentler (less negative) decel
    self.assertGreater(a_2m, las.LAT_SLOW_DECEL_FLOOR + 0.2)  # old 0.5 m min pinned -1.0

  def test_learn_max_only_when_saturated(self):
    table = las.load_max_lat_accel_table({}.get, default_mps2=2.0)
    mph_bucket = "15"
    las.update_max_lat_accel_learned(
      table, v_ego_mps=15.0 * CV.MPH_TO_MS, steer_fraction=0.95, lat_accel_abs=2.5, learning_enabled=True,
    )
    self.assertGreaterEqual(table[mph_bucket], 2.5)
    before = table[mph_bucket]
    las.update_max_lat_accel_learned(
      table, v_ego_mps=15.0 * CV.MPH_TO_MS, steer_fraction=0.5, lat_accel_abs=2.5, learning_enabled=True,
    )
    self.assertLess(table[mph_bucket], before)
    self.assertGreaterEqual(table[mph_bucket], las.LAT_LEARN_MIN_MPS2)


if __name__ == "__main__":
  unittest.main()