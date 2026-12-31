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

  def test_headroom_scales_cap(self):
    lat_cap = las.LAT_SLOW_HEADROOM * 2.0
    a = las.required_long_accel_for_point(20.0, 50.0, 20.0, 4.0, lat_cap)
    b = las.required_long_accel_for_point(20.0, 50.0, 20.0, 4.0, 1.8)
    self.assertIsNotNone(a)
    self.assertIsNotNone(b)
    assert a is not None and b is not None
    self.assertAlmostEqual(a, b)

  def test_near_point_decel_is_sized_over_the_preview_time(self):
    # 13% over the cap 1.5 m ahead needs ~6% less speed: a gentle decel, not the floor.
    v_ego = 16.0
    lat_cap = 1.0
    a = las.required_long_accel_for_point(v_ego, 1.5, v_ego, 1.13 * lat_cap, lat_cap)
    assert a is not None
    v_tgt = v_ego * math.sqrt(1.0 / 1.13)
    self.assertAlmostEqual(a, (v_tgt * v_tgt - v_ego * v_ego) / (2.0 * v_ego * las.LAT_SLOW_MIN_PREVIEW_S))
    self.assertGreater(a, 0.6 * las.LAT_SLOW_DECEL_FLOOR)

  def test_far_point_decel_uses_its_own_distance(self):
    v_ego = 16.0
    d = 3.0 * v_ego * las.LAT_SLOW_MIN_PREVIEW_S
    a = las.required_long_accel_for_point(v_ego, d, v_ego, 2.0, 1.0)
    assert a is not None
    self.assertAlmostEqual(a, (0.5 * v_ego * v_ego - v_ego * v_ego) / (2.0 * d))

  def test_marginal_excess_in_the_curve_does_not_hit_the_floor(self):
    # Already in a steady curve 10% over the headroom target: every plan point is over by the same margin.
    v = 16.0
    max_lat = 1.0
    t = [0.1, 0.5, 1.0, 2.0, 4.0]
    yaw_rate = 1.1 * las.LAT_SLOW_HEADROOM * max_lat / v
    model = las.fake_model(t, [v * ti for ti in t], [v] * len(t), [yaw_rate] * len(t))
    cap = las.raw_accel_cap_from_model(model, v, max_lat)
    assert cap is not None
    self.assertLess(cap, las.LAT_SLOW_DECEL_ACTIVATE)
    self.assertGreater(cap, 0.5 * las.LAT_SLOW_DECEL_FLOOR)

  def test_large_excess_near_still_hits_the_floor(self):
    v = 16.0
    model = las.fake_model([0.5], [8.0], [v], [2.0 / v])
    self.assertEqual(las.raw_accel_cap_from_model(model, v, 1.0), las.LAT_SLOW_DECEL_FLOOR)

  def test_lat_slow_min_speed_zero_offset_is_cruise_set_speed(self):
    v_set = 65.0 * CV.MPH_TO_MS
    min_speed = las.lat_slow_min_speed_mps(v_set, 0.0, False)
    self.assertIsNotNone(min_speed)
    assert min_speed is not None
    self.assertAlmostEqual(min_speed, v_set)

  def test_lat_slow_min_speed_zero_offset_without_cruise_is_disabled(self):
    self.assertIsNone(las.lat_slow_min_speed_mps(0.0, 0.0, False))

  def test_lat_slow_min_speed_from_set_minus_offset_mph(self):
    v_set = 65.0 * CV.MPH_TO_MS
    min_speed = las.lat_slow_min_speed_mps(v_set, 10.0, False)
    self.assertIsNotNone(min_speed)
    assert min_speed is not None
    self.assertAlmostEqual(min_speed, 55.0 * CV.MPH_TO_MS)

  def test_lat_slow_min_speed_from_set_minus_offset_kph(self):
    v_set = 100.0 * CV.KPH_TO_MS
    min_speed = las.lat_slow_min_speed_mps(v_set, 15.0, True)
    self.assertIsNotNone(min_speed)
    assert min_speed is not None
    self.assertAlmostEqual(min_speed, 85.0 * CV.KPH_TO_MS)


if __name__ == "__main__":
  unittest.main()