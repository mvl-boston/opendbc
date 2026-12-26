import unittest

from opendbc.car.honda.nidec_long_helpers import DelayLine, NIDEC_HOLD_BRAKE_LO, NIDEC_LAUNCH_CRUISE_STATES, NIDEC_LAUNCH_GAS_FULL_ACCEL, \
                                                NIDEC_LAUNCH_LEAD_MIN_ACCEL, NIDEC_LAUNCH_PCM_SPEED_MS, NIDEC_LAUNCH_TEMPLATE_ACCEL, \
                                                nidec_brake_winddown_allows_gas, nidec_hybrid_pcm_speed_while_braking, nidec_launch_gas, \
                                                nidec_launch_lead, nidec_moving_winddown_cruise_states, nidec_plan_boost_trigger, \
                                                nidec_sng_cruise_states, nidec_speed_lead_mps, nidec_speed_channel_pinned, nidec_set_speed_governed


class TestNidecPlanBoostTrigger(unittest.TestCase):
  def test_rising_positive_plan_in_brake_tail_arms(self):
    self.assertTrue(nidec_plan_boost_trigger(0.04, True, 40, True))

  def test_standstill_mid_hold_never_arms(self):
    self.assertFalse(nidec_plan_boost_trigger(0.04, True, NIDEC_HOLD_BRAKE_LO, True, 0.0))
    self.assertFalse(nidec_plan_boost_trigger(-0.01, True, NIDEC_HOLD_BRAKE_LO, True, 0.0))

  def test_moving_heavy_brake_arms_with_positive_plan(self):
    self.assertTrue(nidec_plan_boost_trigger(0.5, True, 120, False, 5.0))
    self.assertFalse(nidec_plan_boost_trigger(-0.01, True, 120, False, 5.0))

  def test_stop_hold_needs_a_positive_plan(self):
    self.assertFalse(nidec_plan_boost_trigger(-0.01, True, 40, True))
    self.assertFalse(nidec_plan_boost_trigger(0.0, True, 40, True))

  def test_rolling_brake_release_arms_while_the_plan_is_still_negative(self):
    self.assertTrue(nidec_plan_boost_trigger(-0.4, True, 40, False))

  def test_never_without_brake_or_a_rising_plan(self):
    self.assertFalse(nidec_plan_boost_trigger(0.5, True, 0, False))
    self.assertFalse(nidec_plan_boost_trigger(0.5, False, 40, True))


class TestNidecSngCruiseStates(unittest.TestCase):
  def test_hold_sets_b3_only_at_standstill(self):
    st, x0, ramp = nidec_sng_cruise_states(NIDEC_HOLD_BRAKE_LO, 0, 0.0, True, True, False, 0)
    self.assertEqual(st, 8)
    self.assertEqual(x0, 0)
    self.assertEqual(ramp, 0)
    st2, _, _ = nidec_sng_cruise_states(NIDEC_HOLD_BRAKE_LO, 0, 0.0, True, False, False, 0)
    self.assertEqual(st2, 0)

  def test_ramp_starts_when_brake_bleeds_below_hold(self):
    st, x0, ramp = nidec_sng_cruise_states(70, NIDEC_HOLD_BRAKE_LO, 0.4, True, False, False, 0)
    self.assertEqual(st, 56)
    self.assertEqual(x0, 0)
    self.assertEqual(ramp, 2)

  def test_launch_after_hold_ramps_then_48(self):
    st, _, ramp = nidec_sng_cruise_states(70, NIDEC_HOLD_BRAKE_LO, 0.5, True, True, True, 0)
    self.assertEqual(st, 56)
    self.assertEqual(ramp, 2)
    st2, _, ramp2 = nidec_sng_cruise_states(20, 70, 0.5, True, False, True, ramp)
    self.assertEqual(st2, 56)
    self.assertEqual(ramp2, 1)
    st3, _, ramp3 = nidec_sng_cruise_states(0, 20, 0.6, True, False, True, ramp2)
    self.assertEqual(st3, 56)
    st4, _, ramp4 = nidec_sng_cruise_states(0, 0, 0.7, True, False, True, ramp3)
    self.assertEqual(st4, 48)
    self.assertEqual(ramp4, 0)

  def test_moving_cruise_clears(self):
    st, _, _ = nidec_sng_cruise_states(0, 0, 3.0, True, False, False, 0)
    self.assertEqual(st, 0)


class TestNidecMovingWinddown(unittest.TestCase):
  def test_gas_allowed_moving_with_brake_and_positive_plan(self):
    self.assertTrue(nidec_brake_winddown_allows_gas(120, 5.0, False, False, 0.6))
    self.assertFalse(nidec_brake_winddown_allows_gas(120, 5.0, False, False, 0.0))
    self.assertFalse(nidec_brake_winddown_allows_gas(120, 5.0, True, False, 0.6))

  def test_standstill_hold_blocks_heavy_brake_gas(self):
    self.assertFalse(nidec_brake_winddown_allows_gas(NIDEC_HOLD_BRAKE_LO, 0.0, True, False, 0.6))

  def test_moving_light_brake_sets_b4_b5(self):
    self.assertEqual(nidec_moving_winddown_cruise_states(40, 5.0, True, False, False, 0.5), 48)
    self.assertEqual(nidec_moving_winddown_cruise_states(40, 25.0, True, False, False, 0.5), 48)
    self.assertEqual(nidec_moving_winddown_cruise_states(0, 5.0, True, False, False, 0.5), 0)
    self.assertEqual(nidec_moving_winddown_cruise_states(40, 1.0, True, False, False, 0.5), 0)


class TestNidecHybridPcmSpeedBraking(unittest.TestCase):
  def test_zero_pcm_speed_unless_launch_flipover_bits(self):
    self.assertEqual(nidec_hybrid_pcm_speed_while_braking(50, 0, 20.0, 30.0), 0.0)
    self.assertEqual(nidec_hybrid_pcm_speed_while_braking(50, 8, 20.0, 30.0), 0.0)
    self.assertAlmostEqual(nidec_hybrid_pcm_speed_while_braking(50, NIDEC_LAUNCH_CRUISE_STATES, 20.0, 30.0), 30.0)
    self.assertAlmostEqual(nidec_hybrid_pcm_speed_while_braking(50, NIDEC_LAUNCH_CRUISE_STATES, 0.0, 30.0),
                           NIDEC_LAUNCH_PCM_SPEED_MS)
    self.assertAlmostEqual(nidec_hybrid_pcm_speed_while_braking(0, 0, 20.0, 30.0), 30.0)


class TestNidecLaunchFollowsPlan(unittest.TestCase):
  def test_template_plan_gets_the_learned_template(self):
    self.assertAlmostEqual(nidec_launch_lead(NIDEC_LAUNCH_TEMPLATE_ACCEL, 7.9, 2.0), 7.9)
    self.assertAlmostEqual(nidec_launch_gas(NIDEC_LAUNCH_TEMPLATE_ACCEL, 100.0, 198), 100.0)

  def test_gentle_plan_gets_less_lead_and_the_same_seed(self):
    self.assertAlmostEqual(nidec_launch_lead(NIDEC_LAUNCH_LEAD_MIN_ACCEL, 7.9, 2.0), 2.0)
    self.assertAlmostEqual(nidec_launch_lead(0.1, 7.9, 2.0), 2.0)
    self.assertAlmostEqual(nidec_launch_lead(0.45, 7.9, 2.0), 4.95)
    self.assertAlmostEqual(nidec_launch_gas(0.1, 100.0, 198), 100.0)

  def test_strong_plan_gets_more_seed_and_the_same_lead(self):
    self.assertAlmostEqual(nidec_launch_gas(NIDEC_LAUNCH_GAS_FULL_ACCEL, 100.0, 198), 198.0)
    self.assertAlmostEqual(nidec_launch_gas(2.0, 100.0, 198), 198.0)
    self.assertAlmostEqual(nidec_launch_gas(0.9, 100.0, 198), 149.0)
    self.assertAlmostEqual(nidec_launch_lead(2.0, 7.9, 2.0), 7.9)

  def test_never_past_the_learned_lead_or_below_the_learned_seed(self):
    for accel in (-0.5, 0.0, 0.2, 0.5, 1.0, 3.0):
      self.assertLessEqual(nidec_launch_lead(accel, 3.0, 9.0), 3.0)
      self.assertGreaterEqual(nidec_launch_gas(accel, 150.0, 198), 150.0)
      self.assertLessEqual(nidec_launch_gas(accel, 150.0, 198), 198.0)

  def test_monotonic_in_the_plan(self):
    plans = [i / 20 for i in range(41)]
    leads = [nidec_launch_lead(a, 7.9, 2.0) for a in plans]
    seeds = [nidec_launch_gas(a, 100.0, 198) for a in plans]
    self.assertEqual(leads, sorted(leads))
    self.assertEqual(seeds, sorted(seeds))


class TestNidecSpeedChannelPinned(unittest.TestCase):
  def test_positive_knee(self):
    self.assertTrue(nidec_speed_channel_pinned(11.0, 10.0))
    self.assertFalse(nidec_speed_channel_pinned(5.0, 7.0))

  def test_coast_floor_mirror(self):
    self.assertTrue(nidec_speed_channel_pinned(-3.0, 10.0))
    self.assertFalse(nidec_speed_channel_pinned(-2.0, 10.0))
    self.assertFalse(nidec_speed_channel_pinned(0.0, 10.0))

  def test_crv_coast_growth_case_from_route_25(self):
    # CR-V 2015 route a6354c3dcf16e7cf/25: plan -0.5 m/s2 on a -0.45 coast floor. The undershoot is
    # permanent and err*accel is positive growth; it must be read as pinned once the lead is past
    # the coast knee, which with the default factor (4) it is not and with a grown one (6) it is.
    accel_lag = -0.5
    self.assertFalse(nidec_speed_channel_pinned(4.0 * accel_lag, 10.0))
    self.assertTrue(nidec_speed_channel_pinned(6.0 * accel_lag, 10.0))


class TestDelayLine(unittest.TestCase):
  def test_returns_value_from_delay_ago(self):
    line = DelayLine(0.25, 0.01)
    self.assertEqual(line.frames, 25)
    out = [line.push(float(i)) for i in range(1, 60)]
    self.assertEqual(out[:25], [0.0] * 25)
    self.assertEqual(out[25], 1.0)
    self.assertEqual(out[58], 34.0)

  def test_half_rate_line_spans_the_same_time(self):
    self.assertEqual(DelayLine(0.25, 0.02).frames, 12)
    self.assertEqual(DelayLine(0.15, 0.02).frames, 8)

  def test_zero_delay_is_passthrough(self):
    line = DelayLine(0.0, 0.01)
    self.assertEqual(line.push(3.0), 3.0)
    self.assertEqual(line.push(-1.0), -1.0)

  def test_reset_fills_history(self):
    line = DelayLine(0.05, 0.01)
    for i in range(10):
      line.push(float(i))
    line.reset(-0.7)
    self.assertEqual([line.push(1.0) for _ in range(5)], [-0.7] * 5)
    self.assertEqual(line.push(1.0), 1.0)

  def test_tuple_values(self):
    line = DelayLine(0.04, 0.02, (0.0, 0.0))
    self.assertEqual(line.push((-1.0, 0.2)), (0.0, 0.0))
    self.assertEqual(line.push((-2.0, 0.4)), (0.0, 0.0))
    self.assertEqual(line.push((-2.0, 0.4)), (-1.0, 0.2))

  def test_brake_step_does_not_wind_the_integrator(self):
    # route 00000250 13:03:22 ET shape: plan steps to -2.2, the car follows 0.25 s later. Integrating
    # plan - aEgo winds ~ -0.4 during the dead time; against the delayed plan there is nothing to wind.
    dt, delay, ki = 0.01, 0.25, 0.76
    line = DelayLine(delay, dt)
    plan = [0.0] * 50 + [-2.2] * 100
    a_ego = [0.0] * 75 + [-2.2] * 75
    i_now = i_delayed = 0.0
    for p, a in zip(plan, a_ego, strict=True):
      i_now += ki * dt * (p - a)
      i_delayed += ki * dt * (line.push(p) - a)
    self.assertLess(i_now, -0.4)
    self.assertAlmostEqual(i_delayed, 0.0, places=6)


class TestNidecSetSpeedGoverned(unittest.TestCase):
  def test_crv_route_25_hold_zone(self):
    # 116.5 kph actual against a 120 kph display: the PCM, not the wire, held the car
    self.assertTrue(nidec_set_speed_governed(32.4, 33.3))
    self.assertTrue(nidec_set_speed_governed(33.3, 33.3))

  def test_below_margin_is_servo_territory(self):
    self.assertFalse(nidec_set_speed_governed(30.0, 33.3))
    self.assertFalse(nidec_set_speed_governed(31.2, 33.3))


class TestNidecSpeedLead(unittest.TestCase):
  def test_poisoned_alpha_floor_from_route_21_seg62(self):
    # Ridgeline route 7862788bd18c1a53/21 seg 62: cmd ~0.17, sf_low ~2.18, alpha ~-0.66 -> lead -0.29
    sf = 2.177781581878662
    accel = 0.17166689038276672
    alpha = -0.6604037894504735
    lead = nidec_speed_lead_mps(sf, accel, alpha)
    self.assertGreaterEqual(lead, 0.35)
    self.assertAlmostEqual(lead, 0.35, places=2)

  def test_coasting_plan_unchanged(self):
    self.assertAlmostEqual(nidec_speed_lead_mps(2.0, 0.0, -0.5), -0.5)

  def test_healthy_alpha_unchanged(self):
    self.assertAlmostEqual(nidec_speed_lead_mps(2.5, 0.4, 0.2), 1.2)


if __name__ == "__main__":
  unittest.main()
