"""Pure Nidec longitudinal helpers (importable without openpilot)."""
from collections import deque

# Keep in sync with opendbc/car/honda/carcontroller.py
NIDEC_MIN_ACCEL_SPEED_LEAD = 0.35
# m/s of lead below which the servo is never treated as saturated (see NIDEC_DV_SAT_MIN in carcontroller)
NIDEC_DV_SAT_MIN = 2.5
# m/s below the displayed set speed where the PCM's own set-speed governor takes over (see
# nidec_set_speed_governed); the gas-channel learners have always used this margin
NIDEC_SET_SPEED_MARGIN = 2.0
# Hybrid brake counts on 0x1FA at which the stock camera asserts CRUISE_STATES b3 (hold).
NIDEC_HOLD_BRAKE_LO = 80
# Above this speed the stock camera keeps CRUISE_STATES clear during brake/gas handoffs.
NIDEC_SNG_CRUISE_V_EGO = 2.0
# Assert b3/b4/b5 only below this unless a hold-release ramp is already in progress.
NIDEC_SNG_ASSERT_V_EGO = 1.5
# Frames of mask 56 after hybrid brake drops below the hold threshold (stock ~3 at 100 Hz).
NIDEC_SNG_RAMP_FRAMES = 3
# Upper v_ego for moving brake->gas overlap (route 83 seg 6 class speeds).
NIDEC_MOVING_WINDDOWN_V_MAX = 12.0
# Stock launch-shaped PCM_SPEED (~9.99 kph) as m/s for standstill resume caps.
NIDEC_LAUNCH_PCM_SPEED_MS = 2.775
# CRUISE_STATES b4+b5: standstill launch and brake winddown flipover (PCM_SPEED may rise).
NIDEC_LAUNCH_CRUISE_STATES = 48

# Speed nodes (m/s) of the brake gain (see NidecBrakeGain). Dense at the bottom, where the decel a
# unit of brake command delivers changes fastest.
NIDEC_BRAKE_BANDS = (
  ("005", 0.5),
  ("015", 1.5),
  ("030", 3.0),
  ("050", 5.0),
  ("080", 8.0),
  ("120", 12.0),
  ("170", 17.0),
  ("250", 25.0),
)
NIDEC_BRAKE_GAIN_KEYS: dict[str, str] = {band: f"HondaBrakePID{band}Params" for band, _ in NIDEC_BRAKE_BANDS}
# node whose value is also written to the pre-banding HondaBrakePIDParams key, so a revert to the
# single-gain code starts from a mid-speed value
NIDEC_BRAKE_GAIN_LEGACY_BAND = "120"
NIDEC_BRAKE_GAIN_KI = 2.0
# the gain applied on the wire is 1 + factor, same as the old nidec_brake_pid (neg_limit 0): never below 1.0
NIDEC_BRAKE_GAIN_MIN = 0.0
NIDEC_BRAKE_GAIN_MAX = 4.0
# Coast decel (see NidecBrakeCoast): m/s2 the car sheds by itself while the brake request is up,
# taken off the request. The gas channel's alpha/factor pair on the brake side: this is the offset,
# the brake gain is the slope.
NIDEC_BRAKE_COAST_KEYS: dict[str, str] = {band: f"HondaBrakeCoast{band}Params" for band, _ in NIDEC_BRAKE_BANDS}
NIDEC_BRAKE_COAST_KI = 0.5  # m/s2 of coast decel per second per m/s2 of error
NIDEC_BRAKE_COAST_MIN = 0.0  # never negative: that would hold brake against a zero request (launch)
NIDEC_BRAKE_COAST_MAX = 1.5
# normalized brake at which the coast decel stops learning: at light braking an error is mostly
# offset, at heavy braking mostly gain, and the gain learner is already weighted by the brake
NIDEC_BRAKE_COAST_LEARN_MAX_BRAKE = 0.5
# seconds the powertrain must have been off (see NidecGasOff) before the brake learners learn.
# After a gas cut the engine keeps pulling while it runs down: MDX 3G, 160 gas cuts above 10 m/s on
# routes 3792d010590cb83a/00000279, /0000028c and /000002b1, aEgo is still 0.6 m/s2 above its
# settled value 0.4 s after the cut, 0.15 at 1.0 s, 0.09 at 1.2 s and settled at 1.5 s.
NIDEC_BRAKE_COAST_GAS_OFF_MIN = 1.5
# normalized brake per m/s2 (compute_gb_honda_nidec)
NIDEC_BRAKE_ACCEL_SCALE = 4.8


def nidec_speed_lead_mps(sf_eff: float, accel: float, alpha_eff: float) -> float:
  """PCM_SPEED lead (m/s) from the speed-channel blend."""
  speed_lead = sf_eff * accel + alpha_eff
  if accel > 0.05:
    speed_lead = sf_eff * accel + max(alpha_eff, -sf_eff * accel + NIDEC_MIN_ACCEL_SPEED_LEAD)
  return speed_lead


# Launch window, after first motion (see nidec_launch_lead / nidec_launch_gas). The fixed template
# (gas seed 100, lead 7.9 m/s) delivered 0.54-0.71 m/s2 on 8 of 9 MDX 3G launches on routes
# 3792d010590cb83a/00000279, /00000283, /0000028c and /000002b1 (1.04 on the ninth, engine running
# on a -3.6 deg grade) against plans of 0.2 to 1.56 m/s2.
NIDEC_LAUNCH_TEMPLATE_ACCEL = 0.6
# plan at and below which the lead is the general pipeline's (0.3-0.4 m/s2 delivered at 0.4-1.5 m/s
# with a 1.8-2.0 m/s lead on the same routes)
NIDEC_LAUNCH_LEAD_MIN_ACCEL = 0.3
# plan at and above which the gas seed is the full wire
NIDEC_LAUNCH_GAS_FULL_ACCEL = 1.2


def _interp(x: float, x0: float, x1: float, y0: float, y1: float) -> float:
  return y0 + (y1 - y0) * min(max((x - x0) / (x1 - x0), 0.0), 1.0)


def nidec_launch_lead(accel: float, dv_launch: float, general_lead: float) -> float:
  """PCM_SPEED lead (m/s) in the launch window once the car is moving.

  The learned launch lead is what a plan of NIDEC_LAUNCH_TEMPLATE_ACCEL or more gets. A gentler
  plan gets less, down to the general pipeline's lead at NIDEC_LAUNCH_LEAD_MIN_ACCEL: with the full
  lead a 0.2 m/s2 plan was answered with 0.6 (routes 28c t=2512, 2b1 t=385), and the brake came on
  at window exit with the plan still positive.
  """
  return _interp(accel, NIDEC_LAUNCH_LEAD_MIN_ACCEL, NIDEC_LAUNCH_TEMPLATE_ACCEL, min(general_lead, dv_launch), dv_launch)


def nidec_brake_winddown_allows_gas(apply_brake: float, v_ego: float, standstill: bool, launch_active: bool,
                                    accel_cmd: float) -> bool:
  """True when PCM_GAS may be nonzero while hybrid brake is still on the wire.

  Standstill SNG hold (b3) still blocks gas at heavy brake. While moving, match the stock camera's
  gas-first modulation during brake winddown when the plan wants acceleration."""
  if launch_active or accel_cmd <= 0.05:
    return False
  if apply_brake <= 0:
    return True
  if standstill and apply_brake >= NIDEC_HOLD_BRAKE_LO:
    return False
  if v_ego > NIDEC_SNG_ASSERT_V_EGO:
    return True
  return apply_brake < NIDEC_HOLD_BRAKE_LO


def nidec_plan_boost_trigger(plan_accel: float, plan_accel_rising: bool, apply_brake: float, standstill: bool,
                             v_ego: float = 0.0) -> bool:
  """Arm the release gas boost from the planner's accels[0] instead of the brake command.

  Never while the hybrid is in a mid hold (stock keeps gas off there). Only in the brake
  release tail or at zero brake during SNG — not during CRUISE_STATES hold."""
  if not plan_accel_rising:
    return False
  if apply_brake <= 0:
    return False
  if apply_brake >= NIDEC_HOLD_BRAKE_LO:
    return (not standstill) and v_ego > NIDEC_SNG_ASSERT_V_EGO and plan_accel > 0.0
  if standstill:
    return plan_accel > 0.0
  return True


def nidec_hybrid_pcm_speed_while_braking(apply_brake: float, cruise_states: int, v_ego: float, pcm_speed: float) -> float:
  """PCM_SPEED while hybrid brake is on the wire: 0 unless b4+b5 launch flipover bits are set."""
  if apply_brake <= 0:
    return pcm_speed
  if cruise_states != NIDEC_LAUNCH_CRUISE_STATES:
    return 0.0
  if v_ego < NIDEC_SNG_CRUISE_V_EGO:
    launch = max(v_ego, NIDEC_LAUNCH_PCM_SPEED_MS)
    return min(max(launch, 0.0), 100.0)
  return pcm_speed


def nidec_moving_winddown_cruise_states(apply_brake: float, v_ego: float, long_active: bool, launch_active: bool,
                                        standstill: bool, accel_cmd: float) -> int:
  """CRUISE_STATES b4+b5 (48) during moving hybrid brake bleed, like standstill launch without b3.

  Route 3792d010590cb83a/00000083 seg 6: stock asserted b4+b5 while OP bled brake at ~5 m/s; never b4 alone."""
  if not long_active or launch_active or standstill:
    return 0
  if accel_cmd <= 0.05:
    return 0
  if v_ego <= NIDEC_SNG_CRUISE_V_EGO:
    return 0
  if 0 < apply_brake < NIDEC_HOLD_BRAKE_LO:
    return NIDEC_LAUNCH_CRUISE_STATES
  return 0


def nidec_sng_cruise_states(apply_brake: float, apply_brake_last: float, v_ego: float, long_active: bool,
                            standstill: bool, launch_active: bool, ramp_frames: int) -> tuple[int, int, int]:
  """Narrow stop-and-go CRUISE_STATES for hybrid Nidec (bus 2 reference).

  Only standstill hold, hold-release ramp (mask 56), and post-hold launch (mask 48).
  Never sets bits above NIDEC_SNG_CRUISE_V_EGO or outside standstill/launch/ramp.
  SET_ME_X00 left at 0 (stock sometimes uses 4; omitted for test-drive scope).

  Returns (cruise_states, set_me_x00, ramp_frames_out)."""
  ramp_out = max(ramp_frames - 1, 0) if ramp_frames > 0 else 0

  if not long_active or v_ego > NIDEC_SNG_CRUISE_V_EGO:
    return 0, 0, 0

  if apply_brake_last >= NIDEC_HOLD_BRAKE_LO and apply_brake < NIDEC_HOLD_BRAKE_LO and ramp_frames == 0:
    ramp_frames = NIDEC_SNG_RAMP_FRAMES
    ramp_out = ramp_frames - 1

  hold = apply_brake >= NIDEC_HOLD_BRAKE_LO
  in_ramp = ramp_frames > 0
  in_launch = launch_active and v_ego <= NIDEC_SNG_ASSERT_V_EGO
  scoped = in_ramp or in_launch or (standstill and hold)
  if not scoped:
    return 0, 0, ramp_out

  bit3 = hold or in_ramp
  at_launch = in_ramp or (apply_brake == 0 and (in_launch or apply_brake_last >= NIDEC_HOLD_BRAKE_LO))
  bit5 = at_launch and (in_ramp or in_launch or apply_brake_last >= NIDEC_HOLD_BRAKE_LO)
  bit4 = bit5 or in_ramp
  if bit5 and not in_ramp:
    bit3 = False

  cruise_states = (bit3 << 3) | (bit4 << 4) | (bit5 << 5)
  return cruise_states, 0, ramp_out


def nidec_launch_gas(accel: float, gas_launch: float, gas_max: float) -> float:
  """PCM_GAS seed in the launch window once the car is moving.

  The learned seed is what a plan up to NIDEC_LAUNCH_TEMPLATE_ACCEL gets. A stronger plan gets
  more, the full wire at NIDEC_LAUNCH_GAS_FULL_ACCEL: with the seed alone plans of 0.9-1.56 m/s2
  were answered with 0.6-0.9 until the window closed (routes 279 t=936, 28c t=2131, 2b1 t=415), and
  the seed cannot learn its way up on an engine-off launch (no pedal evidence).
  """
  return _interp(accel, NIDEC_LAUNCH_TEMPLATE_ACCEL, NIDEC_LAUNCH_GAS_FULL_ACCEL, gas_launch, max(gas_launch, gas_max))


def nidec_speed_channel_pinned(dv_lead: float, dv_sat: float, dv_coast: float = NIDEC_DV_SAT_MIN) -> bool:
  """True when the lead the servo is answering is past its responsive band in either direction.

  Above dv_sat the servo is at its acceleration ceiling, below -dv_coast it is at its coast floor
  (fuel cut; the PCM has no brake authority through PCM_SPEED). In both regions
  d(response)/d(speed factor) = 0, so tracking error there is not speed-factor information and
  the speed-channel learners may only reduce. The negative side matters on cars whose coast
  floor is shallow: CR-V 2015 (route a6354c3dcf16e7cf/25) coasts at -0.4 m/s2 for every lead
  from -1 to -40 m/s, so a -0.5 m/s2 plan undershoots forever and err*accel (both negative) was
  the dominant growth fuel that took the highway speed factor from 4 to 23-43.
  """
  return dv_lead > dv_sat or dv_lead < -dv_coast


def nidec_set_speed_governed(v_ego: float, v_cruise: float, margin: float = NIDEC_SET_SPEED_MARGIN) -> bool:
  """True when the PCM's own set-speed governor, not our wire, decides the acceleration.

  The Nidec PCM stops accelerating ~3% below the CRUISE_SPEED it displays regardless of PCM_SPEED
  and PCM_GAS (CR-V 2015 route a6354c3dcf16e7cf/25: 20 s of PCM_SPEED = vEgo + 11 m/s, gas 198,
  plan +0.7, car held at 116-117 kph with the display at 120; aEgo +0.5 at 95-113 kph, +0.02 at
  115-117, -0.05 at 117-119 under the same wire). Undershoot there is not plant information for
  any longitudinal learner: it collapsed sat_accel 0.69 -> 0.37 and pinned the speed alpha at its
  cap on that route. Uses the same 2 m/s margin the gas-channel learners already apply.
  """
  return v_ego >= v_cruise - margin


def nidec_band_weights(bands, v_ego: float) -> dict[str, float]:
  """Hat-function weights of piecewise-linear interpolation across the band nodes.

  Exactly the two nodes bracketing v_ego get nonzero weight (summing to 1); outside the grid the
  edge node gets all of it. The weights blend the per-band values into the value in use and gate
  how much each band learns from a frame.
  """
  weights = {band: 0.0 for band, _ in bands}
  if v_ego <= bands[0][1]:
    weights[bands[0][0]] = 1.0
  elif v_ego >= bands[-1][1]:
    weights[bands[-1][0]] = 1.0
  else:
    for (band_lo, spd_lo), (band_hi, spd_hi) in zip(bands[:-1], bands[1:], strict=True):
      if spd_lo <= v_ego <= spd_hi:
        frac = (v_ego - spd_lo) / (spd_hi - spd_lo)
        weights[band_lo] = 1.0 - frac
        weights[band_hi] = frac
        break
  return weights


def nidec_brake_scale(factor: float, brake: float) -> float:
  """Multiplier on the normalized brake request (gain = 1 + factor, minimum 1.0).

  brake is unused; kept so call sites can pass the request level if a speed-dependent scale is added
  later. Matches upstream nidec_brake_pid neg_limit 0: the learned addition never goes negative.
  """
  return 1.0 + max(factor, 0.0)


class NidecBandedIntegrator:
  """One clamped integrator per NIDEC_BRAKE_BANDS node, blended and taught by the hat weights."""

  def __init__(self, values: dict[str, float], k_i: float, lower: float, upper: float):
    self.k_i, self.lower, self.upper = k_i, lower, upper
    self.values = {band: float(min(max(values[band], lower), upper)) for band, _ in NIDEC_BRAKE_BANDS}

  def at(self, v_ego: float) -> float:
    return sum(w * self.values[band] for band, w in nidec_band_weights(NIDEC_BRAKE_BANDS, v_ego).items())

  def update(self, error: float, v_ego: float, dt: float) -> None:
    for band, w in nidec_band_weights(NIDEC_BRAKE_BANDS, v_ego).items():
      if w > 0.0:
        self.values[band] = min(max(self.values[band] + w * self.k_i * error * dt, self.lower), self.upper)


class NidecBrakeGain(NidecBandedIntegrator):
  """Speed-banded integral brake gain: the old single nidec_brake_pid integrator, one per speed node.

  The decel the brake delivers per unit of command depends on speed. MDX 3G, 573 s of steady
  openpilot braking on routes 3792d010590cb83a/00000279, /00000283, /0000028c and /0000028f, with
  grade removed: 1.04 m/s2 per nominal m/s2 below 1 m/s, 0.84 at 2-3.5, 0.71 at 5-7.5, 0.60 above
  15, on top of a coast decel (the PCM is at PCM_SPEED 0 whenever the brake is on) that grows from
  about zero below 2 m/s to 0.6-0.7 m/s2 above 5. The gain that makes delivered equal commanded was
  1.2 below 1 m/s, 1.0 at 1-2, 0.8-0.95 at 2-7.5, 1.25 at 7.5-10, 1.6 at 10-15 and 2.7 at 15-20,
  while the single gain sat at 1.05-1.5 everywhere and could not go below 1. The remainder went to
  nidec_pid, which ran at its +0.2 limit at 2-5 m/s and at -0.36 (median) at 15-20 m/s while
  braking, and carried that offset into the gas command after each release.

  Each node integrates the same error as before in proportion to its hat weight at the speed the
  error belongs to, so the total learning rate is unchanged. The value is the factor; the gain is
  1 + factor.
  """

  def __init__(self, factors: dict[str, float]):
    super().__init__(factors, NIDEC_BRAKE_GAIN_KI, NIDEC_BRAKE_GAIN_MIN, NIDEC_BRAKE_GAIN_MAX)


class NidecBrakeCoast(NidecBandedIntegrator):
  """Speed-banded coast decel (m/s2), subtracted from the brake request.

  With the brake request up the gas is off and the car already slows by itself (fuel cut, regen,
  drag). That was modeled by the wind term, one fixed curve times the gas side's windfactor: 0.20
  m/s2 at 5 m/s, 0.65 at 12, 1.5 at 25 (windfactor 2.96). The same MDX 3G braking as above measures
  0.3 at 2-3.5 m/s, 0.5-0.6 from 3.5 to 15 and 0.7 above, and coasting with no brake at all agrees
  (0.5 at 10-15 m/s, 0.55 at 15-20, 0.7 above 20). So too much brake was asked for at 2-8 m/s and
  too little on the highway, where a 0.5 m/s2 request sent no brake at all. A gain cannot express
  that: at 3.5-7.5 m/s light braking needed a gain of 0.1-0.2 and heavier braking 0.9-1.1.

  Nodes seed from the wind term at their speed, so the first drive starts from today's braking.
  """

  def __init__(self, decels: dict[str, float]):
    super().__init__(decels, NIDEC_BRAKE_COAST_KI, NIDEC_BRAKE_COAST_MIN, NIDEC_BRAKE_COAST_MAX)


def nidec_brake_floor(brake_request: float, wind_brake: float) -> float:
  """Normalized brake the learners may not go under: the request less the fixed wind term.

  This is the brake of the code before the banded gain and coast decel, with its gain at the
  minimum of 1.0 (apply_brake = brake_last - wind_brake). The coast decel replaced the wind term
  with a learned value, which at 3-8 m/s is larger than the wind term (0.37-0.49 m/s2 learned
  against 0.07-0.40 with the windfactor at 3.0), so there the learned brake could be less than
  that code would send.
  """
  return min(max(brake_request - wind_brake, 0.0), 1.0)


def nidec_brake_guard(coast_brake: float, brake_scale: float, brake_floor: float) -> tuple[float, bool]:
  """Hold gain * (request - coast decel) at or above the floor.

  coast_brake is the normalized brake left after the coast decel, brake_scale the gain. Returns
  the brake to hand to the gain (so that gain * brake is never under the floor) and whether the
  floor is what set it.
  """
  if coast_brake * brake_scale < brake_floor:
    return brake_floor / brake_scale, True
  return coast_brake, False


def nidec_brake_gain_error(error: float, brake_applied: float, gas_off_time: float) -> float:
  """This frame's input to the brake gain: the brake-side error weighted by the brake applied.

  gas_off_time is how long (s) the powertrain has been off (see NidecGasOff). Nothing counts until
  it has been off for NIDEC_BRAKE_COAST_GAS_OFF_MIN: while the powertrain drives against the brake
  the acceleration is not the brake's answer. MDX 3G route 3792d010590cb83a/000000b1 at 11:17:00,
  a grade brake rising from 10 to 80 counts against an applied pedal of 126, aEgo up to +2.1 m/s2:
  the gain went from 1.38 to 1.90 in 1.4 s.
  """
  if gas_off_time < NIDEC_BRAKE_COAST_GAS_OFF_MIN:
    return 0.0
  return -error * brake_applied


# Below this speed (m/s) the wire brake is not released until the plan asks to go (see
# nidec_brake_no_release). Brake gain/coast integrators may learn down to NIDEC_*_MIN (same as
# openpilot master: gain additive term never negative, coast never negative).
NIDEC_BRAKE_LOW_SPEED = 2.0


def nidec_brake_low_speed(v_ego: float) -> bool:
  """Whether the speed is low enough that a reading of zero, or of a hard decel, may be false.

  Honda wheel speeds snap to zero below about 0.3 m/s with the car still rolling, and the step
  reads as a hard decel. MDX 3G, route 3792d010590cb83a/000002b7 at 382.7 s: 0.36 m/s snapped to
  zero, aEgo read -2.1 m/s2, the brake came down from 29 counts to 10 and the car rolled on. When
  the speed read again 0.6 s later the brake went from 14 to 114 counts in 0.3 s.
  """
  return v_ego < NIDEC_BRAKE_LOW_SPEED


def nidec_brake_no_release(brake: float, last: float, v_ego: float, plan_accel: float) -> float:
  """Normalized wire brake that does not come down at low speed until the plan asks to go.

  brake is this frame's wire brake, last the one sent before it, plan_accel the planner's accel
  (actuators.accel). Below NIDEC_BRAKE_LOW_SPEED the brake only rises or holds while the plan is
  not positive; a positive plan releases it as before.
  """
  if nidec_brake_low_speed(v_ego) and plan_accel <= 0.0:
    return max(brake, last)
  return brake


# Stopping state: normalized brake that keeps a stopped car stopped on the level: upstream's
# creep brake at standstill (compute_gb_honda_nidec creep_brake_value)
NIDEC_STOPPING_HOLD_BRAKE = 0.15
# Stopping state: m/s2 per second the brake may rise, as nominal decel (the old stoppingDecelRate)
NIDEC_STOPPING_BRAKE_RATE = 0.1
# and up to the hold (the planner's own stopping ramp is 1.0)
NIDEC_STOPPING_HOLD_RATE = 1.0


def nidec_stopping_hold(hill_accel: float) -> float:
  """Normalized brake on the wire that keeps a stopped car stopped: creep plus a downhill grade.

  hill_accel is the grade term of the brake request (sin(pitch) * g, negative downhill).
  """
  return NIDEC_STOPPING_HOLD_BRAKE + max(-hill_accel, 0.0) / NIDEC_BRAKE_ACCEL_SCALE


def nidec_stopping_brake(request: float, last: float, hold: float, dt: float) -> float:
  """Rate limit on the normalized wire brake in the stopping state.

  The planner's stopping ramp is held to NIDEC_STOPPING_BRAKE_RATE so the car is not pulled up
  short. That is also all the brake had to finish the stop with: the wheel speeds read zero from
  0.3 m/s down, the state begins there, and the brake it begins with is whatever the easing plan
  left. MDX 3G, routes 3792d010590cb83a/00000279 to /000002b4, 42 entries: with less than 0.25
  m/s2 of nominal brake beyond the grade the car kept rolling on creep and the speed came back
  0.2-1.4 s later 9 times out of 15 (2b4 t=859: 17 counts, t=1038: 14), with more than 0.25
  once in 27 (median 0.5). So up to the hold the brake may rise at NIDEC_STOPPING_HOLD_RATE.
  """
  step = dt / NIDEC_BRAKE_ACCEL_SCALE
  allowed = max(last + NIDEC_STOPPING_BRAKE_RATE * step, min(last + NIDEC_STOPPING_HOLD_RATE * step, hold))
  return min(request, allowed)


# m/s of raw wheel speed below which the sensors are not reading (MDX 3G: zero below 0.28-0.38)
NIDEC_WHEEL_SPEED_MIN = 0.1
# s of continuous reading before aEgo is a measurement again
NIDEC_ACCEL_SETTLE_TIME = 0.5


class NidecAccelValid:
  """Whether aEgo is a measurement of the car this frame.

  The wheel speeds read zero below about 0.3 m/s, so the raw speed steps between 0 and 0.3 with
  the car still rolling and the speed filter turns each step into acceleration: +2.8 m/s2 (median
  of 24 on routes 3792d010590cb83a/000002b1 and /000002b4) 0.1 s after the speed reappears, back
  to the real value by 0.4 s, and -2.5 for 0.2 s when it drops out. nidec_pid integrated those:
  /000002b4 t=860.5, creeping under a 20-count hold with the plan at -0.08, the reappearing speed
  read +2.2 and the brake went 21 -> 152 counts in 0.3 s; /000002b1 t=163.1 44 -> 91; and each
  drop-out pushed the integrator up, taking brake off at the moment of stopping.
  """

  def __init__(self, dt: float):
    self.dt = dt
    self.reading_time = 0.0

  def update(self, v_ego_raw: float) -> bool:
    self.reading_time = min(self.reading_time + self.dt, NIDEC_ACCEL_SETTLE_TIME) if v_ego_raw >= NIDEC_WHEEL_SPEED_MIN else 0.0
    return self.reading_time >= NIDEC_ACCEL_SETTLE_TIME


def nidec_brake_coast_error(error: float, brake_applied: float, brake_requested: bool, gas_off_time: float) -> float:
  """The part of this frame's brake-side error (commanded minus delivered accel) that teaches the coast decel.

  brake_applied is the normalized brake that was on the wire, brake_requested whether a request
  was up before the coast decel came off it, gas_off_time how long (s) the powertrain has been
  off (see NidecGasOff).
  Nothing counts until it has been off for NIDEC_BRAKE_COAST_GAS_OFF_MIN: until then the
  engine is still running down and the car decelerates less than it will coasting, which reads as
  a coast decel that is too high. On route 3792d010590cb83a/000002b1 those frames were the largest
  push on the estimate above 10 m/s (24 s of them against 2 s of settled coasting), it sat at
  0.3-0.4 m/s2 where the car coasts at 0.5-0.7, and every gas overshoot then drew a 1.5 s brake
  dab (7 applications a minute at 10-21 m/s against 2-4 before the coast decel was learned).
  With brake on the wire, light braking counts in full and fades to nothing at
  NIDEC_BRAKE_COAST_LEARN_MAX_BRAKE.
  With the request swallowed whole the car is answering with its coast decel alone. Too little
  decel there counts in full: without it a coast decel learned too high could never come back
  down (no brake, no error).   Too much decel does not count: there is no brake left to take off,
  so the estimate would only run to its limit.
  """
  if (not brake_requested) or gas_off_time < NIDEC_BRAKE_COAST_GAS_OFF_MIN:
    return 0.0
  if brake_applied <= 0.0:
    return min(error, 0.0)
  coast_error = error * min(max(1.0 - brake_applied / NIDEC_BRAKE_COAST_LEARN_MAX_BRAKE, 0.0), 1.0)
  return coast_error


class NidecGasOff:
  """Seconds since the powertrain last drove the car: what the brake learners wait on.

  The coast decel and the brake gain describe the car with the powertrain off. Driving is any of:
  gas on the wire as sent (after everything that can still change it this frame), the driver's
  pedal, or, where the car reports it, a nonzero applied pedal (CAR_GAS). The wire alone is not
  enough, because the PCM also drives on PCM_SPEED with PCM_GAS at zero and keeps the pedal
  applied after the wire is cut for as long as PCM_SPEED stays above the car's speed. MDX 3G route
  3792d010590cb83a/000000b1:
   - 11:13:17, -1.5 deg downhill, plan 0: wire gas 0 for 6 s, applied pedal 30-37 with the engine
     off, the car holding 15 m/s on a 1 m/s lead. A brake request was up and swallowed whole, the
     car was not slowing by the 0.1 m/s2 asked, and the coast decel went from 0.62 to 0.46 in 20 s.
     The requests it then no longer covered came out as 2-3 count brake dabs every 14 s, each one
     0.3 m/s2 of decel (the brake zeroes PCM_SPEED) answered by a gas pulse.
   - 11:15:19 and 11:17:00, -5 deg: 0.3-0.7 s of gas at 198 on the wire, then the pedal held at 92-126
     for a second against a brake rising to 80 counts, aEgo +1.9 to +2.1 m/s2. The coast decel
     went from 0.57 to 0.03 in 1.4 s (and the gain up, see nidec_brake_gain_error), so the brake
     then asked for the whole grade, 100-115 counts, and the pair cycled every 2-3 s for 20 s.
  With those frames left out the same drive replays with the coast decel never under 0.6 above
  8 m/s and the gain never above its starting value (learners only; the logged acceleration).
  """

  def __init__(self, dt: float):
    self.dt = dt
    self.time = 0.0

  def update(self, wire_gas: float, gas_pressed: bool, car_gas: float = 0.0) -> float:
    """car_gas is the applied pedal, zero on cars that do not report it."""
    self.time = 0.0 if (wire_gas > 0 or gas_pressed or car_gas > 0) else self.time + self.dt
    return self.time


class DelayLine:
  """Fixed transport delay: push() returns the value pushed delay seconds earlier.

  Used to compare the measured acceleration with the command that produced it. The brake answers a
  command CP.longitudinalActuatorDelay late, so an error taken against the current command is the
  actuator's dead time, not a tracking error: MDX 3G route 3792d010590cb83a/00000250--7f4c16cef3 at
  13:03:22 ET, plan step -0.1 -> -2.2 m/s2, aEgo still 0 for the first 0.2 s, and nidec_pid
  integrated that to -0.44 m/s2 of extra brake that then took a second to unwind (aEgo -2.6
  against a -2.1 plan); -0.84 on the 13:04:30 stop of the same drive.
  """

  def __init__(self, delay: float, dt: float, initial=0.0):
    self.frames = max(0, int(round(delay / dt)))
    self.buf = deque([initial] * (self.frames + 1), maxlen=self.frames + 1)

  def push(self, value):
    self.buf.append(value)
    return self.buf[0]

  def reset(self, value):
    for _ in range(self.frames + 1):
      self.buf.append(value)
