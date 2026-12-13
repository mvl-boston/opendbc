"""Pure Nidec longitudinal helpers (importable without openpilot)."""

# Keep in sync with opendbc/car/honda/carcontroller.py
NIDEC_MIN_ACCEL_SPEED_LEAD = 0.35
# m/s of lead below which the servo is never treated as saturated (see NIDEC_DV_SAT_MIN in carcontroller)
NIDEC_DV_SAT_MIN = 2.5
# m/s below the displayed set speed where the PCM's own set-speed governor takes over (see
# nidec_set_speed_governed); the gas-channel learners have always used this margin
NIDEC_SET_SPEED_MARGIN = 2.0


def nidec_speed_lead_mps(sf_eff: float, accel: float, alpha_eff: float) -> float:
  """PCM_SPEED lead (m/s) from the speed-channel blend."""
  speed_lead = sf_eff * accel + alpha_eff
  if accel > 0.05:
    speed_lead = sf_eff * accel + max(alpha_eff, -sf_eff * accel + NIDEC_MIN_ACCEL_SPEED_LEAD)
  return speed_lead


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


# Insight (Bosch) brake request hysteresis on gas_pedal_force, same band as the Civic
# (bosch_longitudinal.BOSCH_BRAKE_FORCE_ON / _RELEASE). Between the two the previous state holds.
INSIGHT_BRAKE_FORCE_ON = -0.12
INSIGHT_BRAKE_FORCE_RELEASE = -0.02


def update_insight_braking(braking: bool, gas_pedal_force: float, long_active: bool, *, coast_margin: float = 0.) -> bool:
  """A calibrated coast margin only affects entry. A latched brake always uses the original release threshold."""
  if not long_active:
    return False
  if braking:
    return gas_pedal_force <= INSIGHT_BRAKE_FORCE_RELEASE
  return gas_pedal_force < INSIGHT_BRAKE_FORCE_ON - coast_margin


def governing_set_speed(cruise_speed: float, hud_set_speed: float) -> float:
  """Set speed (m/s) for nidec_set_speed_governed: the PCM's cruiseState.speed, or openpilot's own
  hudControl.setSpeed when the car reports no cruise speed (Insight logs 0.0 for the whole drive)."""
  return cruise_speed if cruise_speed > 0.0 else hud_set_speed


class InsightCoastLog:
  """Logged only, never actuates. Marks frames where long is active, the brake hysteresis is not
  braking and the pedal demand is nonpositive (inactive gas, no brake request). Returns one
  carlog line on coast entry and one on exit (with duration), so the 100 Hz loop logs per event."""

  def __init__(self):
    self.coasting = False
    self.start_frame = 0
    self.min_force = 0.0

  def update(self, frame, long_active, braking, gas_pedal_force, v_ego, set_speed, parts):
    coast = bool(long_active) and not braking and gas_pedal_force <= 0.0
    msg = None
    if coast and not self.coasting:
      self.start_frame = frame
      self.min_force = gas_pedal_force
      accel, wind, hill, offset = parts
      msg = (f"INSIGHT_COAST enter force={gas_pedal_force:.3f} accel={accel:.3f} wind={wind:.3f} hill={hill:.3f} "
             + f"offset={offset:.3f} vEgo={v_ego:.2f} set={set_speed:.2f}")
    elif coast:
      self.min_force = min(self.min_force, gas_pedal_force)
    elif self.coasting:
      reason = "brake" if braking else ("inactive" if not long_active else "gas")
      msg = (f"INSIGHT_COAST exit reason={reason} dur={(frame - self.start_frame) / 100.:.2f}s "
             + f"min_force={self.min_force:.3f} vEgo={v_ego:.2f} set={set_speed:.2f}")
    self.coasting = coast
    return msg
