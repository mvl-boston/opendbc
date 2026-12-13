"""Estimate Insight road load and adjust the coast-to-brake transition."""
import math

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, DT_CTRL

# Starting resistance from 147 pedal-off, cruise-off Insight events. One
# weight per event, soft-L1 loss (0.04 m/s²) on a + hill + bias + scale * drag.
# Treat this as an estimate for this platform, never as a brake calibration.
COAST_BIAS = 0.42658  # m/s²
COAST_DRAG_SCALE = 0.24564
# Both independent learners use Peter's slower step and bounds from #8.
WIND_LEARN_SPEED = 3000
WIND_BOUNDS = (0.5, 1.5)
SETTLE_TICKS = 25  # ACC runs at 50 Hz. Ignore the initial pedal handoff.
MAX_COAST_MARGIN = 0.04  # m/s², one third of the 0.12 m/s² brake entry threshold
MARGIN_STEP = 0.002  # m/s² per 50 Hz tick
MAX_SPEED_DEFICIT = 0.10  # m/s of accumulated missing deceleration while coasting
MIN_COAST_SPEED = 5.0  # m/s
MAX_COAST_STEER = 15.0  # degrees
# Limit the bias slew in steady propulsion to about 0.1 m/s³ at 50 Hz.
PITCH_STEP = 0.0002  # radians per ACC tick
FULL_PITCH_FORCE = 1.0  # m/s² of uncorrected pedal demand


def bounded_wind(value: float) -> float:
  if type(value) not in (int, float) or (type(value) is float and not math.isfinite(value)):
    return 1.0
  return float(max(WIND_BOUNDS[0], min(value, WIND_BOUNDS[1])))


class InsightPropulsion:
  """Keep transient grade correction and positive-gas history separate from coasting."""
  def __init__(self):
    self._offset = 0.
    self._last_positive: int | None = None
    self._ticks = 0
    self.updates = 0

  def pitch_offset(self, *, active: bool, speed: float, calibrated: bool, offset: float, force: float) -> float:
    if not active or not math.isfinite(speed) or speed <= MIN_COAST_SPEED:
      self._offset = 0.
      return 0.
    # A GPS dropout removes the coast allowance immediately. Ease the grade
    # component back to raw pitch to avoid a step in the propulsion command.
    desired = offset if calibrated and abs(offset) <= 0.03 else 0.
    self._offset += max(-PITCH_STEP, min(desired - self._offset, PITCH_STEP))
    # Ease the correction to zero at the existing neutral point. With the
    # 0.03 rad bound its effect is <30% of positive demand, so it cannot
    # flip the sign of the force or independently suppress brake entry.
    weight = max(0., min(1., force / FULL_PITCH_FORCE))
    return self._offset * min(1., (speed - MIN_COAST_SPEED) / 2.) * weight

  def learn(self, frame: int, *, factor: float, propelling: bool, governed: bool, drag: float, error: float) -> float:
    # The measurement can still reflect the preceding brake or coast command.
    # Require half a second of uninterrupted positive gas before updating.
    if not propelling or not math.isfinite(error) or not math.isfinite(drag) or drag <= 0.:
      self._last_positive = None
      return factor
    self._ticks = self._ticks + 1 if self._last_positive == frame - 2 else 0
    self._last_positive = frame
    if self._ticks < SETTLE_TICKS or governed or error == 0.:
      return factor
    self.updates += 1
    step = 1. + drag / WIND_LEARN_SPEED
    return bounded_wind(float(factor * (step if error > 0. else 1. / step)))


class InsightCoastEstimator:
  """Estimate net acceleration with inactive gas and no brake request.

  This fits aggregate resistance, including any passive drivetrain effects.
  The multiplier is not a measurement of air speed or motor torque.
  """
  def __init__(self):
    self.factor = 1.0
    self.samples = 0
    self._last_frame: int | None = None
    self._ticks = 0
    self._errors = 0.0
    self._count = 0
    self._control_frame: int | None = None
    self._margin = 0.
    self._next_speed = 0.
    self.speed_deficit = 0.

  def predict(self, pitch: float, offset: float, drag: float) -> float:
    hill = ACCELERATION_DUE_TO_GRAVITY * math.sin(pitch - offset)
    return -hill - COAST_BIAS - COAST_DRAG_SCALE * self.factor * drag

  def entry_margin(self, frame: int, *, valid: bool, speed: float, steer: float, pitch: float, offset: float,
                   drag: float, force: float, target: float) -> float:
    """Extra coast allowance at brake entry. Never modifies gas, the acceleration target or brake release."""
    if (not valid or not all(math.isfinite(x) for x in (speed, steer, pitch, offset, drag, force, target))
        or abs(offset) > 0.03 or drag < 0. or speed <= MIN_COAST_SPEED or abs(steer) >= MAX_COAST_STEER):
      self._control_frame = None
      self._margin = self.speed_deficit = 0.
      return 0.

    # Compare measured speed change with the previous tick's request only
    # during an actual uninterrupted coast. Never bank excess deceleration.
    if self._control_frame != frame - 2:
      self._margin = 0.
      self.speed_deficit = 0.
    elif self._last_frame == frame - 2:
      self.speed_deficit = max(0., self.speed_deficit + speed - self._next_speed)
    else:
      self.speed_deficit = 0.
    self._control_frame = frame
    self._next_speed = speed + target * (2 * DT_CTRL)

    # The existing force already includes hill, wind and gas alpha. Only
    # credit additional resistance predicted by the independent coast fit.
    extra = -self.predict(pitch, offset, drag) - (force - target)
    desired = max(0., min(extra, MAX_COAST_MARGIN))
    self._margin += max(-MARGIN_STEP, min(desired - self._margin, MARGIN_STEP))
    if self.speed_deficit >= MAX_SPEED_DEFICIT:
      return 0.

    # Fade in over 5–7 m/s and out over 10–15 degrees of steering.
    return self._margin * min(1., (speed - MIN_COAST_SPEED) / 2., (MAX_COAST_STEER - abs(steer)) / 5.)

  def finish_event(self) -> str:
    summary = f" settled_samples={self._count}"
    if self._count:
      summary += f" mean_abs_error={self._errors / self._count:.4f}"
    self._errors = 0.0
    self._count = 0
    return summary

  def update(self, frame: int, *, coasting: bool, pitch: float, offset: float, drag: float, measured: float) -> float | None:
    # Reject gaps and overrides before any state can leak into the next coast.
    if not coasting or not all(math.isfinite(x) for x in (pitch, offset, drag, measured)) or abs(offset) > 0.03 or drag < 0:
      self._last_frame = None
      self._ticks = 0
      return None

    self._ticks = self._ticks + 1 if self._last_frame == frame - 2 else 0
    self._last_frame = frame
    prediction = self.predict(pitch, offset, drag)

    # Predict before observing. More deceleration than predicted means more
    # resistance. Coast measurements never update the propulsion factor.
    if self._ticks >= SETTLE_TICKS and drag > 0:
      step = 1.0 + drag / WIND_LEARN_SPEED
      if measured < prediction:
        self.factor *= step
      elif measured > prediction:
        self.factor /= step
      self.factor = max(WIND_BOUNDS[0], min(self.factor, WIND_BOUNDS[1]))
      self.samples += 1
      self._count += 1
      self._errors += abs(prediction - measured)
    return prediction
