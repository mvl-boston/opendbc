"""Independent Insight coast model. Its output never enters ACC command generation."""
import math

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY

# Starting resistance from 147 pedal-off, cruise-off Insight events. One
# weight per event, soft-L1 loss (0.04 m/s²) on a + hill + bias + scale * drag.
# Treat this as an estimate for this platform, never as a brake calibration.
COAST_BIAS = 0.42658  # m/s²
COAST_DRAG_SCALE = 0.24564
# Adapt the residual drag multiplier using the slower step and bounds from #8.
WIND_LEARN_SPEED = 3000
WIND_BOUNDS = (0.5, 1.5)
SETTLE_TICKS = 25  # ACC runs at 50 Hz. Ignore the initial pedal handoff.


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
    hill = ACCELERATION_DUE_TO_GRAVITY * math.sin(pitch - offset)
    prediction = -hill - COAST_BIAS - COAST_DRAG_SCALE * self.factor * drag

    # Predict before observing. More deceleration than predicted means more
    # resistance. Both directions are allowed, unlike the propulsion ratchet.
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
