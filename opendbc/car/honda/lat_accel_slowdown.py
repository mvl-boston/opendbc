"""Model-based longitudinal cap so lateral accel stays within learned EPS capability."""
import math
from types import SimpleNamespace

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, DT_CTRL
from opendbc.car.common.conversions import Conversions as CV

# Target = this fraction of learned max lateral accel at the current speed (90% steering headroom).
LAT_SLOW_HEADROOM = 0.9
# Do not command slowdown until the required decel is at least this (m/s^2); gentler needs wait longer.
LAT_SLOW_DECEL_ACTIVATE = -0.25
# Floor on the commanded accel cap (driver handles harder turns).
LAT_SLOW_DECEL_FLOOR = -1.0
# Rate limit on the accel cap state (m/s^2 per second), up and down.
LAT_SLOW_CAP_RATE = 1.0
# Fallback minimum target speed in unit tests and when no cruise set speed is available.
LAT_SLOW_DEFAULT_MIN_SPEED_MPS = 5.0 * CV.MPH_TO_MS
# Back-compat name for tests and call sites that used the fixed floor.
LAT_SLOW_MIN_SPEED_MPS = LAT_SLOW_DEFAULT_MIN_SPEED_MPS
# Minimum look-ahead distance used in v^2 = v0^2 + 2ad.
LAT_SLOW_MIN_DISTANCE_M = 0.5
# The decel for a plan point is sized over at least this much travel time. The cap is rate limited and the
# brakes lag, so a point nearer than this cannot be slowed for in time, and sizing the decel over its few
# meters makes a few percent of lateral excess demand the full LAT_SLOW_DECEL_FLOOR.
LAT_SLOW_MIN_PREVIEW_S = 2.0

HONDA_CURVE_PARAM = "HondaCurveParams"


def lat_slow_min_speed_mps(v_cruise_mps: float, curve_offset: float, is_metric: bool) -> float | None:
  """Minimum slowdown target speed (m/s), or None to disable curve slowdown.

  HondaCurveParams is mph/kph below the cruise set speed. 0 = no margin below set
  speed (the lateral slowdown does not apply). >0 = set speed minus offset.
  """
  offset = max(0.0, min(100.0, float(curve_offset)))
  if v_cruise_mps <= 0.5:
    return None
  to_mps = CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS
  from_mps = CV.MS_TO_KPH if is_metric else CV.MS_TO_MPH
  set_disp = v_cruise_mps * from_mps
  if offset <= 0.0:
    return float(v_cruise_mps)
  min_disp = max(0.0, set_disp - offset)
  return min_disp * to_mps


def _model_lat_points(model, min_speed_mps: float) -> list[tuple[float, float, float, float]]:
  """Return (t, distance_m, speed_mps, |lat_accel|) for each model plan point."""
  if model is None:
    return []
  try:
    t_arr = list(model.position.t)
    d_arr = list(model.position.x)
    v_arr = list(model.velocity.x)
    yaw_arr = list(model.orientationRate.z)
  except AttributeError:
    return []
  if not t_arr or len({len(t_arr), len(d_arr), len(v_arr), len(yaw_arr)}) != 1:
    return []
  roll = 0.0
  floor = min_speed_mps * 0.5
  out: list[tuple[float, float, float, float]] = []
  for t, d, v, yaw_rate in zip(t_arr, d_arr, v_arr, yaw_arr, strict=False):
    if t < 0.05 or d < LAT_SLOW_MIN_DISTANCE_M:
      continue
    v_eff = max(float(v), floor)
    lat = abs(float(v_eff) * float(yaw_rate) - ACCELERATION_DUE_TO_GRAVITY * roll)
    out.append((float(t), float(d), v_eff, lat))
  return out


def required_long_accel_for_point(
  v_ego: float,
  distance_m: float,
  v_pred: float,
  lat_pred: float,
  lat_cap: float,
  min_speed_mps: float = LAT_SLOW_DEFAULT_MIN_SPEED_MPS,
) -> float | None:
  """Constant accel (m/s^2) to reach a safe speed before `distance_m` for this curvature."""
  if lat_pred <= lat_cap + 1e-3:
    return None
  ratio = lat_cap / lat_pred
  if ratio <= 0.0:
    return LAT_SLOW_DECEL_FLOOR
  v_target = max(v_pred * math.sqrt(ratio), min_speed_mps)
  dist = max(distance_m, LAT_SLOW_MIN_DISTANCE_M, v_ego * LAT_SLOW_MIN_PREVIEW_S)
  return (v_target * v_target - v_ego * v_ego) / (2.0 * dist)


def raw_accel_cap_from_model(
  model,
  v_ego: float,
  max_lat_mps2: float,
  min_speed_mps: float = LAT_SLOW_DEFAULT_MIN_SPEED_MPS,
) -> float | None:
  """Most restrictive accel across model plan points, or None if no slowdown needed."""
  lat_cap = LAT_SLOW_HEADROOM * max_lat_mps2
  best: float | None = None
  for _t, d, v_pred, lat_pred in _model_lat_points(model, min_speed_mps):
    a_req = required_long_accel_for_point(v_ego, d, v_pred, lat_pred, lat_cap, min_speed_mps)
    if a_req is None:
      continue
    best = a_req if best is None else min(best, a_req)
  if best is None or best > LAT_SLOW_DECEL_ACTIVATE:
    return None
  return max(best, LAT_SLOW_DECEL_FLOOR)


class LatAccelSlowdown:
  """Rate-limited min(actuators.accel, model-derived cap)."""

  def __init__(self, dt: float = DT_CTRL):
    self.dt = float(dt)
    self.cap_state = 2.0  # permissive when inactive

  def reset(self):
    self.cap_state = 2.0

  def update(
    self,
    model,
    v_ego: float,
    max_lat_mps2: float,
    plan_accel: float,
    min_speed_mps: float = LAT_SLOW_DEFAULT_MIN_SPEED_MPS,
  ) -> float:
    raw = raw_accel_cap_from_model(model, v_ego, max_lat_mps2, min_speed_mps)
    if raw is None:
      target = max(float(plan_accel), 2.0)
    else:
      target = max(float(raw), LAT_SLOW_DECEL_FLOOR)
    step = LAT_SLOW_CAP_RATE * self.dt
    if target > self.cap_state:
      self.cap_state = min(self.cap_state + step, target)
    else:
      self.cap_state = max(self.cap_state - step, target)
    return min(float(plan_accel), self.cap_state)


def fake_model(
  t: list[float],
  x: list[float],
  v: list[float],
  yaw_rate: list[float],
) -> SimpleNamespace:
  """Test helper mimicking modelV2 plan fields."""
  return SimpleNamespace(
    position=SimpleNamespace(t=t, x=x),
    velocity=SimpleNamespace(x=v),
    orientationRate=SimpleNamespace(z=yaw_rate),
  )