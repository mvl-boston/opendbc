"""Model-based longitudinal cap so lateral accel stays within learned EPS capability."""
import math
from types import SimpleNamespace

import numpy as np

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
# Minimum target speed when slowing for curvature (5 mph).
LAT_SLOW_MIN_SPEED_MPS = 5.0 * CV.MPH_TO_MS
# Minimum look-ahead distance used in v^2 = v0^2 + 2ad (avoids -1 m/s² from model points at 1–3 m).
LAT_SLOW_MIN_LOOKAHEAD_S = 2.0
LAT_SLOW_MIN_BRAKE_DIST_M = 12.0
# Ignore borderline |lat| barely above the cap (reduces slowdown on gentle bends).
LAT_SLOW_LAT_MARGIN = 1.08
# Values above this in HondaLatAccelFactor*Params are legacy steering-angle junk, not m/s².
LEGACY_LAT_PARAM_CEILING = 4.0
# Never learn or decay below this (m/s²); avoids shrink driving caps toward 0.3 on gentle straightaways.
LAT_LEARN_MIN_MPS2 = 1.5

# MPH (5..60 step 5) -> Params key suffix without "HondaLatAccelFactor" / "Params"
LAT_SPEED_BUCKET_MPH = tuple(range(5, 65, 5))
LAT_SPEED_PARAM_SUFFIX = {mph: f"{mph:02d}" for mph in LAT_SPEED_BUCKET_MPH}


def lat_speed_bucket_mph(v_ego_mps: float) -> int:
  mph = v_ego_mps * CV.MS_TO_MPH
  return int(np.clip(round(mph / 5.0) * 5, 5, 60))


def load_max_lat_accel_table(param_get, default_mps2: float) -> dict[str, float]:
  """Load per-speed max lateral accel (m/s^2) from HondaLatAccelFactor*Params."""
  table: dict[str, float] = {}
  for _mph, suffix in LAT_SPEED_PARAM_SUFFIX.items():
    key = f"HondaLatAccelFactor{suffix}Params"
    val = param_get(key)
    # Legacy: unset (1.0) or pre-fix learner stored steering angle (~8–15) in these keys.
    if val is None or val <= 1.5 or val > LEGACY_LAT_PARAM_CEILING:
      table[suffix] = float(default_mps2)
    else:
      table[suffix] = float(np.clip(val, LAT_LEARN_MIN_MPS2, LEGACY_LAT_PARAM_CEILING))
  return table


def max_lat_accel_at_speed(table: dict[str, float], v_ego_mps: float) -> float:
  return float(table[f"{lat_speed_bucket_mph(v_ego_mps):02d}"])


def update_max_lat_accel_learned(
  table: dict[str, float],
  *,
  v_ego_mps: float,
  steer_fraction: float,
  lat_accel_abs: float,
  learning_enabled: bool,
  learn_fraction: float = 0.9,
  shrink: float = 1.0 / 1.001,
) -> None:
  """Raise the speed bucket when the EPS runs near its bound at that lateral accel."""
  if not learning_enabled or lat_accel_abs < 0.05:
    return
  suffix = f"{lat_speed_bucket_mph(v_ego_mps):02d}"
  if suffix not in table:
    return
  if steer_fraction >= learn_fraction:
    table[suffix] = min(6.0, max(table[suffix], lat_accel_abs))
  elif steer_fraction < learn_fraction * 0.8:
    # Gentle decay when not saturated so learned caps track seasonal tire wear down too.
    table[suffix] = max(LAT_LEARN_MIN_MPS2, table[suffix] * shrink)


def _model_lat_points(model) -> list[tuple[float, float, float, float]]:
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
  out: list[tuple[float, float, float, float]] = []
  for t, d, v, yaw_rate in zip(t_arr, d_arr, v_arr, yaw_arr, strict=False):
    if t < 0.05:
      continue
    v_eff = max(float(v), LAT_SLOW_MIN_SPEED_MPS * 0.5)
    lat = abs(float(v_eff) * float(yaw_rate) - ACCELERATION_DUE_TO_GRAVITY * roll)
    out.append((float(t), float(d), v_eff, lat))
  return out


def required_long_accel_for_point(
  v_ego: float,
  distance_m: float,
  v_pred: float,
  lat_pred: float,
  lat_cap: float,
) -> float | None:
  """Constant accel (m/s^2) to reach a safe speed before `distance_m` for this curvature."""
  if lat_pred <= lat_cap * LAT_SLOW_LAT_MARGIN:
    return None
  ratio = lat_cap / lat_pred
  if ratio <= 0.0:
    return LAT_SLOW_DECEL_FLOOR
  v_target = max(v_pred * math.sqrt(ratio), LAT_SLOW_MIN_SPEED_MPS)
  if v_target >= v_ego - 0.15:
    return None
  dist = max(distance_m, v_ego * LAT_SLOW_MIN_LOOKAHEAD_S, LAT_SLOW_MIN_BRAKE_DIST_M)
  return (v_target * v_target - v_ego * v_ego) / (2.0 * dist)


def raw_accel_cap_from_model(model, v_ego: float, max_lat_mps2: float) -> float | None:
  """Most restrictive accel across model plan points, or None if no slowdown needed."""
  lat_cap = LAT_SLOW_HEADROOM * max_lat_mps2
  best: float | None = None
  for _t, d, v_pred, lat_pred in _model_lat_points(model):
    a_req = required_long_accel_for_point(v_ego, d, v_pred, lat_pred, lat_cap)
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

  def update(self, model, v_ego: float, max_lat_mps2: float, plan_accel: float) -> float:
    raw = raw_accel_cap_from_model(model, v_ego, max_lat_mps2)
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