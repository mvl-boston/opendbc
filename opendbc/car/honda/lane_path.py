# Render OpenPilot's road lanes on the Honda Bosch radarless dash
from dataclasses import dataclass

import numpy as np

NUM_INDICES = 10
OFFSETS_PER_INDEX = 4
NUM_PTS = NUM_INDICES * OFFSETS_PER_INDEX  # 40 lateral offsets, near->far

# LANE_PATH is a 40-point path: each point is a lateral offset from the car's center line at a
# look-ahead distance (up to 100 m). All zeros = perfectly straight lane ahead.
# The message encodes these 40 offsets as 10 MUX indices x 4 offsets each. The camera repeats every index
# across 4 redundant banks: MUX = index + bank*16
# We cycle all 40 MUX values bank-major at ~50 Hz so each index refreshes evenly.
# MUX values: 1-10, 17-26, 33-42, 49-58
# logical index = (mux-1) % 16.
MUX_CYCLE = tuple(idx + bank * 16 for bank in range(4) for idx in range(1, NUM_INDICES + 1))

OFFSET_UNAVAILABLE = 2047  # camera's "no point" sentinel (12-bit signed max)
OFFSET_VALID_MAX = 2046    # clamp real offsets below the sentinel

# Slew-rate limit on the displayed path: the model's lane prediction can jump frame-to-frame when it
# is uncertain, and the dash lanes jump with it. Cap how far each displayed offset may move per
# update so a full swing from center (0) to full scale (OFFSET_VALID_MAX, max turn) takes
# SLEW_FULL_SCALE_SECONDS. The carcontroller refits the path at 50 Hz on both the radarless
# (frame % 2 == 0) and CAN FD (radar 50 Hz tick) paths.
SLEW_UPDATE_RATE_HZ = 50.0
SLEW_FULL_SCALE_SECONDS = 2.0  # center -> max turn takes this long
SLEW_MAX_STEP = OFFSET_VALID_MAX / (SLEW_FULL_SCALE_SECONDS * SLEW_UPDATE_RATE_HZ)  # raw units per update

D_NEAR = 2.0
D_MAX = 100.0
LOOKAHEAD = np.linspace(D_NEAR, D_MAX, NUM_PTS)               # look-ahead distance of each offset


@dataclass(frozen=True)
class _HudDashCalib:
  """Camera dash encoding vs modelV2 (meters, +left)."""
  gain_a: float
  gain_b: float
  gain_c: float
  lat_scale: float          # HUD LAT_DIST / (yRel - lane center) at lead distance
  long_scale: float         # HUD LONG_DIST / model x
  lane_width_default: int   # LKAS_HUD_2 LANE_WIDTH at reference lane span
  lane_width_display_scale: float
  dash_half_offset: float   # m, half lane width at reference mapping


# Radarless: factory LKAS on buses 0/2 vs modelV2 on dashcam route ad9840558640c31d|00000074--7197376a05
# (10.8k mux pairs bus0==bus2; PATH_OFFSET gain; HUD lead LAT vs lane-center offset at d).
_RADARLESS = _HudDashCalib(
  gain_a=6.90,
  gain_b=-0.0136,
  gain_c=0.000338,
  lat_scale=0.21,
  long_scale=1.0,
  lane_width_default=32,
  lane_width_display_scale=1.0,
  dash_half_offset=1.65,
)

# CAN FD: stock radar LANE_PATH law + lead LAT_SCALE from pre-display stack (see a02b344 era
# lane_path: factory ACC route 3792d010590cb83a|00000107 regression for gain; LAT_SCALE 0.35
# with curve_boost on authored lanes).
_CANFD = _HudDashCalib(
  gain_a=29.3,
  gain_b=0.243,
  gain_c=-0.00228,
  lat_scale=0.35,
  long_scale=1.0,
  lane_width_default=32,
  lane_width_display_scale=1.0,
  dash_half_offset=1.65,
)


def dash_calib(canfd: bool) -> _HudDashCalib:
  return _CANFD if canfd else _RADARLESS


def path_gain_at(d: float, canfd: bool = False) -> float:
  c = dash_calib(canfd)
  d = min(max(float(d), D_NEAR), D_MAX)
  return c.gain_a + c.gain_b * d + c.gain_c * d * d


def path_gain(canfd: bool = False):
  """Per LOOKAHEAD index: raw PATH_OFFSET units per meter of lateral."""
  c = dash_calib(canfd)
  return c.gain_a + c.gain_b * LOOKAHEAD + c.gain_c * LOOKAHEAD ** 2


# Shared names (arrays at LOOKAHEAD); call sites pass canfd into path_gain() / encode helpers.
GAIN_RADARLESS = path_gain(False)
GAIN_CANFD = path_gain(True)


def curve_boost(d: float) -> float:
  """CAN FD: ratio of stock radar gain to radarless camera gain at distance d (lead icon alignment)."""
  return path_gain_at(d, True) / path_gain_at(d, False)


def hud_lat_scale(canfd: bool, d: float | None = None) -> float:
  """Scale from meters lateral offset from lane center to HUD LAT_DIST."""
  return dash_calib(canfd).lat_scale


def lane_center_lateral_at(model, d: float, center_lat=None) -> float | None:
  """Dash lane-center lateral (+left, m) at look-ahead d; same source as drawn LANE_PATH.
  `center_lat` = this model's dash_center_lateral(), for callers that already have it."""
  lat = center_lat if center_lat is not None else dash_center_lateral(model)
  if lat is None:
    return None
  d = min(max(float(d), D_NEAR), D_MAX)
  return float(np.interp(d, LOOKAHEAD, lat))


def lead_lateral_offset_m(y_rel: float, d_rel: float, model, center_lat=None) -> float:
  """Lead lateral vs the lane center we draw at the lead's distance (m, +left)."""
  y0 = lane_center_lateral_at(model, d_rel, center_lat)
  return y_rel - (y0 if y0 is not None else 0.0)


def hud_lead_lateral_m(y_rel: float, d_rel: float, model, canfd: bool = False, center_lat=None) -> float:
  """HUD LAT_DIST: scaled lane-relative offset (m). Dash draws this on the slewed LANE_PATH, not ego-y."""
  return hud_lat_scale(canfd, d_rel) * lead_lateral_offset_m(y_rel, d_rel, model, center_lat)


def hud_lead_longitudinal_m(x_rel: float, canfd: bool = False) -> float:
  return hud_long_scale(canfd) * x_rel


def hud_long_scale(canfd: bool) -> float:
  return dash_calib(canfd).long_scale


LANE_LINE_ON = 3            # LEFT_LANE / RIGHT_LANE shown value
LANE_LENGTH_MAX_VALUE = 33  # full dash reach (have not seen/tested higher)
LANE_WIDTH_DEFAULT = _RADARLESS.lane_width_default
LANE_WIDTH_MAX_VALUE = 63   # LKAS_HUD_2 LANE_WIDTH is 6 bits
LANE_WIDTH_DISPLAY_SCALE = _RADARLESS.lane_width_display_scale
LANE_WIDTH_MEASURE_X = 0.0  # ego-lane separation is flat enough near the bumper to use x=0
# Typical US lane span (m): sets lane-width slew rate only, not a target clamp.
LANE_WIDTH_TYPICAL_MIN_M = 3.0
LANE_WIDTH_TYPICAL_MAX_M = 3.7
WIDTH_SLEW_FULL_SCALE_SECONDS = 5.0
DASH_HALF_OFFSET = _RADARLESS.dash_half_offset
LANE_IDX_LEFT, LANE_IDX_RIGHT = 1, 2
EDGE_IDX_LEFT, EDGE_IDX_RIGHT = 0, 1
# Honda dash lane-width scalar (not PATH_OFFSET gain units): 32 at a typical US lane until calibrated.
LANE_WIDTH_TYPICAL_LANE_M = 2.0 * DASH_HALF_OFFSET
# modelV2.meta lane-change ordinals (cereal/log.capnp LaneChangeState / LaneChangeDirection)
LC_STATE_OFF = 0
LC_STATE_PRE = 1
LC_STATE_STARTING = 2
LC_STATE_FINISHING = 3
LC_DIR_NONE = 0
LC_DIR_LEFT = 1
LC_DIR_RIGHT = 2
DASH_PATH_FULL_LEN_SPEED = 27.0  # m/s for full draw length
DASH_PATH_LEAD_FULL_DIST = 70.0  # m lead distance for full draw length
DASH_PATH_MIN_REACH = 0.15       # min draw fraction (short stub when stopped / low speed)


def _encode(lat, canfd: bool):
  # lane-center lateral (m, +left) at each LOOKAHEAD -> raw offsets; stock offset = -OP lateral
  gain = path_gain(canfd)
  raw = np.clip(np.round(-gain * np.asarray(lat, dtype=float)), -OFFSET_VALID_MAX, OFFSET_VALID_MAX)
  return [int(v) for v in raw]


def encode_lane_path(x, y, canfd: bool = False):
  """OP lane center (x, y arrays, m, +left) -> 40 raw offsets. All-unavailable if the lane doesn't reach D_MAX."""
  x = np.asarray(x, dtype=float)
  y = np.asarray(y, dtype=float)
  if x.size < 2 or x.max() < D_MAX:
    return [OFFSET_UNAVAILABLE] * NUM_PTS
  return _encode(np.interp(LOOKAHEAD, x, y), canfd)


# Stock CAN FD radar LANE_PATH behavior (decoded from MDX factory ACC logs with lane lines displayed):
# the path is always a contiguous valid prefix terminated in-band with OFFSET_UNAVAILABLE, at most 24 of
# the 40 points are ever valid (typically 22-23), and the "no lane" idle is 6 valid zero offsets — never
# all-unavailable. There is no LKAS_HUD_2 on this platform, so the dash derives the drawn lane length
# from the in-band terminator; a never-terminated 40-point path renders nothing.
CANFD_MAX_VALID_PTS = 23
CANFD_MIN_VALID_PTS = 6
CANFD_IDLE_OFFSETS = [0] * CANFD_MIN_VALID_PTS + [OFFSET_UNAVAILABLE] * (NUM_PTS - CANFD_MIN_VALID_PTS)

# Stock valid-point count is a linear function of ego speed alone: len = 6.74 + 0.862*vEgo (m/s), clamped
# to [6, 23]. Fit from the factory lanes-on route (~1200 RADAR_LEAD frames vs wheel speed; residuals flat
# against lead distance, so no lead term). At city speed this is roughly double a plain 23*vEgo/27 ramp
# (e.g. 16 points at 38 km/h where the ramp gives 9); matching it matters because the dash never rendered
# openpilot's shorter-than-stock paths.
CANFD_LEN_INTERCEPT = 6.74
CANFD_LEN_SLOPE = 0.862  # points per m/s


def canfd_lane_length(dash_lane) -> int:
  """Valid-point count of the stock-form path. The stock radar mirrors this in RADAR_LEAD's
  LANE_PATH_LENGTH signal (6 when idle), which the dash cross-checks against the in-band terminator."""
  if dash_lane.reach <= 0.0 or dash_lane.offsets[0] == OFFSET_UNAVAILABLE:
    return CANFD_MIN_VALID_PTS
  n = round(CANFD_LEN_INTERCEPT + CANFD_LEN_SLOPE * dash_lane.v_ego)
  return max(CANFD_MIN_VALID_PTS, min(CANFD_MAX_VALID_PTS, n))


def canfd_lane_offsets(dash_lane) -> list[int]:
  """Reshape a DashLane's 40 offsets into the stock CAN FD radar form: a terminated valid prefix whose
  length scales with reach, or the stock idle pattern when there is nothing to draw."""
  if dash_lane.reach <= 0.0 or dash_lane.offsets[0] == OFFSET_UNAVAILABLE:
    return CANFD_IDLE_OFFSETS
  n_valid = canfd_lane_length(dash_lane)
  return list(dash_lane.offsets[:n_valid]) + [OFFSET_UNAVAILABLE] * (NUM_PTS - n_valid)


def create_lane_path(packer, bus, offsets, mux):
  """Pack one LANE_PATH frame for `mux` (one of MUX_CYCLE) from the 40-offset array."""
  base = ((mux - 1) % 16) * OFFSETS_PER_INDEX
  values = {
    "MUX": mux,
    "PATH_OFFSET_1": offsets[base + 0],
    "PATH_OFFSET_2": offsets[base + 1],
    "PATH_OFFSET_3": offsets[base + 2],
    "PATH_OFFSET_4": offsets[base + 3],
  }
  return packer.make_can_msg("LANE_PATH", bus, values)


def encode_lane_width(width_m: float | None) -> int:
  """Model lane width (m) -> LKAS_HUD_2 LANE_WIDTH. Scales around LANE_WIDTH_DEFAULT at typical lane width."""
  if width_m is None or width_m <= 0.0:
    return LANE_WIDTH_DEFAULT
  raw = round(LANE_WIDTH_DEFAULT * LANE_WIDTH_DISPLAY_SCALE * width_m / LANE_WIDTH_TYPICAL_LANE_M)
  return int(max(0, min(LANE_WIDTH_MAX_VALUE, raw)))


def decode_lane_width(encoded: float) -> float:
  """Slewed LKAS_HUD_2 LANE_WIDTH -> lateral span (m) for lane-change snap (inverse of encode_lane_width)."""
  scale = LANE_WIDTH_DEFAULT * LANE_WIDTH_DISPLAY_SCALE
  if encoded <= 0.0 or scale <= 0.0:
    return LANE_WIDTH_TYPICAL_LANE_M
  return encoded * LANE_WIDTH_TYPICAL_LANE_M / scale


def _lc_meta_int(enum_val, name_map: dict[str, int]) -> int | None:
  """Read a cereal union enum from modelV2.meta as an int, without importing cereal."""
  if enum_val is None:
    return None
  try:
    return int(enum_val)
  except (TypeError, ValueError):
    key = str(enum_val).split(".")[-1].rstrip(">").lower()
    return name_map.get(key)


_LC_STATE_NAMES = {
  "off": LC_STATE_OFF,
  "prelanechange": LC_STATE_PRE,
  "lanechangestarting": LC_STATE_STARTING,
  "lanechangefinishing": LC_STATE_FINISHING,
}
_LC_DIR_NAMES = {
  "none": LC_DIR_NONE,
  "left": LC_DIR_LEFT,
  "right": LC_DIR_RIGHT,
}


def model_lane_change_meta(model) -> tuple[int | None, int | None]:
  """(laneChangeState, laneChangeDirection) from modelV2.meta, or (None, None)."""
  meta = getattr(model, "meta", None)
  if meta is None:
    return None, None
  state = _lc_meta_int(getattr(meta, "laneChangeState", None), _LC_STATE_NAMES)
  direction = _lc_meta_int(getattr(meta, "laneChangeDirection", None), _LC_DIR_NAMES)
  return state, direction


WIDTH_SLEW_MAX_STEP = (
  (encode_lane_width(LANE_WIDTH_TYPICAL_MAX_M) - encode_lane_width(LANE_WIDTH_TYPICAL_MIN_M))
  / (WIDTH_SLEW_FULL_SCALE_SECONDS * SLEW_UPDATE_RATE_HZ)
)


def _poly_y(poly, d: float) -> float | None:
  x = np.asarray(poly.x, dtype=float)
  y = np.asarray(poly.y, dtype=float)
  if x.size < 2:
    return None
  return float(np.interp(d, x, y))


def _dash_model_ok(model) -> bool:
  return (model is not None and len(model.laneLines) >= 3 and len(model.laneLineProbs) >= 3
          and len(model.roadEdges) >= 2)


def side_lateral_at(model, side: str, d: float) -> float | None:
  """Lateral (m, +left) of one dash boundary at look-ahead d: ego lane line when prob > 0 and in range, else road edge."""
  lane_i = LANE_IDX_LEFT if side == "left" else LANE_IDX_RIGHT
  edge_i = EDGE_IDX_LEFT if side == "left" else EDGE_IDX_RIGHT
  prob = float(model.laneLineProbs[lane_i])
  lls, edges = model.laneLines, model.roadEdges
  if prob > 0.0:
    x = np.asarray(lls[lane_i].x, dtype=float)
    if x.size >= 2 and d <= float(x.max()):
      y = _poly_y(lls[lane_i], d)
      if y is not None:
        return y
  if len(edges) > edge_i:
    return _poly_y(edges[edge_i], d)
  return None


def _poly_xy(poly) -> tuple[np.ndarray, np.ndarray] | None:
  x = np.asarray(poly.x, dtype=float)
  if x.size < 2:
    return None
  return x, np.asarray(poly.y, dtype=float)


def _side_lateral(model, side: str) -> np.ndarray | None:
  """side_lateral_at() for every LOOKAHEAD point at once. This runs in card's 100 Hz loop, and each
  capnp list -> numpy conversion costs far more than the interpolation, so convert each polyline once."""
  lane_i = LANE_IDX_LEFT if side == "left" else LANE_IDX_RIGHT
  edge_i = EDGE_IDX_LEFT if side == "left" else EDGE_IDX_RIGHT
  lane = _poly_xy(model.laneLines[lane_i]) if float(model.laneLineProbs[lane_i]) > 0.0 else None
  if lane is not None:
    in_range = LOOKAHEAD <= float(lane[0].max())
    if in_range.all():
      return np.interp(LOOKAHEAD, *lane)
  edges = model.roadEdges
  edge = _poly_xy(edges[edge_i]) if len(edges) > edge_i else None
  if edge is None:
    return None
  out = np.interp(LOOKAHEAD, *edge)
  if lane is not None:
    out[in_range] = np.interp(LOOKAHEAD[in_range], *lane)
  return out


def dash_center_lateral(model) -> np.ndarray | None:
  """Centerline lateral (m) at each LOOKAHEAD point; None when the model cannot cover the full path."""
  if not _dash_model_ok(model):
    return None
  yl = _side_lateral(model, "left")
  if yl is None:
    return None
  yr = _side_lateral(model, "right")
  if yr is None:
    return None
  return (yl + yr) * 0.5


def encode_dash_lane_path(model, canfd: bool = False, center_lat=None) -> list[int]:
  """modelV2 -> 40 raw LANE_PATH offsets (always-on dash path with road-edge fallback)."""
  lat = center_lat if center_lat is not None else dash_center_lateral(model)
  if lat is None:
    return [OFFSET_UNAVAILABLE] * NUM_PTS
  return _encode(lat, canfd)


def lane_width_from_model(model) -> float | None:
  """Ego lane width (m) at LANE_WIDTH_MEASURE_X when both lane-line probs are positive."""
  if not _dash_model_ok(model):
    return None
  if model.laneLineProbs[LANE_IDX_LEFT] <= 0.0 or model.laneLineProbs[LANE_IDX_RIGHT] <= 0.0:
    return None
  xq = LANE_WIDTH_MEASURE_X
  yl = side_lateral_at(model, "left", xq)
  yr = side_lateral_at(model, "right", xq)
  if yl is None or yr is None:
    return None
  return abs(yl - yr)


def edge_width_from_model(model) -> float | None:
  """Road-edge separation (m) at LANE_WIDTH_MEASURE_X."""
  if not _dash_model_ok(model):
    return None
  yl = _poly_y(model.roadEdges[EDGE_IDX_LEFT], LANE_WIDTH_MEASURE_X)
  yr = _poly_y(model.roadEdges[EDGE_IDX_RIGHT], LANE_WIDTH_MEASURE_X)
  if yl is None or yr is None:
    return None
  return abs(yl - yr)


def create_lkas_hud_2(packer, bus, counter_2, reach=1.0, lane_cross=0, left_line=True, right_line=True,
                      lane_width: int | None = None):
  """Pack one LKAS_HUD_2 frame enabling the dash lane lines."""
  lane_length = max(0, min(LANE_LENGTH_MAX_VALUE, round(reach * LANE_LENGTH_MAX_VALUE)))
  shown = lane_length > 0   # no length -> drop the lane lines
  values = {
    "COUNTER_2": counter_2,
    "SET_ME_X01": 1,
    "LANE_WIDTH": LANE_WIDTH_DEFAULT if lane_width is None else lane_width,
    "LEFT_LANE": LANE_LINE_ON if (shown and left_line) else 0,
    "RIGHT_LANE": LANE_LINE_ON if (shown and right_line) else 0,
    "LEFT_LANE_CROSSED": 1 if (shown and lane_cross < 0) else 0,
    "RIGHT_LANE_CROSSED": 1 if (shown and lane_cross > 0) else 0,
    "LANE_LENGTH": lane_length,
  }
  return packer.make_can_msg("LKAS_HUD_2", bus, values)


# ---- Fit dash lane from modelV2 ---------------------------------------------------------------

@dataclass
class DashLane:
  offsets: list[int]   # 40 raw LANE_PATH offsets (all OFFSET_UNAVAILABLE when blank)
  reach: float         # rendered length fraction (0 = draw nothing)
  left_line: bool
  right_line: bool
  lane_width: int = LANE_WIDTH_DEFAULT  # LKAS_HUD_2 stripe width (radarless only)
  lane_cross: int = 0
  v_ego: float = 0.0   # m/s at fit time; drives the CAN FD valid-point count (stock law is speed-only)


class LanePathFitter:
  """Builds OP's lane-center path from modelV2 for the radarless dash (always shown when model is valid)."""
  def __init__(self):
    self._displayed = None  # slewed float copy of the 40 raw offsets currently on the dash
    self._displayed_lane_width: float | None = None
    self._lc_state_prev: int | None = None
    self._center_lat0_prev: float | None = None

  @staticmethod
  def _lc_raw_sign(direction: int) -> float:
    return -1.0 if direction == LC_DIR_LEFT else 1.0

  def _snap_lane_width_m(self) -> float:
    """Lateral span (m) of one displayed stripe — the slewed HUD width, not the fixed typical lane."""
    if self._displayed_lane_width is None:
      return decode_lane_width(LANE_WIDTH_DEFAULT)
    return decode_lane_width(self._displayed_lane_width)

  @staticmethod
  def _lane_change_raw_shift(canfd: bool, width_m: float) -> np.ndarray:
    """PATH_OFFSET delta (per look-ahead) for shifting the displayed path one stripe width laterally."""
    return np.asarray(path_gain(canfd), dtype=float) * width_m

  def _apply_lane_width_snap(self, canfd: bool, direction: int) -> None:
    """Shift the slewed path by one displayed stripe width in the lane-change direction."""
    if self._displayed is None or direction not in (LC_DIR_LEFT, LC_DIR_RIGHT):
      return
    self._displayed = self._displayed + self._lc_raw_sign(direction) * self._lane_change_raw_shift(
      canfd, self._snap_lane_width_m())

  def _lc_slew_target(self, target: np.ndarray, canfd: bool, model, center_lat=None) -> np.ndarray:
    """While laneChangeStarting, slew toward raw center only if it moves with intent; else one stripe ahead."""
    state, direction = model_lane_change_meta(model)
    lat = center_lat if center_lat is not None else dash_center_lateral(model)
    g0 = path_gain(canfd)[0]
    lat0 = float(lat[0]) if lat is not None else float(target[0]) / abs(g0)
    if state != LC_STATE_STARTING or direction not in (LC_DIR_LEFT, LC_DIR_RIGHT):
      self._center_lat0_prev = lat0
      return target
    delta_lat = 0.0 if self._center_lat0_prev is None else lat0 - self._center_lat0_prev
    self._center_lat0_prev = lat0
    # LC left: center moves +y; LC right: center moves -y
    intent_sign = 1.0 if direction == LC_DIR_LEFT else -1.0
    if delta_lat * intent_sign > 0:
      return target
    shift = self._lc_raw_sign(direction) * self._lane_change_raw_shift(canfd, self._snap_lane_width_m())
    return target + shift

  def _maybe_snap_lane_change_meta(self, model, canfd: bool) -> None:
    """Rising edge into laneChangeStarting: one stripe-width snap (modeld copies DesireHelper state)."""
    if self._displayed is None:
      return
    state, direction = model_lane_change_meta(model)
    if state is None:
      return
    prev = self._lc_state_prev if self._lc_state_prev is not None else LC_STATE_OFF
    if state == LC_STATE_STARTING and prev != LC_STATE_STARTING:
      self._apply_lane_width_snap(canfd, direction)
    self._lc_state_prev = state

  def _slew(self, offsets, canfd: bool = False, model=None, center_lat=None):
    """Rate-limit the displayed offsets toward the new fit (SLEW_MAX_STEP per update) so the dash
    lane can't jump when the model's prediction jumps. An all-sentinel fit (path short of D_MAX)
    draws nothing, so pass it through and reset; likewise start at the fit when nothing was drawn
    (no visible jump either way)."""
    if offsets[0] == OFFSET_UNAVAILABLE:
      self._displayed = None
      self._displayed_lane_width = None
      self._lc_state_prev = None
      self._center_lat0_prev = None
      return offsets
    target = np.asarray(offsets, dtype=float)
    if self._displayed is None:
      self._displayed = target
      if model is not None:
        state, _ = model_lane_change_meta(model)
        if state is not None:
          self._lc_state_prev = state
    else:
      slew_target = self._lc_slew_target(target, canfd, model, center_lat) if model is not None else target
      if model is not None:
        self._maybe_snap_lane_change_meta(model, canfd)
      self._displayed = self._displayed + np.clip(slew_target - self._displayed, -SLEW_MAX_STEP, SLEW_MAX_STEP)
    return [int(v) for v in np.round(self._displayed)]

  def _slew_lane_width(self, target: int) -> int:
    """Rate-limit LKAS_HUD_2 LANE_WIDTH toward the new fit (see WIDTH_SLEW_MAX_STEP)."""
    t = float(target)
    if self._displayed_lane_width is None:
      self._displayed_lane_width = t
    else:
      step = WIDTH_SLEW_MAX_STEP
      self._displayed_lane_width += np.clip(t - self._displayed_lane_width, -step, step)
    return int(round(self._displayed_lane_width))

  def update(self, model, v_ego, lead_d, canfd: bool = False) -> DashLane:
    """`model` = modelV2 (None when invalid); `v_ego` m/s; `lead_d` lead distance m (0 = none). Returns a DashLane.
    Lane lines with prob > 0 are used where they exist; prob == 0 or beyond lane-line reach uses road edges.
    Returns blank when the model cannot build a full path or reach rounds to zero."""
    blank = DashLane([OFFSET_UNAVAILABLE] * NUM_PTS, 0.0, False, False)

    if not _dash_model_ok(model):
      self._displayed = None
      self._displayed_lane_width = None
      self._lc_state_prev = None
      self._center_lat0_prev = None
      return blank

    reach = float(np.clip(max(v_ego / DASH_PATH_FULL_LEN_SPEED, lead_d / DASH_PATH_LEAD_FULL_DIST, DASH_PATH_MIN_REACH), 0.0, 1.0))
    if round(reach * LANE_LENGTH_MAX_VALUE) <= 0:
      self._displayed = None
      self._displayed_lane_width = None
      self._lc_state_prev = None
      self._center_lat0_prev = None
      return blank

    width_m = lane_width_from_model(model)
    if width_m is None:
      width_m = edge_width_from_model(model)
    target_width = encode_lane_width(width_m)
    center_lat = dash_center_lateral(model)
    offsets = self._slew(encode_dash_lane_path(model, canfd, center_lat), canfd, model, center_lat)
    if offsets[0] == OFFSET_UNAVAILABLE:
      self._displayed = None
      self._displayed_lane_width = None
      self._lc_state_prev = None
      self._center_lat0_prev = None
      return blank
    lane_width = self._slew_lane_width(target_width)
    return DashLane(offsets, reach, True, True, lane_width=lane_width, v_ego=v_ego)
