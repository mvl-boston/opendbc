import math
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from opendbc.car.honda import hud_objects, lane_path


def model_at(center_y, lane_probs=(1.0, 1.0), lane_x_max=110.0, road_center_y=None):
  """Fake modelV2: ego lane lines (+ road edges) long enough for a full dash path."""
  x_long = list(np.linspace(0.0, 110.0, 23))
  if lane_x_max >= 110.0:
    x_lane = x_long
  else:
    x_lane = list(np.linspace(0.0, lane_x_max, max(3, int(23 * lane_x_max / 110.0))))

  def line(y, xs):
    return SimpleNamespace(x=list(xs), y=[y] * len(xs))

  yl = center_y + 1.65
  yr = center_y - 1.65
  rc = center_y if road_center_y is None else road_center_y
  edge_yl = rc + 2.0
  edge_yr = rc - 2.0
  m = SimpleNamespace(
    laneLines=[line(center_y + 3.3, x_long), line(yl, x_lane), line(yr, x_lane), line(center_y - 3.3, x_long)],
    laneLineProbs=[0.0, lane_probs[0], lane_probs[1], 0.0],
    roadEdges=[line(edge_yl, x_long), line(edge_yr, x_long)],
  )
  m.meta = SimpleNamespace(
    laneChangeState=lane_path.LC_STATE_OFF,
    laneChangeDirection=lane_path.LC_DIR_NONE,
  )
  return m


def model_lane_change(center_y, state, direction, **kwargs):
  m = model_at(center_y, **kwargs)
  m.meta.laneChangeState = state
  m.meta.laneChangeDirection = direction
  return m


V_EGO = 30.0


def dash_offsets(center_y, **kwargs):
  return lane_path.encode_dash_lane_path(model_at(center_y, **kwargs))


class TestLanePathSlew(unittest.TestCase):
  def test_first_fit_shown_unslewed(self):
    fitter = lane_path.LanePathFitter()
    dl = fitter.update(model_at(-2.0), V_EGO, 0.0)
    assert dl.offsets == dash_offsets(-2.0)

  def test_step_is_rate_limited(self):
    fitter = lane_path.LanePathFitter()
    prev = fitter.update(model_at(0.0), V_EGO, 0.0).offsets
    assert all(o == 0 for o in prev)

    target = dash_offsets(-2.0)
    max_step = math.ceil(lane_path.SLEW_MAX_STEP)
    for _ in range(10):
      cur = fitter.update(model_at(-2.0), V_EGO, 0.0).offsets
      for p, c, t in zip(prev, cur, target, strict=True):
        assert abs(c - p) <= max_step
        assert abs(t - c) <= abs(t - p)
      prev = cur
    assert prev == target

  def test_full_scale_takes_two_seconds(self):
    # Radarless gain at -100 m lateral does not hit OFFSET_VALID_MAX; CAN FD would saturate early.
    fitter = lane_path.LanePathFitter()
    fitter.update(model_at(0.0), V_EGO, 0.0)
    m = model_at(-100.0)
    target = lane_path.encode_dash_lane_path(m, canfd=False)
    assert max(abs(t) for t in target) < lane_path.OFFSET_VALID_MAX

    n_updates = round(lane_path.SLEW_FULL_SCALE_SECONDS * lane_path.SLEW_UPDATE_RATE_HZ)
    for _ in range(10):
      assert fitter.update(m, V_EGO, 0.0, canfd=False).offsets != target
    for _ in range(10, n_updates):
      fitter.update(m, V_EGO, 0.0, canfd=False)
    assert fitter.update(m, V_EGO, 0.0, canfd=False).offsets == target

  def test_blank_resets_slew(self):
    fitter = lane_path.LanePathFitter()
    fitter.update(model_at(0.0), V_EGO, 0.0)
    dl = fitter.update(None, V_EGO, 0.0)
    assert dl.offsets == [lane_path.OFFSET_UNAVAILABLE] * lane_path.NUM_PTS
    dl = fitter.update(model_at(-2.0), V_EGO, 0.0)
    assert dl.offsets == dash_offsets(-2.0)

  def test_short_lane_uses_road_edge_beyond_lane_end(self):
    # Lane paint ends early; far look-aheads follow the road-edge center, not blank.
    m = model_at(-1.0, lane_x_max=50.0, road_center_y=0.0)
    dl = lane_path.LanePathFitter().update(m, V_EGO, 0.0)
    assert dl.offsets[0] != lane_path.OFFSET_UNAVAILABLE
    full_lane = dash_offsets(-1.0, lane_x_max=110.0, road_center_y=0.0)
    assert dl.offsets[0] == full_lane[0]
    assert dl.offsets[-1] != full_lane[-1]

  def test_always_shows_side_flags(self):
    m = model_at(0.0, lane_probs=(0.0, 0.0))
    dl = lane_path.LanePathFitter().update(m, V_EGO, 0.0)
    assert dl.left_line and dl.right_line
    assert dl.offsets[0] != lane_path.OFFSET_UNAVAILABLE

  def test_reach_follows_stock_speed_law_not_lead(self):
    fitter = lane_path.LanePathFitter()
    m = model_at(0.0)
    dl_slow = fitter.update(m, 15.0, 0.0)
    dl_with_far_lead = lane_path.LanePathFitter().update(m, 15.0, 80.0)
    expected = lane_path.dash_reach_from_speed(15.0)
    assert abs(dl_slow.reach - expected) < 1e-9
    assert dl_with_far_lead.reach == dl_slow.reach
    assert round(dl_slow.reach * lane_path.LANE_LENGTH_MAX_VALUE) == 21

  def test_lane_change_meta_snap_on_starting_edge(self):
    fitter = lane_path.LanePathFitter()
    fitter.update(model_lane_change(0.0, lane_path.LC_STATE_OFF, lane_path.LC_DIR_NONE), V_EGO, 0.0)
    base = fitter.update(model_lane_change(0.0, lane_path.LC_STATE_OFF, lane_path.LC_DIR_NONE), V_EGO, 0.0).offsets[0]
    assert fitter._displayed_lane_width is not None
    width_m = lane_path.decode_lane_width(fitter._displayed_lane_width)
    shift = int(round(lane_path.GAIN_RADARLESS[0] * width_m))
    snapped = fitter.update(
      model_lane_change(0.0, lane_path.LC_STATE_STARTING, lane_path.LC_DIR_RIGHT), V_EGO, 0.0,
    ).offsets[0]
    max_step = math.ceil(lane_path.SLEW_MAX_STEP)
    assert base + shift - max_step <= snapped <= base + shift

  def test_lane_change_meta_no_double_snap_while_starting(self):
    fitter = lane_path.LanePathFitter()
    fitter.update(model_lane_change(0.0, lane_path.LC_STATE_PRE, lane_path.LC_DIR_RIGHT), V_EGO, 0.0)
    o1 = fitter.update(model_lane_change(0.0, lane_path.LC_STATE_STARTING, lane_path.LC_DIR_RIGHT), V_EGO, 0.0).offsets[0]
    o2 = fitter.update(model_lane_change(0.0, lane_path.LC_STATE_STARTING, lane_path.LC_DIR_RIGHT), V_EGO, 0.0).offsets[0]
    assert o2 == o1

  def test_lc_starting_flat_center_keeps_stripes_shifted(self):
    # Model center not moving with LC intent: slew target stays one stripe ahead of raw center.
    fitter = lane_path.LanePathFitter()
    fitter.update(model_lane_change(0.0, lane_path.LC_STATE_OFF, lane_path.LC_DIR_NONE), V_EGO, 0.0)
    fitter.update(model_lane_change(0.0, lane_path.LC_STATE_STARTING, lane_path.LC_DIR_RIGHT), V_EGO, 0.0)
    assert fitter._displayed_lane_width is not None
    width_m = lane_path.decode_lane_width(fitter._displayed_lane_width)
    shift = int(round(lane_path.GAIN_RADARLESS[0] * width_m))
    for _ in range(8):
      out = fitter.update(model_lane_change(0.0, lane_path.LC_STATE_STARTING, lane_path.LC_DIR_RIGHT), V_EGO, 0.0).offsets[0]
    assert out >= shift - math.ceil(lane_path.SLEW_MAX_STEP)

  def test_lc_starting_center_with_intent_slews_to_model(self):
    fitter = lane_path.LanePathFitter()
    fitter.update(model_lane_change(0.0, lane_path.LC_STATE_OFF, lane_path.LC_DIR_NONE), V_EGO, 0.0)
    fitter.update(model_lane_change(0.0, lane_path.LC_STATE_STARTING, lane_path.LC_DIR_RIGHT), V_EGO, 0.0)
    y = 0.0
    for _ in range(80):
      y -= 0.08
      out = fitter.update(model_lane_change(y, lane_path.LC_STATE_STARTING, lane_path.LC_DIR_RIGHT), V_EGO, 0.0).offsets
    target = dash_offsets(y)
    assert out == target


class TestLaneWidth(unittest.TestCase):
  def test_typical_lane_maps_to_scaled_width(self):
    m = model_at(0.0)
    expected = round(lane_path.LANE_WIDTH_DEFAULT * lane_path.LANE_WIDTH_DISPLAY_SCALE)
    assert lane_path.encode_lane_width(lane_path.lane_width_from_model(m)) == expected

  def test_encode_scales_and_clamps(self):
    assert lane_path.encode_lane_width(lane_path.LANE_WIDTH_TYPICAL_LANE_M) == round(
      lane_path.LANE_WIDTH_DEFAULT * lane_path.LANE_WIDTH_DISPLAY_SCALE)
    assert lane_path.encode_lane_width(None) == lane_path.LANE_WIDTH_DEFAULT
    wide = lane_path.LANE_WIDTH_TYPICAL_LANE_M * 4
    assert lane_path.encode_lane_width(wide) == lane_path.LANE_WIDTH_MAX_VALUE

  def test_fitter_sets_lane_width_with_both_lines(self):
    dl = lane_path.LanePathFitter().update(model_at(0.0), V_EGO, 0.0)
    assert dl.lane_width == round(lane_path.LANE_WIDTH_DEFAULT * lane_path.LANE_WIDTH_DISPLAY_SCALE)

  def test_lane_width_is_rate_limited(self):
    fitter = lane_path.LanePathFitter()
    narrow = model_at(0.0)
    wide = model_at(0.0)
    wide.laneLines[1].y = [y + 1.0 for y in wide.laneLines[1].y]
    wide.laneLines[2].y = [y - 1.0 for y in wide.laneLines[2].y]
    fitter.update(narrow, V_EGO, 0.0)
    w0 = fitter.update(wide, V_EGO, 0.0).lane_width
    assert w0 != lane_path.encode_lane_width(lane_path.lane_width_from_model(wide))
    assert abs(w0 - fitter.update(narrow, V_EGO, 0.0).lane_width) <= math.ceil(lane_path.WIDTH_SLEW_MAX_STEP) + 1

  def test_road_edges_when_lane_prob_zero(self):
    m = model_at(0.0, lane_probs=(0.0, 0.0))
    yl = lane_path._poly_y(m.roadEdges[0], 0.0)
    yr = lane_path._poly_y(m.roadEdges[1], 0.0)
    assert yl is not None and yr is not None
    expected = lane_path.encode_lane_width(abs(yl - yr))
    dl = lane_path.LanePathFitter().update(m, V_EGO, 0.0)
    assert dl.lane_width == expected


class TestHudDashCalib(unittest.TestCase):
  def test_curve_boost_matches_gain_ratio(self):
    d = 40.0
    ratio = lane_path.path_gain_at(d, True) / lane_path.path_gain_at(d, False)
    assert abs(lane_path.curve_boost(d) - ratio) < 1e-9

  def test_hud_lat_scale_is_platform_constant(self):
    assert lane_path.hud_lat_scale(True, 30.0) == lane_path.dash_calib(True).lat_scale
    assert lane_path.hud_lat_scale(False, 30.0) == lane_path.dash_calib(False).lat_scale

  def test_lead_on_lane_center_maps_near_zero_hud_lat(self):
    m = model_at(2.0)  # centerline at y=2m matches lead yRel 2m at bumper
    y = lane_path.hud_lead_lateral_m(2.0, 10.0, m, canfd=False)
    assert abs(y) < 0.05


class TestCenterLateralCost(unittest.TestCase):
  """dash_center_lateral runs in card's 100 Hz loop; it must stay one cheap fit per caller per tick."""

  @staticmethod
  def _per_point_center(model):
    lat = []
    for d in lane_path.LOOKAHEAD:
      yl = lane_path.side_lateral_at(model, "left", float(d))
      yr = lane_path.side_lateral_at(model, "right", float(d))
      if yl is None or yr is None:
        return None
      lat.append((yl + yr) * 0.5)
    return np.asarray(lat)

  def test_matches_per_point_lookup(self):
    curved = model_at(0.0, lane_x_max=45.0, road_center_y=0.4)
    for line in curved.laneLines + curved.roadEdges:
      line.y = [y + 0.002 * x ** 1.5 for x, y in zip(line.x, line.y, strict=True)]
    for model in (model_at(0.3), model_at(-0.5, lane_x_max=40.0, road_center_y=0.2),
                  model_at(0.0, lane_probs=(0.0, 1.0)), model_at(0.0, lane_probs=(0.0, 0.0)), curved):
      np.testing.assert_array_equal(lane_path.dash_center_lateral(model), self._per_point_center(model))

  def test_none_when_edge_missing_beyond_lane_end(self):
    model = model_at(0.0, lane_x_max=40.0)
    model.roadEdges[0] = SimpleNamespace(x=[], y=[])
    assert self._per_point_center(model) is None
    assert lane_path.dash_center_lateral(model) is None

  def test_one_fit_per_fitter_and_author_tick(self):
    packer = SimpleNamespace(make_can_msg=lambda *a: a)
    model = model_at(0.2)
    leads = [hud_objects.ModelLead(True, 30.0 + 20.0 * i, 0.5 + 2.0 * i, 0.0, prob=0.9) for i in range(3)]
    fitter, author = lane_path.LanePathFitter(), hud_objects.HudObjectAuthor()
    with mock.patch.object(lane_path, "dash_center_lateral", wraps=lane_path.dash_center_lateral) as fit:
      for tick in range(3):
        fitter.update(model, V_EGO, leads[0].dRel, canfd=True)
        assert fit.call_count == 2 * tick + 1
        author.create(packer, 0, leads[0], None, 2, 0.02 * tick, extra_leads=leads[1:], canfd=True, model=model)
        assert fit.call_count == 2 * tick + 2


class TestLanePathGain(unittest.TestCase):
  def test_canfd_gain_is_higher_than_radarless(self):
    m = model_at(-2.0)
    radarless = lane_path.encode_dash_lane_path(m, canfd=False)
    canfd = lane_path.encode_dash_lane_path(m, canfd=True)
    assert radarless != canfd
    assert all(abs(c) >= abs(r) for c, r in zip(canfd, radarless, strict=True))

  def test_radarless_fitter_uses_radarless_gain(self):
    dl = lane_path.LanePathFitter().update(model_at(-2.0), V_EGO, 0.0, canfd=False)
    assert dl.offsets == dash_offsets(-2.0)

  def test_canfd_fitter_uses_canfd_gain(self):
    dl = lane_path.LanePathFitter().update(model_at(-2.0), V_EGO, 0.0, canfd=True)
    assert dl.offsets == lane_path.encode_dash_lane_path(model_at(-2.0), canfd=True)

  def test_canfd_lane_change_snap_uses_canfd_gain(self):
    fitter = lane_path.LanePathFitter()
    fitter.update(model_lane_change(0.0, lane_path.LC_STATE_OFF, lane_path.LC_DIR_NONE), V_EGO, 0.0, canfd=True)
    base = fitter.update(
      model_lane_change(0.0, lane_path.LC_STATE_OFF, lane_path.LC_DIR_NONE), V_EGO, 0.0, canfd=True,
    ).offsets[0]
    assert fitter._displayed_lane_width is not None
    width_m = lane_path.decode_lane_width(fitter._displayed_lane_width)
    shift = int(round(lane_path.path_gain(True)[0] * width_m))
    snapped = fitter.update(
      model_lane_change(0.0, lane_path.LC_STATE_STARTING, lane_path.LC_DIR_RIGHT), V_EGO, 0.0, canfd=True,
    ).offsets[0]
    max_step = math.ceil(lane_path.SLEW_MAX_STEP)
    assert base + shift - max_step <= snapped <= base + shift


if __name__ == "__main__":
  unittest.main()