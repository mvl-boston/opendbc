import unittest

from opendbc.car.honda import hud_objects


class TestLeadLaneOffsetSmoother(unittest.TestCase):
  def test_snaps_on_id_change(self):
    s = hud_objects.LeadLaneOffsetSmoother()
    assert s.update(1.0, 1, 0.0) == 1.0
    assert s.update(0.0, 2, 0.1) == 0.0

  def test_filters_step(self):
    s = hud_objects.LeadLaneOffsetSmoother()
    s.update(0.0, 1, 0.0)
    y = s.update(1.0, 1, 0.02)
    assert 0.0 < y < 1.0


class TestLeadGate(unittest.TestCase):
  def test_prob_thresholds_are_sane(self):
    assert hud_objects.LEAD_PROB_ON >= 0.25
    assert hud_objects.LEAD_PROB_OFF < hud_objects.LEAD_PROB_ON

  def test_gate_drops_low_confidence_after_hold(self):
    author = hud_objects.HudObjectAuthor()
    now = 1000.0
    author._gate_lead(hud_objects.ModelLead(True, 30.0, 0.0, -5.0, prob=0.9), now)
    dip = hud_objects.ModelLead(False, 10.0, 0.0, 0.0, prob=0.08)
    assert author._gate_lead(dip, now + 0.1).status  # drop-hold bridges sub-threshold dip
    assert not author._gate_lead(dip, now + 0.1 + hud_objects.LEAD_HOLD_S).status


if __name__ == "__main__":
  unittest.main()