import unittest

from opendbc.can.parser import CANParser
from opendbc.car import structs
from opendbc.car.honda.hondacan import CanBus, create_lead_spoof, honda_checksum
from opendbc.car.honda.lead_spoof import LeadSpoofCamSync


class TestLeadSpoof(unittest.TestCase):
  DBC = "honda_civic_hatchback_ex_2017_can_generated"

  def test_phantom_checksum_and_counter(self):
    cp = structs.CarParams(carFingerprint="ACURA_TLX_2G")
    can = CanBus(cp)
    msgs = create_lead_spoof(can, frame_idx=9, lifecycle=267, counter=2)
    self.assertEqual(len(msgs), 5)
    for addr, dat, bus in msgs:
      self.assertEqual(can.radar, bus)
      self.assertEqual(2, (dat[-1] >> 4) & 0x3)
      self.assertEqual(honda_checksum(addr, None, bytearray(dat)), dat[-1] & 0xF)

    parser = CANParser(self.DBC, [("BOSCH_A_S00_F0", 14)], 2)
    parser.update([0, [(0x280, msgs[0][1], 2)]])
    self.assertEqual(parser.vl["BOSCH_A_S00_F0"]["STATUS"], 7)
    self.assertEqual(parser.vl["BOSCH_A_S00_F0"]["FRAME_IDX"], 9)
    self.assertEqual(parser.vl["BOSCH_A_S00_F0"]["RANGE"], 50.00736)

  def test_cam_sync_due_one_millisecond_early(self):
    sync = LeadSpoofCamSync()
    sync.frame_idx = 8
    sync.counter = 0
    sync.last_f0_nanos = 1_000_000_000
    sync.period_ns = 70_000_000

    next_slot = sync.last_f0_nanos + sync.period_ns
    self.assertFalse(sync.due(next_slot - 2_000_000))
    self.assertTrue(sync.due(next_slot - 1_000_000))
    frame_idx, counter, lifecycle = sync.predict()
    self.assertEqual((9, 1, 267), (frame_idx, counter, lifecycle))


if __name__ == "__main__":
  unittest.main()