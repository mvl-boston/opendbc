import unittest

from opendbc.can import CANPacker
from opendbc.can.parser import CANParser
from opendbc.car import Bus
from opendbc.car.honda import hondacan
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR, DBC
from opendbc.car.honda.carstate import _stock_signal_max

DBC_NAME = DBC[CAR.HONDA_ODYSSEY_5G_MMR][Bus.pt]


class TestStockRadarPassthrough(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    car = CAR.HONDA_ODYSSEY_5G_MMR
    fingerprint = {bus: {} for bus in range(7)}
    CarInterface = interfaces[car]
    cls.CP = CarInterface.get_params(car, fingerprint, [], alpha_long=True, is_release=False, docs=False)
    cls.CAN = hondacan.CanBus(cls.CP)
  def test_stock_signal_max_or(self):
    vl = {"ACC_FAULTED": [0., 0., 1.], "CHIME": [0., 2.]}
    self.assertEqual(_stock_signal_max(vl, "ACC_FAULTED"), 1.)
    self.assertEqual(_stock_signal_max(vl, "CHIME"), 2.)
    self.assertEqual(_stock_signal_max(vl, "MISSING"), 0.)

  def test_acc_control_passthrough_packed(self):
    packer = CANPacker(DBC_NAME)
    stock = {"ACC_FAULTED": 1, "MAYBE_DISENGAGE_COMMAND": 3, "MAYBE_DISENGAGE_ALERT": 1}
    msgs = hondacan.create_acc_commands(packer, self.CAN, True, True, 0., 0., 0, self.CP, 0.,
                                        stock_acc_passthrough=stock)
    acc = next(m for m in msgs if m[0] == 0x1DF)
    parser = CANParser(DBC_NAME, [("ACC_CONTROL", 50)], 1)
    parser.update([(0, [(acc[0], acc[1], 1)])])
    vl = parser.vl["ACC_CONTROL"]
    self.assertEqual(vl["ACC_FAULTED"], 1)
    self.assertEqual(vl["MAYBE_DISENGAGE_COMMAND"], 3)
    self.assertEqual(vl["MAYBE_DISENGAGE_ALERT"], 1)

  def test_lkas_hud_passthrough_packed(self):
    packer = CANPacker(DBC_NAME)
    stock = {"RDM_PROBLEM": 1, "BEEP": 3, "LKAS_PROBLEM": 1}
    msgs = hondacan.create_lkas_hud(packer, 1, self.CP, None, True, True, False, False, {}, True, False, None,
                                  stock_passthrough=True, stock_lkas_passthrough=stock)
    parser = CANParser(DBC_NAME, [("LKAS_HUD", 10)], 1)
    parser.update([(0, [(msgs[0][0], msgs[0][1], 1)])])
    vl = parser.vl["LKAS_HUD"]
    self.assertEqual(vl["RDM_PROBLEM"], 1)
    self.assertEqual(vl["BEEP"], 3)
    self.assertEqual(vl["LKAS_PROBLEM"], 1)


if __name__ == "__main__":
  unittest.main()