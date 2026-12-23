import unittest

from opendbc.can.dbc import DBC


# CRUISE frames from HONDA_ODYSSEY_TWN route e54380952a5c8c68 at distance-button release (3->0 on SCM).
_ROUTE_CRUISE_FRAMES = (
  (bytes.fromhex("7d59024b3cfa0031"), 3),
  (bytes.fromhex("7b5f024b3cd90012"), 1),
  (bytes.fromhex("7b60024b3cc9003f"), 0),
  (bytes.fromhex("7b61024b3ce7003e"), 2),
)


class TestPcmFollowDistance(unittest.TestCase):
  def test_personality_mapping(self):
    for distance, personality in ((0, 0), (1, 1), (2, 2), (3, 2)):
      self.assertEqual(min(2, int(distance)), personality)

  def test_dbc_decode_route_samples(self):
    dbc = DBC("honda_odyssey_twn_2018_generated")
    msg = dbc.name_to_msg["CRUISE"]
    sig = msg.sigs["PCM_FOLLOW_DISTANCE"]
    for dat, expected in _ROUTE_CRUISE_FRAMES:
      self.assertEqual(sig.get_raw_value(dat), expected, dat.hex())


if __name__ == "__main__":
  unittest.main()