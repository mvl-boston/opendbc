"""
Alpha longitudinal on Bosch radar cars: race the stock radar's counter on the powertrain bus
so openpilot's ACC / HUD frames land ~5 ms ahead of the radar frame with the same counter.

Panda firmware buffers these TXes and releases them on a timer after each stock radar RX on the
PT bus (stamping radar_counter + 1). The counter/timing logic here only seeds values for the
packer; the stamped counter on the wire comes from panda (see radar_steer_bypass.py).
"""

from opendbc.car.honda.radar_steer_bypass import COUNTER_MOD, RadarSteerBypass

TX_LATENCY_MS_RADAR_LONG = 5.0

ACC_CONTROL_PERIOD_MS = 20.0   # 50 Hz
ACC_HUD_PERIOD_MS = 100.0      # 10 Hz
LKAS_HUD_PERIOD_MS = 100.0     # 10 Hz
RADAR_LEAD_PERIOD_MS = 200.0   # 5 Hz on CAN FD


class RadarCounterRace(RadarSteerBypass):
  def __init__(self, period_ms: float, tx_latency_ms: float = TX_LATENCY_MS_RADAR_LONG,
               counter_mod: int = COUNTER_MOD):
    super().__init__(period_ms=period_ms, counter_mod=counter_mod, tx_latency_ms=tx_latency_ms, enable_feedback=False)

  def update(
    self,
    radar_counters: list[int],
    requesting: bool = False,
    eps_active: bool = True,
    feedback_valid: bool = False,
  ) -> None:
    super().update(radar_counters, requesting=requesting, eps_active=eps_active, feedback_valid=feedback_valid)