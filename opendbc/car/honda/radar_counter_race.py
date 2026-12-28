"""
Alpha longitudinal on Bosch radar cars: race the stock radar's counter on the powertrain bus
so openpilot's ACC / HUD frames land ~5 ms ahead of the radar frame with the same counter.

Panda firmware buffers raced TX and releases on a timer after each matching stock radar RX,
stamping radar_counter + 1 on the wire (~5 ms lead before the stock frame with that counter):

- ACC_CONTROL (50 Hz, 15 ms delay after stock RX)
- ACC_HUD (10 Hz, 95 ms)
- LKAS_HUD 5- or 8-byte (10 Hz, 95 ms)
- RADAR_LEAD on CAN FD only (5 Hz, 195 ms)

Classic Bosch uses PT bus 1 (no camera mirror). CAN FD uses PT bus 0 and mirrors ACC/HUD/LKAS
to the camera bus. Python only seeds the packer counter; panda owns timing and the on-wire counter.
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

  def next_counter(self) -> int:
    # Longitudinal race: always lead the radar's next counter by one step (+1, not +2).
    if self.last_radar_counter is not None and self.ticks_since_radar == 0:
      return (self.last_radar_counter + 1) % self.counter_mod
    if self.last_sent_counter is not None:
      return (self.last_sent_counter + 1) % self.counter_mod
    return 0