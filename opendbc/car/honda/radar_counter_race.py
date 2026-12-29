"""
Alpha longitudinal on Bosch radar cars: the stock radar stays on, and openpilot's ACC / HUD frames
are sent between the radar's own frames carrying the counter the radar will use next, so the
receiver acts on ours and drops the radar's next frame as a repeat.

Panda firmware buffers raced TX and releases each frame 5 ms after the stock radar frame it
follows, stamping radar_counter + 1 on the wire. A frame that cannot be sent at least 5 ms before
the next stock frame is skipped for that cycle, so the two never start on the bus together:

- ACC_CONTROL and ACC_CONTROL_ON (50 Hz)
- ACC_HUD (10 Hz)
- LKAS_HUD 5- or 8-byte (10 Hz), classic Bosch only. On CAN FD the radar does not send it on the
  PT bus, so openpilot's frame is sent as is.
- RADAR_LEAD on CAN FD only (5 Hz)

Classic Bosch uses PT bus 1 (no camera mirror). CAN FD uses PT bus 0 and mirrors ACC_CONTROL,
ACC_CONTROL_ON and ACC_HUD to the camera bus. Python only seeds the packer counter; panda owns
timing and the on-wire counter.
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