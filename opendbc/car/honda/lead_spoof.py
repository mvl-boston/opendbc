import math

# Camera slot-0 object bank, subscribed only to read the rolling COUNTER/FRAME_IDX the phantom must
# continue. These are an experimental feature's inputs, so they are subscribed with NaN frequency and
# their checksum/counter validation is disabled (see relax_cam_validation) so a mismatch can never
# invalidate the camera bus / carState.canValid.
LEAD_SPOOF_CAM_MSGS = (
  ("BOSCH_A_S00_F0", math.nan),
  ("BOSCH_A_S00_F1", math.nan),
  ("BOSCH_A_S00_F2", math.nan),
  ("BOSCH_A_S00_F3", math.nan),
  ("BOSCH_A_S00_AUX", math.nan),
)

# Camera slot-0 period on the ALT_RADAR TLX (~70 ms mean from road logs).
_DEFAULT_PERIOD_NS = 70_000_000
# Transmit 1 ms before the predicted camera slot so the radar sees the phantom on time.
_LEAD_TIME_NS = 1_000_000
# Template track lifecycle for a persistent phantom object (from captured camera object).
_PHANTOM_LIFECYCLE_SEED = 267


def relax_cam_validation(cp_cam) -> None:
  """Disable checksum/counter validation on the experimental slot-0 subscriptions.

  We only read these messages' COUNTER/FRAME_IDX; we never depend on their validity. Leaving
  validation on would let a firmware/variant mismatch fault the camera bus and disengage via
  carState.canValid, which is unacceptable for an experimental feature. The values are still
  parsed into vl, so prediction keeps working.
  """
  for name, _ in LEAD_SPOOF_CAM_MSGS:
    addr = cp_cam.dbc.name_to_msg[name].address
    state = cp_cam.message_states.get(addr)
    if state is not None:
      state.ignore_checksum = True
      state.ignore_counter = True


class LeadSpoofCamSync:
  """Track the camera's slot-0 object bank cadence and predict the next frame/counter."""

  def __init__(self):
    self.frame_idx: int | None = None
    self.counter: int | None = None
    self.last_f0_nanos: int = 0
    self.period_ns: float = _DEFAULT_PERIOD_NS
    self.sent_this_period = False
    self.phantom_lifecycle = _PHANTOM_LIFECYCLE_SEED

  def update(self, cp_cam) -> None:
    state = cp_cam.message_states.get(0x280)
    if state is None or not state.timestamps:
      return

    ts = state.timestamps[-1]
    if ts == self.last_f0_nanos:
      return

    if len(state.timestamps) >= 2:
      dt = state.timestamps[-1] - state.timestamps[-2]
      if dt > 0:
        self.period_ns = 0.85 * self.period_ns + 0.15 * dt
    elif state.frequency > 0.0:
      self.period_ns = 1e9 / state.frequency

    self.last_f0_nanos = ts
    self.sent_this_period = False
    f0 = cp_cam.vl["BOSCH_A_S00_F0"]
    self.frame_idx = int(f0["FRAME_IDX"])
    self.counter = int(f0["COUNTER"])

  def ready(self) -> bool:
    return self.frame_idx is not None and self.counter is not None and self.last_f0_nanos > 0

  def due(self, now_nanos: int) -> bool:
    if not self.ready() or self.sent_this_period:
      return False
    next_slot_nanos = self.last_f0_nanos + self.period_ns
    return (now_nanos + _LEAD_TIME_NS) >= next_slot_nanos

  def predict(self) -> tuple[int, int, int]:
    frame_idx = ((self.frame_idx or 0) + 1) & 0xF
    counter = ((self.counter or 0) + 1) & 0x3
    return frame_idx, counter, self.phantom_lifecycle

  def mark_sent(self) -> None:
    self.sent_this_period = True
    self.phantom_lifecycle = (self.phantom_lifecycle + 2) & 0xFFF
