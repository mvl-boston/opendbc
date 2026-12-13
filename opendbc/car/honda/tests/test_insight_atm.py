import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.honda.honda_meps_angle_mode import angle_mode
from opendbc.car.honda.hondacan import CanBus
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.meps.protocol import V3_DRIVE, V3_STANDBY
from opendbc.car.honda.radar_interface import RadarInterface
from opendbc.car.honda.tests.insight_helpers import INSIGHT, eps, startup
from opendbc.car.honda.values import ATM_EPS_VERSION, CAR, DBC, CarControllerParams, HondaFlags, HondaSafetyFlags
from opendbc.sunnypilot.car.honda.values_ext import HondaFlagsSP

STOCK = b"39990-TXM-A040\x00\x00"
CORRECTED_TORQUE = b"39990-TXM,A040\x00\x00"


@pytest.mark.parametrize("alpha", [False, True])
@pytest.mark.parametrize("setting", [None, False, True])
def test_angle_startup(setting, alpha):
  cp, _ = startup([eps(), eps(b"serial,number", logging=True)], setting, alpha)
  selected = setting is not False
  assert not cp.dashcamOnly
  assert angle_mode(cp) == selected
  assert (cp.steerControlType == "angle") == selected
  assert cp.safetyConfigs[-1].safetyParam & 0xF000 == (0x3000 if selected else 0)
  assert cp.steerRatio == pytest.approx(17.66 if selected else 15.0)
  assert cp.lateralTuning.which() == "pid"
  assert (cp.lateralTuning.pid.kpV[0], cp.lateralTuning.pid.kiV[0]) == pytest.approx((0.6, 0.18))
  assert CarControllerParams(cp).STEER_MAX == 3840


@pytest.mark.parametrize("live_gas", [False, True])
@pytest.mark.parametrize("alpha,force_stock", [(False, False), (True, False), (True, True)])
def test_longitudinal_startup_with_retired_radar_setting(alpha, force_stock, live_gas):
  cp, sp = startup([eps()], alpha=alpha, HondaLiveLearningGas=live_gas, HondaEnforceStockLongitudinal=force_stock, HondaBoschARadar=1)
  openpilot_long = alpha and not force_stock
  assert cp.openpilotLongitudinalControl == openpilot_long
  assert cp.pcmCruise == (not openpilot_long)
  assert bool(cp.flags & HondaFlags.MVL_LONGITUDINAL) == (openpilot_long and live_gas)
  assert bool(cp.safetyConfigs[-1].safetyParam & HondaSafetyFlags.BOSCH_LONG) == openpilot_long
  assert angle_mode(cp) and cp.safetyConfigs[-1].safetyParam & HondaSafetyFlags.MEPS_ANGLE
  assert cp.radarUnavailable and Bus.radar not in DBC[INSIGHT]
  radar = RadarInterface(cp, sp)
  assert radar.rcp is None
  for _ in range(4):
    assert radar.update([]) is None
  assert len(radar.update([]).points) == 0


def test_recorded_insight_with_radar_marked_available():
  cp, sp = startup([eps()])
  cp.radarUnavailable = False
  assert RadarInterface(cp, sp).rcp is None


@pytest.mark.parametrize("firmware", [
  [eps(address=0x18DA10F1)], [eps(subAddress=1)], [eps(ATM_EPS_VERSION.rstrip(b"\x00"))],
  [eps(), eps(CORRECTED_TORQUE)], [eps(), eps(STOCK)],
])
def test_unsupported_angle_image(firmware):
  cp, cp_sp = startup(firmware)
  assert cp.dashcamOnly
  assert not angle_mode(cp)
  assert not cp_sp.flags & HondaFlagsSP.EPS_MODIFIED


@pytest.mark.parametrize("version", [STOCK, CORRECTED_TORQUE])
def test_existing_torque_firmware(version):
  cp, cp_sp = startup([eps(version), eps(logging=True)])
  assert not cp.dashcamOnly
  assert bool(cp_sp.flags & HondaFlagsSP.EPS_MODIFIED) == (version == CORRECTED_TORQUE)
  assert cp.steerControlType == "torque"
  assert cp.lateralTuning.which() == "torque"
  assert not angle_mode(cp)
  assert CarControllerParams(cp).STEER_MAX == 4096


def test_kinematics_preserves_legacy_decode():
  dbc = DBC[CAR.HONDA_ACCORD][Bus.pt]
  packer = CANPacker(dbc)
  parser = CANParser(dbc, [("KINEMATICS", 0)], 0)
  # All older consumers retain the original signal. ATM uses its calibrated alias on the same ten bits.
  for i, raw in enumerate((0, 506, 512, 517, 1023), start=1):
    legacy = raw * 0.02 - 512.0
    parser.update([(i * 10_000_000, [packer.make_can_msg("KINEMATICS", 0, {"LAT_ACCEL": legacy})])])
    assert parser.vl["KINEMATICS"]["LAT_ACCEL"] == pytest.approx(legacy)
    assert parser.vl["KINEMATICS"]["YAW_RATE"] == (raw - 512) * 0.25


def test_insight_feedback_and_command():
  cp, sp = startup([eps()])
  ci = CarInterface(cp, sp)
  packer = CANPacker(DBC[INSIGHT][Bus.pt])
  bus = CanBus(cp)
  cc = structs.CarControl(enabled=True, latActive=True)
  cc.actuators.steeringAngleDeg = 15.0
  tick = 0

  def update(status=None, linear=None, driver=0.0):
    nonlocal tick
    tick += 1
    now = tick * 10_000_000
    frames = [
      packer.make_can_msg("WHEEL_SPEEDS", bus.pt, {f"WHEEL_SPEED_{w}": 36.0 for w in ("FL", "FR", "RL", "RR")}),
      packer.make_can_msg("ENGINE_DATA", bus.pt, {"XMISSION_SPEED": 36.0}),
      packer.make_can_msg("STEERING_SENSORS", bus.pt, {"STEER_ANGLE": 6.0}),
      packer.make_can_msg("STEER_STATUS", bus.pt, {"STEER_TORQUE_SENSOR": driver}),
    ]
    if status is not None:
      frames.append(packer.make_can_msg("EPS_CAL_STATUS", bus.pt, {"BUILD_ID": status, "REQUESTED_MODE": 10, "ACTIVE_MODE": 1}))
    if linear is not None:
      frames.append(packer.make_can_msg("EPS_LINEAR_ANGLE", bus.pt, {"LINEAR_ANGLE": linear, "PUBLISHED_ANGLE": 6., "REF_LATCHED": 1}))
    state, _ = ci.update([(now, frames)])
    applied, output = ci.apply(cc.as_reader(), structs.CarControlSP(), now)
    [(data, channel)] = [(data, channel) for address, data, channel in output if address == 0xE4]
    assert channel == bus.lkas
    assert applied.torque == applied.torqueOutputCan == 0
    assert data[3] == 0
    return state, applied.steeringAngleDeg, data

  state, _, data = update()
  assert state.steerFaultTemporary and data[:3] == bytes((0, 0, V3_STANDBY))
  _, _, data = update(0x14, 8.0)
  assert ci.CS.eps_cal_status.fault == "unknown_build" and data[2] == V3_STANDBY
  state, angle, data = update(0x15, 8.0)
  assert state.steeringAngleDeg == 8.0
  assert angle == pytest.approx(8.0, abs=0.001)
  assert int.from_bytes(data[:2], "big", signed=True) == -80
  assert data[2] == V3_DRIVE

  state, _, data = update(0x15, 8.0, driver=2400)
  assert state.steeringPressed and data[2] == V3_DRIVE
  for _ in range(3):
    assert update(0x15)[2][2] == V3_DRIVE
  state, _, data = update(0x15)
  assert state.steeringAngleDeg == 8.0 and data[:3] == bytes((0, 0, V3_STANDBY))
  update(0x15)
  assert update(0x15)[0].steerFaultTemporary
  assert update(0x15, 8.0)[2][2] == V3_DRIVE
  cc.latActive = False
  assert update(0x15, 8.0)[2][:3] == bytes((0, 0, V3_STANDBY))
