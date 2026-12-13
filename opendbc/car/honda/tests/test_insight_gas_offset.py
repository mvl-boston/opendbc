import json
import subprocess
import sys
import threading
from types import SimpleNamespace

import pytest

from openpilot.common.params import Params
from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.honda.carcontroller import GAS_LEARNER_DEFAULTS, INSIGHT_GAS_LEARNERS, HondaParamWriter
from opendbc.car.honda.hondacan import CanBus, create_acc_commands
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.tests.test_insight_atm import INSIGHT, eps, startup
from opendbc.car.honda.values import CAR, DBC, HondaFlags, HondaSafetyFlags, insight_gas_offset_eligible, insight_gas_offset_enabled
from opendbc.dbc.generator.generator import generate_all
from opendbc.sunnypilot.car.interfaces import setup_interfaces


def raw_gas(payload):
  return int.from_bytes(payload[:2], "big", signed=True)


def checksum_ok(payload):
  return (sum((v >> 4) + (v & 15) for v in payload) + 1 + 13 + 15) % 16 == 8


@pytest.mark.parametrize("angle", [False, True])
@pytest.mark.parametrize("preference,alpha,stock,enabled", [
  (False, True, False, False), (True, False, False, False), (True, True, True, False), (True, True, False, True),
])
def test_startup_enrollment(angle, preference, alpha, stock, enabled):
  cp, _ = startup([eps()], setting=angle, alpha=alpha, InsightGasOffsetDriveEnabled=preference, HondaEnforceStockLongitudinal=stock)
  assert insight_gas_offset_enabled(cp) == enabled
  assert (cp.steerControlType == "angle") == angle
  assert bool(cp.safetyConfigs[0].safetyParam & HondaSafetyFlags.INSIGHT_GAS_OFFSET) == enabled


@pytest.mark.parametrize("unavailable", ["fixed", "fuzzy", "alternate_brake", "radarless", "other_car", "other_brand", "passive", "dashcam"])
def test_unsupported_configuration(unavailable):
  cp, sp = startup([eps()], alpha=True)
  if unavailable == "fixed":
    cp.fingerprintSource = "fixed"
  elif unavailable == "fuzzy":
    cp.fuzzyFingerprint = True
  elif unavailable == "alternate_brake":
    cp.safetyConfigs[0].safetyParam |= HondaSafetyFlags.ALT_BRAKE.value
  elif unavailable == "radarless":
    cp.flags |= HondaFlags.BOSCH_RADARLESS.value
  elif unavailable == "other_car":
    car = CAR.HONDA_CIVIC_BOSCH
    fp = gen_empty_fingerprint()
    cp = CarInterface.get_params(car, fp, [], True, False, False)
    sp = CarInterface.get_params_sp(cp, car, fp, [], True, False, False)
  elif unavailable == "other_brand":
    cp.brand = "acura"
  else:
    setattr(cp, "passive" if unavailable == "passive" else "dashcamOnly", True)

  setup_interfaces(CarInterface, cp, sp, [{"InsightGasOffsetDriveEnabled": 1}])
  assert not insight_gas_offset_eligible(cp)
  assert not cp.safetyConfigs[0].safetyParam & HondaSafetyFlags.INSIGHT_GAS_OFFSET


def test_insight_only_generated_alias_preserves_stock_receive_and_tx():
  contents = generate_all()
  matching = [name for name, data in contents.items() if " SG_ INSIGHT_GAS_COMMAND_OFFSET :" in data]
  assert matching == [DBC[INSIGHT][Bus.pt]]
  baseline, _ = startup([eps()], alpha=True)
  enrolled, _ = startup([eps()], alpha=True, InsightGasOffsetDriveEnabled=1)
  packers = [CANPacker(DBC[INSIGHT][Bus.pt]) for _ in range(2)]
  parser = CANParser(DBC[INSIGHT][Bus.pt], [("ACC_CONTROL", 0)], 1)

  def frames(cp, packer, gas, force):
    return create_acc_commands(packer, CanBus(cp), True, True, .3, gas, 0, cp, force, insight_gas_offset=True)

  for i, (gas, force, expected) in enumerate([
    (0, .01, -128), (1, .01, -127), (127, .01, -1), (128, .01, 0), (129, .01, 1),
    (128.49, .01, 0), (128.5, .01, 1), (900, .01, 772), (2200, .01, 2072),
    (800, -1., -30000), (0, 0., -30000),
  ]):
    # Use the identical instance across state transitions to verify counter continuity and checksum.
    (a_on, a), (b_on, b) = frames(baseline, packers[0], gas, force), frames(enrolled, packers[1], gas, force)
    assert a_on == b_on
    assert a[0] == b[0] == 0x1df and a[2] == b[2] == 1
    assert raw_gas(b[1]) == expected and raw_gas(b[1]) != -30128
    assert b[1][2:7] == a[1][2:7]
    assert b[1][7] >> 4 == a[1][7] >> 4
    assert (b[1][7] >> 4) & 3 == i % 4
    assert all(checksum_ok(m[1]) for m in (a, b))
    if expected == -30000:
      assert a == b
    parser.update([((i+1) * 20_000_000, [b])])
    assert parser.vl["ACC_CONTROL"]["GAS_COMMAND"] == expected


def test_unsupported_sunnypilot_panda_config():
  cp, sp = startup([eps()], alpha=True)
  sp.safetyParam = 1
  setup_interfaces(CarInterface, cp, sp, [{"InsightGasOffsetDriveEnabled": 1}])
  assert not insight_gas_offset_enabled(cp)


@pytest.mark.parametrize("enabled,active,stopping,bus,gas,force", [
  (False, True, 0, 1, 100, 1.), (True, False, 0, 1, 100, 1.),
  (True, True, 1, 1, 100, 1.), (True, True, 0, 0, 100, 1.),
  (True, True, 0, 1, -30000, 1.), (True, True, 0, 1, 2201, 1.),
  (True, True, 0, 1, 100, -1.), (True, True, 0, 1, 100, 0.),
])
def test_transition_fallback_is_byte_exact(enabled, active, stopping, bus, gas, force):
  cp, _ = startup([eps()], alpha=True, InsightGasOffsetDriveEnabled=1)

  def make(offset):
    packer = CANPacker(DBC[INSIGHT][Bus.pt])
    return create_acc_commands(packer, SimpleNamespace(pt=bus), enabled, active, .4, gas, stopping, cp, force,
                               insight_gas_offset=offset)
  assert make(True) == make(False)


def test_controller_uses_matched_panda_and_motion(tmp_path, monkeypatch):
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path))
  cp0, sp0 = startup([eps()], alpha=True)
  cp1, sp1 = startup([eps()], alpha=True, InsightGasOffsetDriveEnabled=1)
  base, experimental = CarInterface(cp0, sp0), CarInterface(cp1, sp1)
  assert not base.CC.insight_gas_offset and experimental.CC.insight_gas_offset
  assert not experimental.CC.insight_gas_offset_panda_ready

  # Both actual controllers receive the same state and control for every update. The
  # learned profile starts at the same values; only the experimental TX encoding can differ.
  def tick(*, ready, expected, authority=True, state="pid", active=True, valid=True, moving=True, stopped=False, gas=False, brake=False, aeb=False,
           accel=.8, lead=True, hold=False, parked=False):
    output = []
    experimental.CC.insight_gas_offset_panda_ready = ready
    experimental.CC.insight_gas_offset_panda_authority = authority
    cc = structs.CarControl(enabled=True, longActive=active)
    cc.actuators.accel = accel
    cc.actuators.longControlState = state
    cc.hudControl.leadVisible = lead
    for ci in (base, experimental):
      msg = None
      for _ in range(2):
        now = (ci.CC.frame + 1) * 10_000_000
        ci.update([(now, [])])
        ci.CS.out.canValid = valid
        ci.CS.out.vEgo = 0. if stopped else 10.
        ci.CS.lowspeed_source = 36. if moving else 0.
        ci.CS.out.standstill = stopped
        ci.CS.out.gasPressed, ci.CS.out.brakePressed, ci.CS.out.stockAeb = gas, brake, aeb
        ci.CS.out.brakeHoldActive, ci.CS.out.parkingBrake = hold, parked
        _, frames = ci.apply(cc.as_reader(), structs.CarControlSP(), now)
        for address, payload, bus in frames:
          if address == 0x1df and bus == 1:
            msg = payload
          if ci is experimental and not ready:
            assert address not in (0x1df, 0x1ef)
      output.append(msg)
    a, b = output
    assert a is not None
    if not ready:
      assert b is None
    else:
      assert checksum_ok(b)
      assert raw_gas(b) == raw_gas(a) + expected
      assert b[2:7] == a[2:7]
    return a, b

  tick(ready=False, expected=0)
  tick(ready=True, expected=0, state="starting", stopped=True)
  tick(ready=True, expected=0, state="starting")
  tick(ready=True, expected=-128)
  tick(ready=True, expected=0, authority=False)
  tick(ready=True, expected=0, authority=False, accel=-1.)
  tick(ready=True, expected=-128, lead=False)
  for field in ("gas", "brake", "aeb", "hold", "parked"):
    tick(ready=True, expected=0, **{field: True})
  tick(ready=True, expected=0, valid=False)
  tick(ready=True, expected=0, moving=False)
  tick(ready=True, expected=0, stopped=True)
  tick(ready=True, expected=0, state="stopping")
  tick(ready=True, expected=0, state="pid", accel=-1.)
  tick(ready=True, expected=0, state="off", active=False)
  tick(ready=False, expected=0)
  tick(ready=True, expected=-128)


def test_real_controller_profiles_across_drives(tmp_path, monkeypatch):
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path))
  params = Params()
  normal = {"HondaGasFactorParams": .53, "HondaGasAlphaParams": .11, "HondaWindFactorParams": 1.46}
  for k, v in normal.items():
    params.put(k, v, block=True)
  params.put_bool("NrdrResetLiveGas", True, block=True)
  params.put("NrdrLiveGasResetStatus", "pending fixture", block=True)
  get, put = Params.get, Params.put
  reads, writes = [], []

  def read(self, key, *args, **kwargs):
    reads.append(key)
    return get(self, key, *args, **kwargs)

  def write(self, key, value, *args, **kwargs):
    writes.append(key)
    return put(self, key, value, *args, **kwargs)

  monkeypatch.setattr(Params, "get", read)
  monkeypatch.setattr(Params, "put", write)

  def drive(enrolled, before, alpha=True):
    reads.clear()
    writes.clear()
    ci = CarInterface(*startup([eps()], alpha=alpha, InsightGasOffsetDriveEnabled=int(enrolled)))
    active = enrolled and alpha
    assert ci.CC.insight_gas_offset == active
    assert (ci.CC.gasfactor, ci.CC.gasalpha, ci.CC.windfactor) == tuple(before[k] for k in GAS_LEARNER_DEFAULTS)
    assert ci.CC.gas_factors["high"] == ci.CC.gasfactor and ci.CC.gas_alphas["high"] == ci.CC.gasalpha
    ci.CC.insight_gas_offset_panda_ready = ci.CC.insight_gas_offset_panda_authority = active
    if alpha:
      cc = structs.CarControl(enabled=True, longActive=True)
      cc.actuators.longControlState = "pid"
      # Clear the signed gas ramp and provide a settled propulsion window
      # before switching to the neutral observations that update gas alpha.
      for accel in (1.,) * 60 + (-.1, -.1, .0, .0):
        now = (ci.CC.frame + 1) * 10_000_000
        cs, _ = ci.update([(now, [])])
        cs.canValid = True
        cs.vEgo, cs.aEgo, cs.standstill, cs.cruiseState.speed = 5., -1., False, 30.
        ci.CS.lowspeed_source = 18.
        cc.actuators.accel = accel
        ci.apply(cc.as_reader(), structs.CarControlSP(), now)
    ci.CC.finish_gas_learning()
    inactive = set(normal) if active else {INSIGHT_GAS_LEARNERS}
    assert inactive.isdisjoint(reads) and inactive.isdisjoint(writes)
    assert {"NrdrResetLiveGas", "NrdrLiveGasResetStatus"}.isdisjoint(reads + writes)
    assert get(params, "NrdrResetLiveGas") is True and get(params, "NrdrLiveGasResetStatus") == "pending fixture"
    return {"HondaGasFactorParams": ci.CC.gasfactor, "HondaGasAlphaParams": ci.CC.gasalpha, "HondaWindFactorParams": ci.CC.windfactor}

  # New CI + Params handles on every call. Only persistent, on-disk state carries over.
  experiment = drive(True, GAS_LEARNER_DEFAULTS)
  assert all(experiment[k] != GAS_LEARNER_DEFAULTS[k] for k in normal)
  assert get(params, INSIGHT_GAS_LEARNERS) == experiment
  assert {k: get(params, k) for k in normal} == normal
  normal = drive(False, normal)
  assert {k: get(params, k) for k in normal} == normal and get(params, INSIGHT_GAS_LEARNERS) == experiment
  drive(True, normal, alpha=False)  # ineligible stock drive uses normal even with preference ON
  assert get(params, INSIGHT_GAS_LEARNERS) == experiment
  experiment = drive(True, experiment)
  assert get(params, INSIGHT_GAS_LEARNERS) == experiment
  assert {k: get(params, k) for k in normal} == normal

  # A fresh Python process has neither controller's writer nor any inherited in-memory learner.
  cold_start = """
import json, sys
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.tests.test_insight_atm import eps, startup

def reject_metadata_access(event, args):
  if event in ('open', 'os.remove', 'os.rename'):
    assert not any('honda_learner_meta.json' in str(a) for a in args), (event, args)

sys.addaudithook(reject_metadata_access)
for enabled, expected in enumerate(json.loads(sys.argv[1])):
  ci = CarInterface(*startup([eps()], alpha=True, InsightGasOffsetDriveEnabled=enabled))
  actual = [ci.CC.gasfactor, ci.CC.gasalpha, ci.CC.windfactor]
  assert actual == expected
  ci.CC.finish_gas_learning()
"""
  profiles = [[v[k] for k in GAS_LEARNER_DEFAULTS] for v in (normal, experiment)]
  subprocess.run([sys.executable, "-c", cold_start, json.dumps(profiles)], check=True)


@pytest.mark.parametrize("offset", [False, True])
def test_shutdown_wins_over_inflight_queued_save(tmp_path, monkeypatch, offset):
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path))
  pending, release, drained = threading.Event(), threading.Event(), threading.Event()
  drain = HondaParamWriter._drain
  params = Params()
  put = Params.put

  def stall_snapshot(self, values, block):
    drain(self, values, block)
    pending.set()
    release.wait(5.)

  def write(self, key, value, *args, **kwargs):
    result = put(self, key, value, *args, **kwargs)
    if key == "HondaFeedForwardParams":
      drained.set()
    return result

  monkeypatch.setattr(Params, "put", write)
  monkeypatch.setattr(HondaParamWriter, "_drain", stall_snapshot)
  monkeypatch.setattr(HondaParamWriter, "PARAM_WRITE_SPACING", 0.)
  controller = CarInterface(*startup([eps()], alpha=True, InsightGasOffsetDriveEnabled=int(offset))).CC
  controller.param_writer.put_many(controller._gas_learner_snapshot())
  assert pending.wait(5.)
  try:
    controller.gasfactor, controller.gasalpha, controller.windfactor = .61, .13, 1.39
    latest = controller._gas_learner_snapshot()
    controller.finish_gas_learning()
    assert {key: params.get(key) for key in latest} == latest
  finally:
    release.set()
  controller.param_writer.put_many({"HondaFeedForwardParams": .5})
  assert drained.wait(5.)
  assert {key: params.get(key) for key in latest} == latest
