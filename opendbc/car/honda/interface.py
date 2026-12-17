#!/usr/bin/env python3
import numpy as np
from opendbc.car import get_safety_config, structs, uds
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.disable_ecu import disable_ecu, clear_all_dtcs, clear_ecu_dtcs
from opendbc.car.honda.hondacan import CanBus
from opendbc.car.honda.values import CarControllerParams, HondaFlags, CAR, HondaSafetyFlags
from opendbc.car.honda.carcontroller import CarController
from opendbc.car.honda.carstate import CarState
from opendbc.car.honda.radar_interface import RadarInterface
from opendbc.car.interfaces import CarInterfaceBase

TransmissionType = structs.CarParams.TransmissionType


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  DRIVABLE_GEARS = (structs.CarState.GearShifter.sport,)

  @staticmethod
  def _torque_lateral(ret: structs.CarParams, candidate: str, steer_actuator_delay: float | None = None):
    """Unified torque lateral: seeds from torque_data; HondaLateralModel learners refine on the car."""
    if steer_actuator_delay is not None:
      ret.steerActuatorDelay = steer_actuator_delay
    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

  @staticmethod
  def get_pid_accel_limits(CP, current_speed, cruise_speed):
    if CP.flags & HondaFlags.BOSCH:
      return CarControllerParams.BOSCH_ACCEL_MIN, CarControllerParams.BOSCH_ACCEL_MAX
    else:
      # NIDECs don't allow acceleration near cruise_speed,
      # so limit limits of pid to prevent windup
      ACCEL_MAX_VALS = [CarControllerParams.NIDEC_ACCEL_MAX, 0.2]
      ACCEL_MAX_BP = [cruise_speed - 2., cruise_speed - .2]
      return CarControllerParams.NIDEC_ACCEL_MIN, np.interp(current_speed, ACCEL_MAX_BP, ACCEL_MAX_VALS)

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "honda"

    CAN = CanBus(ret, fingerprint)

    if ret.flags & HondaFlags.BOSCH:
      cfgs = [get_safety_config(structs.CarParams.SafetyModel.hondaBosch)]
      if ret.flags & HondaFlags.BOSCH_CANFD and CAN.pt >= 4:
        cfgs.insert(0, get_safety_config(structs.CarParams.SafetyModel.noOutput))
      ret.safetyConfigs = cfgs

      ret.radarUnavailable = True
      # Disable the radar and let openpilot control longitudinal
      # WARNING: THIS DISABLES AEB!
      # If Bosch radarless, this blocks ACC messages from the camera
      ret.alphaLongitudinalAvailable = True
      ret.openpilotLongitudinalControl = alpha_long
      ret.pcmCruise = not ret.openpilotLongitudinalControl
    else:
      ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.hondaNidec)]
      ret.openpilotLongitudinalControl = True

      ret.pcmCruise = True

    if candidate == CAR.HONDA_CRV_5G and 0x12f8bfa7 in fingerprint[CAN.radar]:
      ret.flags |= HondaFlags.HAS_BSM.value

    # Detect Bosch cars with new HUD msgs
    if any(0x33DA in f for f in fingerprint.values()):
      ret.flags |= HondaFlags.BOSCH_EXT_HUD.value

    if 0x184 in fingerprint[CAN.pt]:
      ret.flags |= HondaFlags.HYBRID.value

    if (ret.flags & HondaFlags.NIDEC) and (ret.flags & HondaFlags.HYBRID) and (0x223 in fingerprint[CAN.pt]):
      ret.flags |= HondaFlags.HYBRID_ALT_BRAKEHOLD.value

    if all(msg not in fingerprint[CAN.pt] for msg in (0x191, 0x1A3)):
      ret.transmissionType = TransmissionType.manual
    elif 0x191 in fingerprint[CAN.pt] and candidate != CAR.ACURA_RDX:
      # Traditional CVTs, gearshift position in GEARBOX_CVT
      ret.transmissionType = TransmissionType.cvt
    else:
      # Traditional autos, direct-drive EVs and eCVTs, gearshift position in GEARBOX_AUTO
      ret.transmissionType = TransmissionType.automatic

    ret.lateralTuning.pid.kiBP, ret.lateralTuning.pid.kpBP = [[0.], [0.]]
    ret.lateralTuning.pid.kf = 0.00006  # conservative feed-forward
    ret.steerActuatorDelay = 0.1

    if ret.flags & HondaFlags.BOSCH:
      # longitudinal gas-only tuning for Bosch hondas is in carcontroller
      if ret.flags & HondaFlags.BOSCH_RADARLESS:
        ret.stopAccel = CarControllerParams.BOSCH_ACCEL_MIN  # stock uses -4.0 m/s^2 once stopped but limited by safety model
        ret.longitudinalActuatorDelay = 0.25 # s
      elif ret.flags & HondaFlags.BOSCH_CANFD:
        ret.longitudinalActuatorDelay = 0.05 # set to near zero, canfd seems to have stock feedforward correction
      else:
        ret.longitudinalActuatorDelay = 0.25 # s, per Bosch A log
    else:
      # default longitudinal tuning for all Nidec hondas
      # ret.longitudinalTuning.kiBP = [0., 5., 35.]
      # ret.longitudinalTuning.kiV = [1.2, 0.8, 0.5]
      ret.longitudinalActuatorDelay = 0.25 # s

    # Disable control if EPS mod detected
    for fw in car_fw:
      if fw.ecu == "eps" and b"," in fw.fwVersion:
        ret.dashcamOnly = True

    if candidate in (CAR.HONDA_CIVIC_2022, CAR.ACURA_INTEGRA):
      CarInterface._torque_lateral(ret, candidate, steer_actuator_delay=0.15)

    elif candidate in (CAR.HONDA_CRV, CAR.HONDA_CRV_EU, CAR.HONDA_CRV_SA):
      CarInterface._torque_lateral(ret, candidate)
      ret.wheelSpeedFactor = 1.025

    elif candidate in (CAR.HONDA_CRV_5G, CAR.HONDA_CRV_HYBRID):
      CarInterface._torque_lateral(ret, candidate)
      ret.wheelSpeedFactor = 1.025

    elif candidate == CAR.HONDA_HRV:
      CarInterface._torque_lateral(ret, candidate)
      ret.wheelSpeedFactor = 1.025

    elif candidate == CAR.ACURA_RDX_3G:
      CarInterface._torque_lateral(ret, candidate)
      CarControllerParams.BOSCH_GAS_LOOKUP_V = [0, 2200]

    elif candidate == CAR.ACURA_RDX_3G_MMR:
      CarInterface._torque_lateral(ret, candidate)
      CarControllerParams.BOSCH_GAS_LOOKUP_V = [0, 2000]
      if not ret.openpilotLongitudinalControl:
        # When using stock ACC, the radar intercepts and filters steering commands the EPS would otherwise accept
        ret.minSteerSpeed = 70. * CV.KPH_TO_MS

    elif candidate in (CAR.HONDA_PILOT, CAR.HONDA_PILOT_4G):
      CarInterface._torque_lateral(ret, candidate)
      if candidate == CAR.HONDA_PILOT_4G:
        CarControllerParams.BOSCH_GAS_LOOKUP_V = [0, 2200]

    elif candidate == CAR.HONDA_ODYSSEY_5G_MMR:
      CarInterface._torque_lateral(ret, candidate, steer_actuator_delay=0.15)
      CarControllerParams.BOSCH_GAS_LOOKUP_V = [0, 2000]
      if not ret.openpilotLongitudinalControl:
        # When using stock ACC, the radar intercepts and filters steering commands the EPS would otherwise accept
        ret.minSteerSpeed = 70. * CV.KPH_TO_MS

    elif candidate == CAR.HONDA_ACCORD_9G:  # source mlocoteta
      CarInterface._torque_lateral(ret, candidate, steer_actuator_delay=0.3)

    elif candidate == CAR.ACURA_TLX_1G:  # source mlocoteta
      CarInterface._torque_lateral(ret, candidate, steer_actuator_delay=0.3)

    elif candidate == CAR.ACURA_MDX_3G:
      # Same day-one delay seed as other torque Hondas; lagd / LiveDelay and HondaLat* learn higher if needed.
      CarInterface._torque_lateral(ret, candidate, steer_actuator_delay=0.15)

    elif candidate == CAR.ACURA_RLX_PRE_MMR:
      # STEERING_CONTROL is bridged to the EPS on the steer bus by a pre-flashed red panda.
      ret.autoResumeSng = True
      ret.minEnableSpeed = -1
      CarInterface._torque_lateral(ret, candidate, steer_actuator_delay=0.3)

    elif candidate == CAR.ACURA_ADX:
      CarInterface._torque_lateral(ret, candidate, steer_actuator_delay=0.15)

    elif candidate == CAR.HONDA_FIT_4G:
      CarInterface._torque_lateral(ret, candidate, steer_actuator_delay=0.15)

    elif candidate == CAR.HONDA_ACCORD_11G:
      CarInterface._torque_lateral(ret, candidate, steer_actuator_delay=0.3)

    elif candidate in (CAR.ACURA_MDX_4G, CAR.ACURA_MDX_4G_MMR, CAR.HONDA_PASSPORT_4G, CAR.HONDA_PILOT_4G_MMR):
      CarInterface._torque_lateral(ret, candidate, steer_actuator_delay=0.3)

    elif candidate == CAR.ACURA_TLX_2G_MMR:
      CarInterface._torque_lateral(ret, candidate, steer_actuator_delay=0.15)

    elif candidate == CAR.HONDA_CRV_6G:
      CarInterface._torque_lateral(ret, candidate, steer_actuator_delay=0.15)

    else:
      CarInterface._torque_lateral(ret, candidate, steer_actuator_delay=0.15)

    # These cars use alternate user brake msg (0x1BE)
    if 0x1BE in fingerprint[CAN.pt] and ret.flags & HondaFlags.BOSCH:
      ret.flags |= HondaFlags.BOSCH_ALT_BRAKE.value

    if ret.flags & HondaFlags.BOSCH_ALT_BRAKE:
      ret.safetyConfigs[-1].safetyParam |= HondaSafetyFlags.ALT_BRAKE.value
    if ret.flags & HondaFlags.NIDEC_ALT_SCM_MESSAGES:
      ret.safetyConfigs[-1].safetyParam |= HondaSafetyFlags.NIDEC_ALT.value
    if ret.openpilotLongitudinalControl and ret.flags & HondaFlags.BOSCH:
      ret.safetyConfigs[-1].safetyParam |= HondaSafetyFlags.BOSCH_LONG.value
    if ret.flags & HondaFlags.BOSCH_RADARLESS:
      ret.safetyConfigs[-1].safetyParam |= HondaSafetyFlags.RADARLESS.value
    if candidate == CAR.ACURA_INTEGRA:
      ret.safetyConfigs[-1].safetyParam |= HondaSafetyFlags.NO_ENGINE_DATA_MSG.value
    if ret.flags & HondaFlags.BOSCH_CANFD:
      ret.safetyConfigs[-1].safetyParam |= HondaSafetyFlags.BOSCH_CANFD.value
    if (ret.flags & HondaFlags.NIDEC) and (ret.flags & HondaFlags.HYBRID):
      ret.safetyConfigs[-1].safetyParam |= HondaSafetyFlags.NIDEC_HYBRID.value
    if candidate == CAR.ACURA_RLX_PRE_MMR:
      ret.safetyConfigs[-1].safetyParam |= HondaSafetyFlags.RLX_STEER_BRIDGE.value

    # min speed to enable ACC. if car can do stop and go, then set enabling speed
    # to a negative value, so it won't matter. Otherwise, add 0.5 mph margin to not
    # conflict with PCM acc
    if (candidate == CAR.HONDA_FIT_4G) and (not ret.openpilotLongitudinalControl):
      ret.autoResumeSng = False
    elif (ret.transmissionType == TransmissionType.manual) and (not ret.openpilotLongitudinalControl):
      ret.autoResumeSng = False
    else:
      ret.autoResumeSng = bool(ret.flags & HondaFlags.BOSCH) or candidate in (CAR.HONDA_CIVIC, CAR.ACURA_MDX_3G, CAR.ACURA_RLX_PRE_MMR,
                                                                             CAR.ACURA_RLX, CAR.ACURA_TLX_1G, CAR.HONDA_CLARITY)
    if ret.autoResumeSng:
      ret.minEnableSpeed = -1.
    elif candidate == CAR.HONDA_ODYSSEY_TWN:
      ret.minEnableSpeed = 19. * CV.MPH_TO_MS
    elif candidate == CAR.HONDA_FIT_4G:
      ret.minEnableSpeed = 30. * CV.KPH_TO_MS
    else:
      ret.minEnableSpeed = 25.51 * CV.MPH_TO_MS

    ret.steerLimitTimer = 0.8
    ret.radarDelay = 0.1

    return ret

  @staticmethod
  def init(CP, can_recv, can_send, communication_control=None):
    if CP.flags & HondaFlags.BOSCH and not (CP.flags & HondaFlags.BOSCH_RADARLESS) and CP.openpilotLongitudinalControl:
      if communication_control is None and CP.flags & HondaFlags.BOSCH_CANFD:
        # CAN FD: only clear DTCs here; the radar silencing itself is deferred to CarController until
        # the comma relay is confirmed open. init() runs while the panda is still in the ELM327 safety
        # mode, and silencing the radar from here raced the safety-mode switch: openpilot's replacement
        # ACC_CONTROL stream was blocked until the switch landed, and whenever that took longer than
        # ~110 ms the brake module (VSA) latched CRUISE_FAULT (accFaulted) for the entire drive.
        #
        # The brake module latches a radar lost-communication DTC when the radar goes silent for more
        # than ~0.1 s at cutover, and the DTC matures over trips (Honda two-trip detection): once it is
        # confirmed from a previous drive, the very next comm-loss detection trips
        # BRAKE_MODULE.CRUISE_FAULT ~0.16 s after the radar is silenced. Broadcast-clear stored DTCs on
        # all ECUs (powertrain and camera buses) every drive so the maturation counter is reset, and
        # clear the radar's own stored DTCs so codes accumulated while it was disabled don't re-fault a
        # later drive. Clearing must precede the radar silence because a DTC clear can take an ECU
        # several hundred ms to process.
        # NOTE: ELM327 safety mode allows the 29-bit functional diagnostic address on every bus, so the
        # broadcast needs no TX allowlist entry in the car safety mode.
        clear_all_dtcs(can_send, [CanBus(CP).pt, CanBus(CP).camera])
        clear_ecu_dtcs(can_recv, can_send, bus=CanBus(CP).pt, addr=0x18DAB0F1)
      else:
        # 0x80 silences response
        if communication_control is None:
          communication_control = bytes([uds.SERVICE_TYPE.COMMUNICATION_CONTROL, 0x80 | uds.CONTROL_TYPE.DISABLE_RX_DISABLE_TX,
                                         uds.MESSAGE_TYPE.NORMAL_AND_NETWORK_MANAGEMENT])
        disable_ecu(can_recv, can_send, bus=CanBus(CP).pt, addr=0x18DAB0F1, com_cont_req=communication_control)

  @staticmethod
  def deinit(CP, can_recv, can_send):
    communication_control = bytes([uds.SERVICE_TYPE.COMMUNICATION_CONTROL, 0x80 | uds.CONTROL_TYPE.ENABLE_RX_ENABLE_TX,
                                   uds.MESSAGE_TYPE.NORMAL_AND_NETWORK_MANAGEMENT])
    CarInterface.init(CP, can_recv, can_send, communication_control)
