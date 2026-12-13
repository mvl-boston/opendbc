"""Insight startup fixtures shared by unittest and pytest tests."""
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.honda.honda_meps_angle_mode import ANGLE_MODE_PARAM
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import ATM_EPS_VERSION, CAR
from opendbc.sunnypilot.car.interfaces import setup_interfaces

INSIGHT = CAR.HONDA_INSIGHT


def eps(version=ATM_EPS_VERSION, address=0x18DA30F1, **kwargs):
  return structs.CarParams.CarFw(ecu="eps", fwVersion=version, brand="honda", address=address, **kwargs)


def startup(firmware, setting=None, alpha=False, **settings):
  fingerprint = gen_empty_fingerprint()
  cp = CarInterface.get_params(INSIGHT, fingerprint, firmware, alpha, False, False)
  cp.carFw = firmware
  cp_sp = CarInterface.get_params_sp(cp, INSIGHT, fingerprint, firmware, alpha, False, False)
  if setting is not None:
    settings[ANGLE_MODE_PARAM] = int(setting)
  setup_interfaces(CarInterface, cp, cp_sp, [settings])
  return cp, cp_sp
