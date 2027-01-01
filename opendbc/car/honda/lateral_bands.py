"""Mph speed knots shared by lateral plant identification and longitudinal caps."""
import numpy as np

from opendbc.car.common.conversions import Conversions as CV

# 5 mph from 5 through 40, then 10 mph through 90
GAIN_BINS_MPH = (5, 10, 15, 20, 25, 30, 35, 40, 50, 60, 70, 80, 90)
GAIN_BINS_MS = tuple(mph * CV.MPH_TO_MS for mph in GAIN_BINS_MPH)
GAIN_BIN_COUNT = len(GAIN_BINS_MPH)

GAIN_TORQUED_ANCHOR_MPH = 40
GAIN_TORQUED_ANCHOR_IDX = GAIN_BINS_MPH.index(GAIN_TORQUED_ANCHOR_MPH)

GAIN_KEY_FMT = "HondaLatGain{slot:02d}Params"
SHAPE_SPEED_KEY_FMT = "HondaLatShapeSpeed{slot:02d}Params"
BAND_QUAL_KEY_FMT = "HondaLatBandQual{slot:02d}Params"
BAND_LEARNED_KEY_FMT = "HondaLatBandLearned{slot:02d}Params"
BOUND_BAND_KEY_FMT = "HondaLatBoundBand{slot:02d}Params"

# Qualified drive time at a band before plant adjusters apply on the steer path (seconds).
BAND_QUAL_SECONDS = 45.0
# Shape-speed scalars sit at 1.0 until evidence moves them; inactive inside this band around 1.0.
SHAPE_SPEED_ACTIVE_EPS = 0.02
SHAPE_SPEED_PRIOR = 1.0

# One speed class per mph knot for wire / delivery / bound fits.
SPEED_CLASSES = tuple((i,) for i in range(GAIN_BIN_COUNT))


def gain_bin_index(v_ego_mps: float) -> int:
  pos = float(np.interp(v_ego_mps, GAIN_BINS_MS, range(GAIN_BIN_COUNT)))
  return int(round(pos))


def mph_for_gain_bin(idx: int) -> int:
  return GAIN_BINS_MPH[idx]