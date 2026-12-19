"""Bosch: near a stop the hill and learned offsets never turn a brake request into gas (carcontroller.bosch_wire_gas_force)."""
import numpy as np
import pytest

from opendbc.car.honda.carcontroller import BOSCH_BRAKE_HOLD_MARGIN, bosch_wire_gas_force

HILL = 0.75   # m/s^2, the +4.4 deg the TLX believed at its bookmarked stop
ALPHA = 0.4   # m/s^2, the learned offset at its clip


def braking(force):  # hondacan.create_acc_commands: BRAKE_REQUEST when the force is negative, gas when positive
  return force < 0


@pytest.mark.parametrize("request_accel, v_ego", [(-0.69, 0.62), (-0.56, 0.51), (-0.45, 0.47), (-0.31, 0.60)])
def test_the_logged_roll_forward_frames_now_keep_the_brake(request_accel, v_ego):
  old = request_accel + HILL
  assert not braking(old)  # what the car was sent: gas, brake request off
  assert braking(bosch_wire_gas_force(old, request_accel, v_ego, False))


def test_the_stopping_state_never_gets_gas_for_a_brake_request():
  # 372.2 s: stopping state, -0.70 sent as ACCEL_COMMAND, gas 5 and no brake request
  assert braking(bosch_wire_gas_force(-0.70 + HILL, -0.30, 0.25, True))
  # in full at any speed while stopping
  assert braking(bosch_wire_gas_force(-0.70 + HILL, -0.30, 5.0, True))


def test_it_only_ever_lowers_the_force():
  rng = np.random.default_rng(0)
  for _ in range(5000):
    force, request_accel, v_ego = rng.uniform(-4, 3), rng.uniform(-4, 2), rng.uniform(0, 40)
    for stopping in (False, True):
      assert bosch_wire_gas_force(force, request_accel, v_ego, stopping) <= force + 1e-12


def test_a_request_below_the_margin_always_brakes_below_two_mps():
  for request_accel in np.arange(-3.5, -BOSCH_BRAKE_HOLD_MARGIN - 1e-6, 0.05):
    for v_ego in (0.0, 0.5, 1.99):
      assert braking(bosch_wire_gas_force(request_accel + HILL + ALPHA, request_accel, v_ego, False))


def test_gas_comes_in_from_zero_between_the_margin_and_zero():
  forces = [bosch_wire_gas_force(r + HILL, r, 0.5, False) for r in (-0.2, -0.15, -0.1, -0.05, 0.0)]
  assert forces == pytest.approx([0.0, 0.05, 0.1, 0.15, 0.2])


def test_pulling_away_uphill_keeps_the_full_hill_compensation():
  assert bosch_wire_gas_force(0.3 + HILL, 0.3, 0.0, False) == 0.3 + HILL
  assert bosch_wire_gas_force(0.01 + HILL, 0.01, 0.5, True) == 0.01 + HILL


def test_nothing_changes_above_four_mps():
  for request_accel in (-2.0, -0.5, -0.1, 0.0):
    for v_ego in (4.0, 10.0, 30.0):
      assert bosch_wire_gas_force(request_accel + HILL, request_accel, v_ego, False) == request_accel + HILL


def test_no_step_across_the_speed_band():
  speeds = np.arange(1.5, 4.5, 0.01)
  forces = [bosch_wire_gas_force(-0.5 + HILL, -0.5, v, False) for v in speeds]
  assert max(abs(np.diff(forces))) < 0.01
  assert forces[0] == pytest.approx(-0.3) and forces[-1] == pytest.approx(0.25)


def test_a_force_that_already_brakes_is_untouched():
  assert bosch_wire_gas_force(-1.0, -0.8, 0.5, False) == -1.0
  assert bosch_wire_gas_force(-1.0, -0.8, 0.5, True) == -1.0
