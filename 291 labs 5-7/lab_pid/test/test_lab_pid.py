"""Offline checks for Lab 7 — no simulator, no drone, milliseconds.

These check the *formula* and the target signal, not your gains. There is no
test for "are these good gains" because there is no single right answer — that
is what flying it is for. What these catch is a PID that is wired up wrongly,
which is worth knowing before you spend an evening blaming your tuning.

Run with:
    cd ~/ros_ws/src/lab_pid && python3 -m pytest test -q
"""

import sys
from pathlib import Path

import pytest


def _lab3():
    pytest.importorskip(
        "rclpy", reason="run these inside the container, e.g. "
                        "docker exec crazysim bash -lc "
                        "'cd ~/ros_ws/src/lab_pid && python3 -m pytest test -q'")
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from lab_pid.lab_pid import LabPidNode
    return LabPidNode


def pid(error, integral, derivative, kp, ki, kd):
    return _lab3().pid_output(error, integral, derivative, kp, ki, kd)


# --- each term on its own -----------------------------------------------------

def test_proportional_term_scales_with_error():
    assert pid(2.0, 0.0, 0.0, 1.5, 0.0, 0.0) == pytest.approx(3.0)


def test_integral_term_scales_with_accumulated_error():
    assert pid(0.0, 4.0, 0.0, 0.0, 0.25, 0.0) == pytest.approx(1.0)


def test_derivative_term_scales_with_rate_of_change():
    assert pid(0.0, 0.0, -2.0, 0.0, 0.0, 0.5) == pytest.approx(-1.0)


def test_all_three_terms_add_together():
    # 1.0*2 + 0.5*4 + 0.1*(-3) = 2 + 2 - 0.3
    assert pid(2.0, 4.0, -3.0, 1.0, 0.5, 0.1) == pytest.approx(3.7)


# --- the mistakes worth catching ---------------------------------------------

def test_zero_gains_command_nothing():
    assert pid(5.0, 5.0, 5.0, 0.0, 0.0, 0.0) == pytest.approx(0.0)


def test_no_error_and_no_history_commands_nothing():
    assert pid(0.0, 0.0, 0.0, 2.0, 1.0, 0.5) == pytest.approx(0.0)


def test_output_pushes_toward_the_target_not_away():
    # Positive error means the target is ahead, so the velocity must be
    # positive. A sign slip here flies the drone the wrong way, fast.
    assert pid(1.0, 0.0, 0.0, 1.0, 0.0, 0.0) > 0
    assert pid(-1.0, 0.0, 0.0, 1.0, 0.0, 0.0) < 0


def test_derivative_opposes_a_shrinking_error():
    # Closing fast on the target -> error falling -> negative derivative ->
    # the D term should subtract, i.e. brake. If yours adds, kd makes
    # overshoot worse instead of better and no amount of tuning will help.
    braking = pid(1.0, 0.0, -5.0, 1.0, 0.0, 0.2)
    no_d = pid(1.0, 0.0, 0.0, 1.0, 0.0, 0.2)
    assert braking < no_d


def test_integral_keeps_pushing_when_the_error_stalls():
    # Error stuck at a small value the P term cannot clear: the I term is what
    # eventually moves it.
    stalled = pid(0.05, 3.0, 0.0, 1.0, 0.4, 0.0)
    assert stalled > pid(0.05, 0.0, 0.0, 1.0, 0.4, 0.0)


def test_gains_are_independent():
    # Changing one gain must not alter another term's contribution.
    base = pid(1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
    assert pid(1.0, 1.0, 1.0, 2.0, 1.0, 1.0) == pytest.approx(base + 1.0)
    assert pid(1.0, 1.0, 1.0, 1.0, 2.0, 1.0) == pytest.approx(base + 1.0)
    assert pid(1.0, 1.0, 1.0, 1.0, 1.0, 2.0) == pytest.approx(base + 1.0)


# --- the target signal --------------------------------------------------------
# `reference` is provided, not written by you. These check it behaves the way
# the guide describes, so that a plot that looks wrong is your controller and
# not the signal it was chasing.

def _ref(t, low=-0.8, high=0.8, period=14.0, altitude=0.6):
    """Call the node's reference() without starting ROS."""
    from types import SimpleNamespace
    fake = SimpleNamespace(low=low, high=high, period=period, altitude=altitude)
    return _lab3().reference(fake, t)


def test_reference_starts_high():
    assert _ref(0.0)[0] == pytest.approx(0.8)


def test_reference_switches_at_half_a_period():
    assert _ref(6.9)[0] == pytest.approx(0.8)
    assert _ref(7.1)[0] == pytest.approx(-0.8)


def test_reference_repeats_every_period():
    for t in (0.5, 3.0, 8.0, 13.5):
        assert _ref(t)[0] == pytest.approx(_ref(t + 14.0)[0])


def test_reference_only_ever_takes_two_values():
    seen = {round(_ref(t * 0.05)[0], 6) for t in range(560)}
    assert seen == {-0.8, 0.8}


def test_reference_holds_y_and_altitude_still():
    for t in (0.0, 3.0, 7.0, 12.0):
        _, y, z = _ref(t)
        assert y == pytest.approx(0.0)
        assert z == pytest.approx(0.6)


def test_reference_stays_inside_the_geofence():
    # x and y within +/-1.5, z within 0.0 to 2.0
    for t in range(0, 240):
        x, y, z = _ref(t * 0.1)
        assert -1.5 <= x <= 1.5
        assert -1.5 <= y <= 1.5
        assert 0.0 <= z <= 2.0
