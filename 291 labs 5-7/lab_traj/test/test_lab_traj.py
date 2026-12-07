"""Offline checks for Lab 6 — no simulator, no drone, milliseconds.

These check the cubic itself: that it starts where you said, ends where you
said, and is at rest at both ends. Getting them green means the maths is right
before you spend flight time on it.

Run with:
    cd ~/ros_ws/src/lab_traj && python3 -m pytest test -q
"""

import sys
from pathlib import Path

import pytest

LO = (-1.5, -1.5, 0.0)
HI = (1.5, 1.5, 2.0)


def inside(p):
    """The geofence rule, inline so this package needs nothing but itself."""
    return all(LO[i] <= p[i] <= HI[i] for i in range(3))


def _lab4():
    pytest.importorskip(
        "rclpy", reason="run these inside the container, e.g. "
                        "docker exec crazysim bash -lc "
                        "'cd ~/ros_ws/src/lab_traj && python3 -m pytest test -q'")
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from lab_traj.lab_traj import LabTrajNode
    return LabTrajNode


# --- the coefficients ---------------------------------------------------------

def test_first_two_coefficients_come_from_the_start_conditions():
    # p(0) = p0 gives a0 directly; p'(0) = 0 gives a1 = 0.
    a0, a1, _, _ = _lab4().cubic_coefficients(2.0, 5.0, 3.0)
    assert a0 == pytest.approx(2.0)
    assert a1 == pytest.approx(0.0)


# --- position -----------------------------------------------------------------

def test_starts_at_the_start_and_ends_at_the_goal():
    n = _lab4()
    c = n.cubic_coefficients(-1.0, 1.0, 4.0)
    assert n.position_at(c, 0.0) == pytest.approx(-1.0)
    assert n.position_at(c, 4.0) == pytest.approx(1.0)


def test_halfway_in_time_is_halfway_in_space():
    n = _lab4()
    c = n.cubic_coefficients(0.0, 2.0, 5.0)
    assert n.position_at(c, 2.5) == pytest.approx(1.0)


def test_position_never_overshoots():
    # A cubic with these boundary conditions is monotonic: it should never go
    # past the goal and come back.
    n = _lab4()
    c = n.cubic_coefficients(0.0, 1.0, 2.0)
    xs = [n.position_at(c, 2.0 * i / 200) for i in range(201)]
    assert all(xs[i] <= xs[i + 1] + 1e-12 for i in range(len(xs) - 1))
    assert max(xs) <= 1.0 + 1e-9


def test_a_move_to_the_same_place_stays_put():
    n = _lab4()
    c = n.cubic_coefficients(0.7, 0.7, 3.0)
    assert all(n.position_at(c, t) == pytest.approx(0.7)
               for t in (0.0, 1.0, 2.0, 3.0))


# --- velocity: the conditions that matter -------------------------------------

def test_starts_at_rest_and_ends_at_rest():
    n = _lab4()
    c = n.cubic_coefficients(0.0, 3.0, 4.0)
    assert n.velocity_at(c, 0.0) == pytest.approx(0.0)
    assert n.velocity_at(c, 4.0) == pytest.approx(0.0)


def test_fastest_at_the_halfway_point():
    n = _lab4()
    T = 4.0
    c = n.cubic_coefficients(0.0, 2.0, T)
    speeds = [(abs(n.velocity_at(c, T * i / 100)), T * i / 100)
              for i in range(101)]
    _, t_peak = max(speeds)
    assert t_peak == pytest.approx(T / 2, abs=T / 50)


def test_peak_speed_matches_the_closed_form():
    # For this cubic the maximum speed is exactly 1.5 * delta / T.
    n = _lab4()
    p0, pf, T = 0.0, 3.0, 2.0
    c = n.cubic_coefficients(p0, pf, T)
    assert abs(n.velocity_at(c, T / 2)) == pytest.approx(1.5 * (pf - p0) / T)


def test_taking_twice_as_long_halves_the_speed():
    n = _lab4()
    fast = n.cubic_coefficients(0.0, 1.0, 2.0)
    slow = n.cubic_coefficients(0.0, 1.0, 4.0)
    assert abs(n.velocity_at(slow, 2.0)) == pytest.approx(
        abs(n.velocity_at(fast, 1.0)) / 2)


def test_velocity_is_negative_when_moving_backwards():
    n = _lab4()
    c = n.cubic_coefficients(1.0, -1.0, 2.0)
    assert n.velocity_at(c, 1.0) < 0


# --- sampling and the whole trajectory ----------------------------------------

def test_sampling_includes_both_endpoints():
    ts = _lab4().sample_times(2.0, 0.5)
    assert ts[0] == pytest.approx(0.0)
    assert ts[-1] == pytest.approx(2.0)
    assert len(ts) == 5


def test_trajectory_runs_from_start_to_goal_in_3d():
    n = _lab4()
    start, goal = (-1.0, -0.5, 0.5), (1.0, 0.5, 1.0)
    pts, _ = n.build_trajectory(start, goal, 4.0, 0.5)
    assert pts[0] == pytest.approx(start)
    assert pts[-1] == pytest.approx(goal)


def test_every_axis_moves_independently():
    # z holds still while x and y move — a cubic per axis, not one shared.
    n = _lab4()
    pts, _ = n.build_trajectory((0.0, 0.0, 0.8), (1.0, 1.0, 0.8), 3.0, 0.5)
    assert all(p[2] == pytest.approx(0.8) for p in pts)


def test_samples_bunch_at_the_ends_and_spread_in_the_middle():
    # This is what makes the speed profile visible in flight: uniform in time
    # means uneven in space.
    n = _lab4()
    d = n.distance
    pts, _ = n.build_trajectory((0.0, 0.0, 0.6), (2.0, 0.0, 0.6), 4.0, 0.5)
    legs = [d(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]
    assert legs[len(legs) // 2] > legs[0]
    assert legs[len(legs) // 2] > legs[-1]


def test_reported_speed_is_zero_at_both_ends():
    _, speeds = _lab4().build_trajectory(
        (0.0, 0.0, 0.5), (1.0, 1.0, 1.0), 4.0, 0.5)
    assert speeds[0] == pytest.approx(0.0)
    assert speeds[-1] == pytest.approx(0.0)
    assert max(speeds) > 0


def test_a_trajectory_inside_the_box_stays_inside_the_box():
    pts, _ = _lab4().build_trajectory(
        (-1.4, -1.4, 0.3), (1.4, 1.4, 1.9), 5.0, 0.5)
    assert all(inside(p) for p in pts)
