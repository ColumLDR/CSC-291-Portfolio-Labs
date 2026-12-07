"""Offline checks for Lab 5 — no simulator, no drone, milliseconds.

These are a **preflight check**, not a correctness check. They cannot tell you
whether your path is a good shape, because the shape is yours to choose. What
they can tell you is whether it is a legal, flyable plan: the right kind of data,
inside the geofence, off the floor, no repeated points, no impossible hops.

Everything below is something that would otherwise go wrong in the air, where it
costs you a whole flight to find out.

Run with:
    cd ~/ros_ws/src/lab_waypoints && python3 -m pytest test -q
"""

import math
import sys
from pathlib import Path

import pytest

# --- the rules your path has to obey -----------------------------------------
# These are the numbers the tests below enforce, in one place, so you can see
# exactly what is being asked of you.

LO = (-1.5, -1.5, 0.0)      # the bridge's geofence. Outside this it REFUSES.
HI = (1.5, 1.5, 2.0)
MIN_POINTS = 2              # a one-point plan is not a path
MIN_ALTITUDE = 0.1          # the geofence allows z = 0; that is the floor
MIN_PATH = 0.3              # a plan that does not move is a hover


def inside(p):
    """The geofence rule, inline so this package needs nothing but itself."""
    return all(LO[i] <= p[i] <= HI[i] for i in range(3))


def _lab5():
    pytest.importorskip(
        "rclpy", reason="run these inside the container, e.g. "
                        "docker exec crazysim bash -lc "
                        "'cd ~/ros_ws/src/lab_waypoints && "
                        "python3 -m pytest test -q'")
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from lab_waypoints.lab_waypoints import LabWaypointsNode
    return LabWaypointsNode


def _plan():
    return _lab5().make_waypoints()


# --- distance -----------------------------------------------------------------

def test_distance_is_zero_for_the_same_point():
    assert _lab5().distance((1.0, 2.0, 3.0), (1.0, 2.0, 3.0)) == pytest.approx(0.0)


def test_distance_is_3d_not_just_horizontal():
    # Forgetting the z term makes the drone "arrive" while still climbing.
    assert _lab5().distance((0.0, 0.0, 0.0), (0.0, 0.0, 2.0)) == pytest.approx(2.0)


def test_distance_matches_pythagoras():
    assert _lab5().distance((0.0, 0.0, 0.0), (1.0, 2.0, 2.0)) == pytest.approx(3.0)


# --- should_advance -----------------------------------------------------------

def test_do_not_advance_while_still_far_away():
    assert _lab5().should_advance(0.8, 0.15, 0.0, 1.0) is False


def test_do_not_advance_the_instant_you_arrive():
    # Inside tolerance, but it has not stayed there yet.
    assert _lab5().should_advance(0.10, 0.15, 0.0, 1.0) is False


def test_advance_once_it_has_held_long_enough():
    assert _lab5().should_advance(0.10, 0.15, 1.5, 1.0) is True


def test_do_not_advance_if_it_drifted_back_out():
    assert _lab5().should_advance(0.4, 0.15, 0.0, 1.0) is False


def test_zero_hold_time_advances_as_soon_as_it_is_close():
    assert _lab5().should_advance(0.10, 0.15, 0.0, 0.0) is True


# --- your flight plan ---------------------------------------------------------
# These pass for a straight line, a square, a circle, a helix, or anything else
# you invent. They only check that the plan is legal.

def test_the_plan_is_a_list_of_points():
    plan = _plan()
    assert plan is not None, "make_waypoints() returned None"
    assert len(plan) > 0, "make_waypoints() returned an empty plan"
    for i, p in enumerate(plan):
        assert len(p) == 3, (
            f"waypoint {i} is {p} — every waypoint needs exactly three "
            f"numbers, (x, y, z)")


def test_every_coordinate_is_a_number():
    for i, p in enumerate(_plan()):
        for axis, c in zip("xyz", p):
            assert math.isfinite(float(c)), (
                f"waypoint {i} has {axis}={c} — not a usable number. A "
                f"division by zero or the sqrt of a negative gives you this.")


def test_the_plan_has_at_least_two_waypoints():
    plan = _plan()
    assert len(plan) >= MIN_POINTS, (
        f"{len(plan)} waypoint(s) — a path needs at least {MIN_POINTS}")


def test_every_waypoint_is_inside_the_geofence():
    for i, p in enumerate(_plan()):
        assert inside(p), (
            f"waypoint {i} {tuple(round(c, 2) for c in p)} is outside the "
            f"geofence {LO}..{HI} — the bridge will REFUSE it and the drone "
            f"will sit at the previous waypoint forever")


def test_no_waypoint_is_on_the_floor():
    for i, p in enumerate(_plan()):
        assert p[2] >= MIN_ALTITUDE, (
            f"waypoint {i} is at z={p[2]:.2f} — the geofence allows z=0, but "
            f"that is the floor, and the drone will fly into it")


def test_no_two_waypoints_in_a_row_are_the_same():
    # Consecutive only: a closed path legally repeats its first point at the
    # end, and a figure-8 legally crosses itself.
    plan = _plan()
    for i in range(len(plan) - 1):
        assert math.dist(plan[i], plan[i + 1]) > 1e-6, (
            f"waypoints {i} and {i + 1} are the same point — the drone would "
            f"wait there twice for no reason. An off-by-one in a loop does this.")


def test_the_plan_actually_goes_somewhere():
    plan = _plan()
    total = sum(math.dist(plan[i], plan[i + 1]) for i in range(len(plan) - 1))
    assert total >= MIN_PATH, (
        f"the whole path is only {total:.2f} m long — that is a hover, not a "
        f"path")


def test_the_plan_is_the_same_every_time_you_ask_for_it():
    # No random, and no accidentally mutating a shared list.
    first = [tuple(p) for p in _plan()]
    second = [tuple(p) for p in _plan()]
    assert first == second, (
        "make_waypoints() gave two different answers — the drone should fly "
        "the same path every run, or you cannot compare one flight to the next")
