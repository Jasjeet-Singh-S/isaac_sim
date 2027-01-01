"""Tests for roomcar/core/score_math.py."""

import math

from roomcar.core import score_math

BOX = [(1.0, 0.0, 0.2, 0.4, 0.0, False)]
WALL = [(0.0, 0.0, 0.1, 4.0, 0.0, False)]  # splits the room in two


def test_clearance():
    """Gaps from the car's outline to a box."""
    assert abs(score_math.distance_to_solids(0.0, 0.0, BOX) - 0.9) < 1e-9
    assert abs(score_math.clearance(0.0, 0.0, 0.0, BOX) - (0.9 - 0.126)) < 1e-9, "nose to box"
    assert abs(score_math.clearance(0.0, 0.0, math.pi / 2, BOX) - (0.9 - 0.11)) < 1e-9, "side to box"
    assert score_math.clearance(0.8, 0.0, 0.0, BOX) == 0.0, "touching"


def test_goals_are_reachable_and_repeatable():
    """Same seed, same goals, all on the car's side of the wall."""
    goals = score_math.pick_goals(10, WALL, (-2, 2, -2, 2), (-1.0, 0.0))
    assert len(goals) == 10 and all(x < -0.25 for x, _, _ in goals)
    assert goals == score_math.pick_goals(10, WALL, (-2, 2, -2, 2), (-1.0, 0.0))


def test_stalls():
    """Standing still counts; turning on the spot does not."""
    moving = [(t, 0.1 * t, 0.0, 0.0) for t in range(5)]
    still = [(t, 0.4, 0.0, 0.0) for t in range(5, 14)]
    assert score_math.stalls(moving) == []
    assert score_math.stalls(moving + still) == [(4, 9)]
    assert score_math.stalls([(t, 0.0, 0.0, 0.2 * t) for t in range(20)]) == [], "turning on the spot is not a stall"
