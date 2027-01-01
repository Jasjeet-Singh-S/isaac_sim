"""Checks ros/score_math.py. Run: python3 ros/test_score.py"""

import math

import score_math

box = [(1.0, 0.0, 0.2, 0.4, 0.0, False)]
assert abs(score_math.distance_to_solids(0.0, 0.0, box) - 0.9) < 1e-9
assert abs(score_math.clearance(0.0, 0.0, 0.0, box) - (0.9 - 0.126)) < 1e-9, "nose to box"
assert abs(score_math.clearance(0.0, 0.0, math.pi / 2, box) - (0.9 - 0.11)) < 1e-9, "side to box"
assert score_math.clearance(0.8, 0.0, 0.0, box) == 0.0, "touching"

wall = [(0.0, 0.0, 0.1, 4.0, 0.0, False)]  # splits the room in two
goals = score_math.pick_goals(10, wall, (-2, 2, -2, 2), (-1.0, 0.0))
assert len(goals) == 10 and all(x < -0.25 for x, _, _ in goals), "only the reachable side"
assert goals == score_math.pick_goals(10, wall, (-2, 2, -2, 2), (-1.0, 0.0)), "repeatable"

moving = [(t, 0.1 * t, 0.0, 0.0) for t in range(5)]
still = [(t, 0.4, 0.0, 0.0) for t in range(5, 14)]
assert score_math.stalls(moving) == []
assert score_math.stalls(moving + still) == [(4, 9)], score_math.stalls(moving + still)
assert score_math.stalls([(t, 0.0, 0.0, 0.2 * t) for t in range(20)]) == [], "turning on the spot is not a stall"
print("All tests pass.")
