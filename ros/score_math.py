"""Measurements for the navigation scoring test (ros/score.py). Pure functions, no ROS.

Check with: python3 ros/test_score.py
A "solid" is a footprint on the floor: (centre x, centre y, width, depth, yaw in radians, round).
"""

import math
from collections import deque

import numpy as np

# Points around the car's outline (metres from its centre), for measuring how close it comes to things.
HALF_LENGTH, HALF_WIDTH = 0.126, 0.11
OUTLINE = [(a, b) for a in np.linspace(-HALF_LENGTH, HALF_LENGTH, 9) for b in (-HALF_WIDTH, HALF_WIDTH)] + \
          [(a, b) for a in (-HALF_LENGTH, HALF_LENGTH) for b in np.linspace(-HALF_WIDTH, HALF_WIDTH, 7)]


def distance_to_solids(px, py, solids):
    """Distance from a point to the nearest footprint (0 inside one)."""
    best = math.inf
    for cx, cy, width, depth, yaw, round_ in solids:
        dx, dy = px - cx, py - cy
        if round_:
            best = min(best, max(math.hypot(dx, dy) - width / 2, 0.0))
            continue
        c, s = math.cos(yaw), math.sin(yaw)
        best = min(best, math.hypot(max(abs(c * dx + s * dy) - width / 2, 0.0),
                                    max(abs(-s * dx + c * dy) - depth / 2, 0.0)))
    return best


def clearance(x, y, heading, solids):
    """Smallest gap between the car's outline and any footprint."""
    c, s = math.cos(heading), math.sin(heading)
    return min(distance_to_solids(x + c * a - s * b, y + s * a + c * b, solids) for a, b in OUTLINE)


def pick_goals(count, solids, bounds, start, seed=1, margin=0.25, step=0.05):
    """Choose `count` random goals (x, y, heading) the car can fit at and drive to from start.

    bounds: (west, east, south, north) of the room. margin: gap kept between the goal and anything solid.
    The same seed gives the same goals, so two settings can be compared.
    """
    west, east, south, north = bounds
    xs, ys = np.arange(west + margin, east - margin, step), np.arange(south + margin, north - margin, step)
    gap = np.array([[distance_to_solids(x, y, solids) for x in xs] for y in ys])
    passable = gap > HALF_WIDTH + 0.06  # room to drive through
    first = (int(np.argmin(abs(ys - start[1]))), int(np.argmin(abs(xs - start[0]))))
    reached, queue = {first}, deque([first])
    while queue:
        row, col = queue.popleft()
        for r, c in ((row + 1, col), (row - 1, col), (row, col + 1), (row, col - 1)):
            if 0 <= r < len(ys) and 0 <= c < len(xs) and passable[r, c] and (r, c) not in reached:
                reached.add((r, c))
                queue.append((r, c))
    free = sorted((r, c) for r, c in reached if gap[r, c] >= margin)
    rng = np.random.default_rng(seed)
    goals, previous = [], start
    while len(goals) < count:
        row, col = free[rng.integers(len(free))]
        goal = (float(xs[col]), float(ys[row]), float(rng.uniform(-math.pi, math.pi)))
        if math.dist(goal[:2], previous[:2]) > 0.8:  # worth driving to
            goals.append(goal)
            previous = goal
    return goals


def stalls(track, seconds=5.0, moved=0.02, turned=math.radians(3)):
    """Find the times the car sat still: a list of (start time, length) from (time, x, y, heading) samples."""
    found, anchor = [], 0
    for i in range(1, len(track) + 1):
        if i < len(track):
            _, x, y, h = track[i]
            _, ax, ay, ah = track[anchor]
            turn = abs(math.atan2(math.sin(h - ah), math.cos(h - ah)))
            if math.hypot(x - ax, y - ay) <= moved and turn <= turned:
                continue
        length = track[i - 1][0] - track[anchor][0]
        if length >= seconds:
            found.append((track[anchor][0], length))
        anchor = i
    return found
