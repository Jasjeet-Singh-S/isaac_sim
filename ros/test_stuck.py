"""Checks ros/stuck.py. Run: python3 ros/test_stuck.py"""

import math

import numpy as np

import stuck

rng = np.random.default_rng(0)
scan = 2 + np.sin(np.linspace(0, 12, 360))
assert stuck.unmoved(scan, scan + rng.normal(0, 0.005, 360)), "noise alone is not movement"
assert not stuck.unmoved(scan, scan - 0.1), "driving 10 cm is movement"
assert not stuck.unmoved(scan, np.roll(scan, 10)), "turning 10 degrees is movement"
assert not stuck.unmoved(scan, np.full(360, np.inf)), "an empty scan proves nothing"

assert stuck.not_travelled(scan, np.roll(scan, 40) + rng.normal(0, 0.005, 360)), "turning on the spot"
assert not stuck.not_travelled(scan, scan + 0.6 * np.cos(np.linspace(-math.pi, math.pi, 360)) + 0.1), "driving off"

ranges = np.full(360, 3.0)  # angles -180..179 degrees: index 0 is straight behind, 180 straight ahead
ranges[0], ranges[180] = 0.5, 0.2
assert abs(stuck.room_behind(ranges, -math.pi, math.radians(1)) - 0.5) < 1e-6
assert abs(stuck.room_behind(ranges, -math.pi, math.radians(1), backwards=False) - 0.2) < 1e-6

points = stuck.patch(1.0, 1.0, math.pi / 2, 0.22)
assert all(math.dist(p, (1.0, 1.22)) <= 0.13 for p in points) and len(points) > 20
print("All tests pass.")
