"""Checks ros/low_points.py. Run: python3 ros/test_low_points.py"""

import math

import numpy as np

import low_points

floor, bar, high = (0.3, 0.0, -0.040), (0.3, 0.0, -0.010), (0.3, 0.0, 0.20)
assert low_points.above_floor([floor, bar, high]).tolist() == [list(bar)], "only the bar"
assert len(low_points.above_floor([(0.5, 0.0, -0.030)])) == 0, "floor with 1 cm of noise is still floor"

step = math.radians(1)
ranges = np.full(360, 5.0)  # index 180 is straight ahead; the lidar sits 6 cm behind base_link
assert len(low_points.missed_by_lidar(np.array([bar]), ranges, -math.pi, step)) == 1, "lidar looks over it"
ranges[178:183] = 0.36
assert len(low_points.missed_by_lidar(np.array([bar]), ranges, -math.pi, step)) == 0, "lidar sees it too"

found = low_points.cells(np.array([bar]), 1.0, 2.0, math.pi / 2)
assert len(found) == 1
x, y = low_points.centre(found.pop())
assert abs(x - 1.0) < 0.03 and abs(y - 2.3) < 0.03, (x, y)
print("All tests pass.")
