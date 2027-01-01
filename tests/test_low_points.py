"""Tests for roomcar/core/low_points.py."""

import math

import numpy as np

from roomcar.core import low_points

FLOOR, BAR, HIGH = (0.3, 0.0, -0.040), (0.3, 0.0, -0.010), (0.3, 0.0, 0.20)
STEP = math.radians(1)


def test_floor_and_high_readings_are_dropped():
    """Only things standing low on the floor remain."""
    assert low_points.above_floor([FLOOR, BAR, HIGH]).tolist() == [list(BAR)]
    assert len(low_points.above_floor([(0.5, 0.0, -0.030)])) == 0, "floor with 1 cm of noise is still floor"


def test_what_the_lidar_sees_is_not_repeated():
    """The lidar sits 6 cm behind base_link."""
    ranges = np.full(360, 5.0)  # index 180 is straight ahead
    assert len(low_points.missed_by_lidar(np.array([BAR]), ranges, -math.pi, STEP)) == 1, "lidar looks over it"
    ranges[178:183] = 0.36
    assert len(low_points.missed_by_lidar(np.array([BAR]), ranges, -math.pi, STEP)) == 0, "lidar sees it too"


def test_cells():
    """Readings are placed on the map from the car's pose."""
    found = low_points.cells(np.array([BAR]), 1.0, 2.0, math.pi / 2)
    assert len(found) == 1
    x, y = low_points.centre(found.pop())
    assert abs(x - 1.0) < 0.03 and abs(y - 2.3) < 0.03, (x, y)
