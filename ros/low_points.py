"""Turns readings from the low distance sensors into obstacles worth remembering. Pure functions, no ROS.

Check with: python3 ros/test_low_points.py
Points are (x, y, z) in the car's base_link frame, which sits at axle height above the floor.
"""

import math

import numpy as np

AXLE_HEIGHT = 0.040  # base_link above the floor; keep in step with sim/ugv02.py
LIDAR_X = -0.060  # lidar position along the car
FLOOR_MARGIN = 0.015  # readings lower than this are the floor (plus sensor noise)
TOP = 0.17  # higher than this the lidar (19 cm) sees it anyway
CELL = 0.04  # metres: size of one remembered spot


def above_floor(points):
    """Keep only readings that come from something standing on the floor, not the floor itself."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    height = points[:, 2] + AXLE_HEIGHT
    return points[(height > FLOOR_MARGIN) & (height < TOP)]


def missed_by_lidar(points, ranges, angle_min, angle_step, tolerance=0.08):
    """Keep only readings the lidar does not see too.

    Walls and furniture the lidar already sees are in its map; remembering them again would thicken them.
    """
    ranges = np.asarray(ranges, dtype=float)
    if not len(points) or not len(ranges):
        return points
    keep = []
    window = max(int(math.radians(2) / angle_step), 1)
    for point in points:
        distance = math.hypot(point[0] - LIDAR_X, point[1])
        index = int(round((math.atan2(point[1], point[0] - LIDAR_X) - angle_min) / angle_step))
        seen = ranges[np.arange(index - window, index + window + 1) % len(ranges)]
        if not np.any(np.abs(seen - distance) < tolerance):
            keep.append(point)
    return np.array(keep).reshape(-1, 3)


def cells(points, x, y, heading):
    """Return the map cells (column, row) under the readings, for a car at (x, y, heading)."""
    c, s = math.cos(heading), math.sin(heading)
    return {(math.floor((x + c * px - s * py) / CELL), math.floor((y + s * px + c * py) / CELL))
            for px, py, _ in points}


def centre(cell):
    """Return the (x, y) middle of a remembered cell."""
    return (cell[0] + 0.5) * CELL, (cell[1] + 0.5) * CELL
