"""Notices when the car is stuck and marks the spot. Pure functions: python3 ros/test_stuck.py

The lidar is used to decide, not the wheels: stuck wheels can spin and fool odometry, but if the car is
not really moving, the scan stays the same. A car wriggling against an obstacle turns a little, which
changes the scan, so a second check looks only at how far away things are, ignoring their direction.
"""

import math

import numpy as np

SAME = 0.02  # metres: scans that differ by less than this (typically) mean the car has not moved


def unmoved(before, now):
    """True if two lidar scans (arrays of ranges) are so alike that the car cannot have moved or turned."""
    before, now = np.asarray(before, dtype=float), np.asarray(now, dtype=float)
    if before.shape != now.shape:
        return False
    both = np.isfinite(before) & np.isfinite(now) & (before > 0) & (now > 0)
    if both.sum() < 0.3 * len(before):
        return False  # too little to judge
    return float(np.percentile(np.abs(before[both] - now[both]), 75)) < SAME


def not_travelled(before, now, limit=0.15):
    """True if the car has not gone anywhere, even if it has turned.

    Turning shifts the readings to other directions but keeps the same set of distances, so the two scans
    are sorted before comparing. Driving somewhere changes the distances themselves.
    The limit allows for the lidar sitting behind the car's centre: turning alone moves it up to 12 cm.
    """
    before, now = np.asarray(before, dtype=float), np.asarray(now, dtype=float)
    before, now = before[np.isfinite(before) & (before > 0)], now[np.isfinite(now) & (now > 0)]
    if min(len(before), len(now)) < 100:
        return False
    steps = np.linspace(5, 95, 91)
    return float(np.percentile(np.abs(np.percentile(before, steps) - np.percentile(now, steps)), 75)) < limit


def room_behind(ranges, angle_min, angle_step, backwards=True, half_width=0.13):
    """Return how far (metres, from the lidar) the path is clear behind the car, or ahead if not backwards."""
    ranges = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_step * np.arange(len(ranges))
    seen = np.isfinite(ranges) & (ranges > 0)
    x, y = ranges[seen] * np.cos(angles[seen]), ranges[seen] * np.sin(angles[seen])
    ahead = -x if backwards else x
    in_the_way = ahead[(ahead > 0) & (np.abs(y) < half_width)]
    return float(in_the_way.min()) if len(in_the_way) else math.inf


def patch(x, y, heading, offset, radius=0.12, step=0.04):
    """Points filling a small disc `offset` metres ahead of a car at (x, y, heading): the blocked spot."""
    cx, cy = x + offset * math.cos(heading), y + offset * math.sin(heading)
    count = int(radius / step)
    return [(cx + i * step, cy + j * step)
            for i in range(-count, count + 1) for j in range(-count, count + 1)
            if math.hypot(i * step, j * step) <= radius + 1e-9]
