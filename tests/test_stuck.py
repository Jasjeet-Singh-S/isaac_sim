"""Tests for roomcar/core/stuck.py."""

import math

import numpy as np

from roomcar.core import stuck

SCAN = 2 + np.sin(np.linspace(0, 12, 360))
NOISE = np.random.default_rng(0).normal(0, 0.005, 360)


def test_unmoved():
    """Noise is not movement; driving and turning are."""
    assert stuck.unmoved(SCAN, SCAN + NOISE)
    assert not stuck.unmoved(SCAN, SCAN - 0.1), "driving 10 cm"
    assert not stuck.unmoved(SCAN, np.roll(SCAN, 10)), "turning 10 degrees"
    assert not stuck.unmoved(SCAN, np.full(360, np.inf)), "an empty scan proves nothing"


def test_not_travelled():
    """Turning on the spot does not count as going somewhere."""
    assert stuck.not_travelled(SCAN, np.roll(SCAN, 40) + NOISE)
    assert not stuck.not_travelled(SCAN, SCAN + 0.6 * np.cos(np.linspace(-math.pi, math.pi, 360)) + 0.1)


def test_room_behind():
    """Nearest thing in the car's path, behind or ahead."""
    ranges = np.full(360, 3.0)  # index 0 is straight behind, 180 straight ahead
    ranges[0], ranges[180] = 0.5, 0.2
    assert abs(stuck.room_behind(ranges, -math.pi, math.radians(1)) - 0.5) < 1e-6
    assert abs(stuck.room_behind(ranges, -math.pi, math.radians(1), backwards=False) - 0.2) < 1e-6


def test_patch():
    """The blocked spot is a disc ahead of the car."""
    points = stuck.patch(1.0, 1.0, math.pi / 2, 0.22)
    assert len(points) > 20
    assert all(math.dist(p, (1.0, 1.22)) <= 0.13 for p in points)
