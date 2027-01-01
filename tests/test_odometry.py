"""Tests for roomcar/core/odom_math.py."""

import math

import pytest

from roomcar.core.odom_math import heading_change, update_pose, wheel_distance


@pytest.mark.parametrize("now, before, want", [(2 * math.pi, 0.0, 0.25133), (1.0, 3.0, -0.08), (5.0, 5.0, 0.0)],
                         ids=["one full turn", "backwards", "no movement"])
def test_wheel_distance(now, before, want):
    """A wheel rolls its radius times the angle it turned."""
    assert wheel_distance(now, before, 0.04) == pytest.approx(want, abs=1e-3)


@pytest.mark.parametrize("rate, dt, want", [(1.0, 0.5, 0.5), (-2.0, 0.1, -0.2)], ids=["left", "right"])
def test_heading_change(rate, dt, want):
    """Turn rate times time."""
    assert heading_change(rate, dt) == pytest.approx(want, abs=1e-3)


@pytest.mark.parametrize("args, want", [
    ((0, 0, 0, 1.0, 0.0), (1.0, 0.0, 0.0)),
    ((1, 1, math.pi / 2, 0.5, 0.0), (1.0, 1.5, math.pi / 2)),
    ((0, 0, 0, -0.3, 0.0), (-0.3, 0.0, 0.0)),
    ((2, 3, 0, 0.0, 0.4), (2.0, 3.0, 0.4)),
    ((0, 0, 3.1, 0.0, 0.1), (0.0, 0.0, 3.2 - 2 * math.pi)),
], ids=["straight ahead", "facing left", "reversing", "turning on the spot", "heading wraps past +pi"])
def test_update_pose(args, want):
    """One step from a known pose."""
    assert update_pose(*args) == pytest.approx(want, abs=1e-3)


def test_square_drive_returns_home():
    """Drive a 1 m square in small steps and end up where it started."""
    pose = (0.0, 0.0, 0.0)
    for _ in range(4):
        for _ in range(100):
            pose = update_pose(*pose, 0.01, 0.0)
        for _ in range(90):
            pose = update_pose(*pose, 0.0, math.radians(1))
    assert pose == pytest.approx((0.0, 0.0, 0.0), abs=1e-3)
