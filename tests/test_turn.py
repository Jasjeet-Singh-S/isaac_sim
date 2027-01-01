"""Tests for roomcar/core/turn_math.py."""

import pytest

from roomcar.core.turn_math import turn_command, turn_error, update_integral


@pytest.mark.parametrize("wanted, measured, want", [(0.5, 0.3, 0.2), (0.5, 0.7, -0.2), (-0.5, -0.3, -0.2)],
                         ids=["too slow", "too fast", "right turn too slow"])
def test_turn_error(wanted, measured, want):
    """The missing turn rate, with its sign."""
    assert turn_error(wanted, measured) == pytest.approx(want)


@pytest.mark.parametrize("args, want", [((0.1, 0.2, 0.5, 1.0), 0.2), ((0.1, -0.4, 0.5, 1.0), -0.1),
                                        ((0.9, 1.0, 1.0, 1.0), 1.0), ((-0.9, -1.0, 1.0, 1.0), -1.0)],
                         ids=["adds error x time", "can go down", "stops at +limit", "stops at -limit"])
def test_update_integral(args, want):
    """Running total of error over time, held within the limit."""
    assert update_integral(*args) == pytest.approx(want)


@pytest.mark.parametrize("args, want", [((0.5, 0.0, 0.0), 0.5), ((0.5, 0.2, 0.1), 0.8), ((-0.5, -0.2, -0.1), -0.8),
                                        ((2.0, 1.0, 1.0), 2.5), ((0.0, 0.1, 0.3), 0.0)],
                         ids=["no error", "adds both pushes", "right turn", "stops at the limit", "no turn asked"])
def test_turn_command(args, want):
    """What is sent to the motors, with kp 0.5, ki 2.0 and limit 2.5."""
    assert turn_command(*args, 0.5, 2.0, 2.5) == pytest.approx(want)


@pytest.mark.parametrize("wanted", [0.5, -1.0])
def test_controller_settles_on_a_sticky_car(wanted):
    """All three functions together reach the wanted rate despite tyre drag."""
    measured, integral = 0.0, 0.0
    for _ in range(500):  # 10 seconds
        error = turn_error(wanted, measured)
        integral = update_integral(integral, error, 0.02, 1.0)
        command = turn_command(wanted, error, integral, 0.5, 2.0, 2.5)
        drag = 0.3 if command > 0 else -0.3  # tyres scraping the floor
        target = command - drag if abs(command) > 0.3 else 0.0
        measured += (target - measured) * 0.2
    assert measured == pytest.approx(wanted, abs=1e-3)
