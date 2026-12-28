"""Turning controller maths: makes the car turn as fast as it is told to.

The tyres skid sideways in a turn, so the car turns less than commanded, hardly at all for gentle turns.
This is a PI controller with feed-forward: ask for the wanted rate, then push harder in proportion to the
error now (kp) and to the error built up over time (ki), which closes the gap that kp alone leaves.

Nothing here uses ROS. Turn rates are in rad/s (positive = left), times in seconds.
Check with: python3 ros/test_turn.py
"""


def clamp(value, limit):
    """Return value, held within -limit and +limit."""
    return max(-limit, min(limit, value))


def turn_error(wanted, measured):
    """Return how much turn rate is missing.

    wanted: the turn rate that was asked for.
    measured: the turn rate the gyro reports.
    The result is positive when the car needs to turn further left.
    """
    return wanted - measured


def update_integral(integral, error, dt, limit):
    """Return the new running total of the error over time.

    integral: the total so far.
    error: the missing turn rate right now.
    dt: how long it has been since the last update.
    limit: the total must stay between -limit and +limit. Without it, a stuck car would build up a huge
    total and spin wildly once freed.
    """
    return clamp(integral + error * dt, limit)


def turn_command(wanted, error, integral, kp, ki, limit):
    """Return the turn rate to send to the motors.

    Start from what was asked for, then add a push proportional to the error now (kp)
    and another proportional to the error built up so far (ki).
    The result must stay between -limit and +limit.
    If no turn was asked for (wanted is 0), return 0.
    """
    return clamp(wanted + kp * error + ki * integral, limit) if wanted != 0 else 0.0
