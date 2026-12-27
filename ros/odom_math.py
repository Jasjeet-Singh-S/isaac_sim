"""YOUR PART: the maths that turns sensor readings into the car's position.

Fill in the three functions marked TODO (see ODOMETRY.md), then run:

    python3 ros/test_odometry.py

Nothing here uses ROS. Angles are in radians, distances in metres, times in seconds.
x points forward from the start, y to the left, and a positive heading change is a left turn.
"""

import math


def wheel_distance(angle_now, angle_before, radius):
    """Return how far a wheel rolled between two encoder readings.

    angle_now, angle_before: total wheel rotation in radians (it keeps counting past 2*pi).
    radius: wheel radius in metres.
    The result is negative when the wheel rolled backwards.
    """
    return (angle_now - angle_before) * radius


def heading_change(gyro_z, dt):
    """Return how much the car turned, in radians.

    gyro_z: turn rate from the IMU in rad/s.
    dt: how long it turned at that rate, in seconds.
    """
    return gyro_z * dt


def update_pose(x, y, heading, distance, turn):
    """Return the new (x, y, heading) after one small step.

    x, y, heading: where the car was.
    distance: how far its centre moved during the step (negative in reverse).
    turn: how much the heading changed during the step.
    The returned heading must stay between -pi and +pi.
    """
    return (x + distance * math.cos(heading + turn),
            y + distance * math.sin(heading + turn),
            math.atan2(math.sin(heading + turn), math.cos(heading + turn)))
