"""ROS node: corrects turn commands using the gyro, so the car turns as fast as it was told to.

Reads   /cmd_vel_raw (what the driver or Nav2 wants), /imu
Writes  /cmd_vel (what the motors are told)

The maths is in roomcar/core/turn_math.py. Start with: scripts/turn
"""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu

from roomcar.core.turn_math import turn_command, turn_error, update_integral

KP = 0.5  # push per rad/s of error right now
KI = 2.0  # push per rad of error built up over time
INTEGRAL_LIMIT = 1.0  # rad
COMMAND_LIMIT = 2.5  # rad/s
COMMAND_TIMEOUT = 0.5  # seconds without a new command before the car is stopped


class TurnControlNode(Node):
    """Passes forward speed through and closes a loop around the turn rate."""

    def __init__(self):
        """Set up the publisher, the subscribers and the report timer."""
        super().__init__("turn_control")
        self.wanted = (0.0, 0.0)  # forward speed, turn rate
        self.wanted_at = None  # wall time of the last command; None while idle
        self.integral = 0.0
        self.last_time = None
        self.shown = None
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(Twist, "cmd_vel_raw", self.on_command, 10)
        self.create_subscription(Imu, "imu", self.on_imu, 50)
        self.create_timer(1.0, self.report)

    def on_command(self, msg):
        """Remember what is wanted; forget the built-up error if the turn stopped or reversed."""
        if msg.angular.z * self.wanted[1] <= 0:
            self.integral = 0.0
        self.wanted = (msg.linear.x, msg.angular.z)
        self.wanted_at = time.monotonic()

    def on_imu(self, msg):
        """Each gyro reading: compare with what is wanted and send a corrected command."""
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.last_time is None else min(max(now - self.last_time, 0.0), 0.1)
        self.last_time = now
        if self.wanted_at is None:  # idle: publish nothing, so other drivers are not overridden
            return
        if time.monotonic() - self.wanted_at > COMMAND_TIMEOUT:
            self.wanted, self.wanted_at, self.integral = (0.0, 0.0), None, 0.0
            self.pub.publish(Twist())
            return
        speed, wanted = self.wanted
        error = turn_error(wanted, msg.angular_velocity.z)
        self.integral = update_integral(self.integral, error, dt, INTEGRAL_LIMIT)
        command = Twist()
        command.linear.x = float(speed)
        command.angular.z = float(turn_command(wanted, error, self.integral, KP, KI, COMMAND_LIMIT))
        self.pub.publish(command)
        self.shown = (wanted, msg.angular_velocity.z, command.angular.z)

    def report(self):
        """Once a second while turning, print what was asked, measured and sent."""
        if self.shown and self.wanted_at is not None and self.shown[0]:
            wanted, measured, sent = self.shown
            self.get_logger().info(f"wanted {wanted:+.2f}  measured {measured:+.2f}  sent {sent:+.2f} rad/s")


def main():
    """Run the node until Ctrl+C."""
    rclpy.init()
    try:
        rclpy.spin(TurnControlNode())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
