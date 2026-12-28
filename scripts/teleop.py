"""Keyboard driving for the car (runs inside the ROS container, started by scripts/teleop)."""

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist

SPEED, FAST, TURN = 0.15, 0.5, 1.0  # m/s, m/s, rad/s

# key: (forward speed in m/s, turn direction: +1 left, -1 right)
KEYS = {
    "i": (SPEED, 0), "o": (FAST, 0), ",": (-SPEED, 0),
    "j": (0.0, 1), "l": (0.0, -1),
    "u": (SPEED, 1), "p": (SPEED, -1),
    "m": (-SPEED, -1), ".": (-SPEED, 1),
}

HELP = f"""
  u     i     o     p        u/p  forward left/right
        forward FAST         i    forward ({SPEED} m/s)
  j     k     l              o    forward fast ({FAST} m/s)
  m     ,     .              j/l  turn      k  stop (any other key too)
                             ,    reverse   m/.  reverse turning
  Ctrl+C to quit
"""


def main():
    """Read single keypresses and publish the matching speed until Ctrl+C (topic: first argument, else /cmd_vel)."""
    rclpy.init()
    node = rclpy.create_node("car_teleop")
    pub = node.create_publisher(Twist, sys.argv[1] if len(sys.argv) > 1 else "cmd_vel", 10)
    settings = termios.tcgetattr(sys.stdin)
    print(HELP)
    try:
        tty.setcbreak(sys.stdin)
        while True:
            if not select.select([sys.stdin], [], [], 0.1)[0]:
                continue
            speed, turn = KEYS.get(sys.stdin.read(1), (0.0, 0))
            msg = Twist()
            msg.linear.x = float(speed)
            msg.angular.z = float(turn * TURN)
            pub.publish(msg)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


if __name__ == "__main__":
    main()
