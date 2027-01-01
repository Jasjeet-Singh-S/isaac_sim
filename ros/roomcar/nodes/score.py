"""ROS node: sends Nav2 many goals in the simulated room and scores how it does.

Needs scripts/sim --scene myroom and scripts/nav running (scripts/score starts this). Judged against the
simulator's true position, which the car itself never uses. Usage: score.py [number of goals] [label]
Writes one row per goal to /results/score_LABEL.csv.
"""

import csv
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

from roomcar.core import score_math

sys.path.insert(0, "/sim")  # the room's geometry, simulator only
import myroom

ARRIVED = 0.25  # metres from the goal, by the true position
HIT = 0.01  # metres: closer than this counts as touching
TIMEOUT = 90.0  # seconds per goal


def solids():
    """Footprints of everything the car could touch (anything reaching below its deck)."""
    return [(p.center[0], p.center[1], p.size[0], p.size[1], math.radians(p.yaw), p.round)
            for p in myroom.parts() if p.solid and p.name != "floor" and p.center[2] - p.size[2] / 2 < 0.15]


class Scorer(Node):
    """Drives through the goals one by one, recording the true path."""

    def __init__(self):
        """Subscribe to the true pose and Nav2's speed commands, and connect to Nav2."""
        super().__init__("score", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.pose = None  # (time, x, y, heading), true
        self.command = (0.0, 0.0)
        self.track = []  # (time, x, y, heading, commanded speed, commanded turn) for the current goal
        self.create_subscription(Odometry, "ground_truth", self.on_truth, 50)
        self.create_subscription(Twist, "cmd_vel_nav", self.on_command, 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")

    def on_truth(self, msg):
        """Record where the car really is."""
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        heading = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.pose = (now, p.x, p.y, heading)
        if not self.track or now - self.track[-1][0] >= 0.2:
            self.track.append((now, p.x, p.y, heading, *self.command))

    def on_command(self, msg):
        """Remember what Nav2 last asked for."""
        self.command = (msg.linear.x, msg.angular.z)

    def drive(self, goal, start):
        """Send one goal (world x, y, heading) and wait; return True if Nav2 said it succeeded."""
        message = NavigateToPose.Goal()
        message.pose.header.frame_id = "map"  # the map's origin is where the car starts
        message.pose.pose.position.x, message.pose.pose.position.y = goal[0] - start[0], goal[1] - start[1]
        message.pose.pose.orientation.z = math.sin(goal[2] / 2)
        message.pose.pose.orientation.w = math.cos(goal[2] / 2)
        self.track, self.command = [], (0.0, 0.0)
        sending = self.nav.send_goal_async(message)
        rclpy.spin_until_future_complete(self, sending, timeout_sec=20)
        handle = sending.result()
        if not handle or not handle.accepted:
            return False
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=TIMEOUT)
        if not result.done():
            rclpy.spin_until_future_complete(self, handle.cancel_goal_async(), timeout_sec=10)
            return False
        return result.result().status == GoalStatus.STATUS_SUCCEEDED


def main():
    """Score the goals, print a line for each and a summary."""
    count = int(sys.argv[1]) if len(sys.argv) > 1 else 50
    label = sys.argv[2] if len(sys.argv) > 2 else "run"
    rclpy.init()
    node = Scorer()
    if not node.nav.wait_for_server(timeout_sec=60):
        sys.exit("Nav2 is not running (scripts/nav).")
    things, start = solids(), myroom.to_world(*myroom.CAR_START)
    goals = score_math.pick_goals(count, things, myroom.bounds(), start)
    rows = []
    for number, goal in enumerate(goals, 1):
        began = time.monotonic()
        said_ok = node.drive(goal, start)
        _, x, y, _ = node.pose
        error = math.hypot(x - goal[0], y - goal[1])
        gap = min(score_math.clearance(s[1], s[2], s[3], things) for s in node.track)
        still = score_math.stalls([s[:4] for s in node.track])
        notes = []
        for at, length in still:
            samples = [s for s in node.track if at <= s[0] <= at + length]
            speed = sum(abs(s[4]) for s in samples) / len(samples)
            turn = sum(abs(s[5]) for s in samples) / len(samples)
            notes.append(f"{length:.0f}s at {math.dist(samples[0][1:3], goal[:2]):.2f}m from goal, "
                         f"asked v={speed:.2f} w={turn:.2f}")
        row = {"goal": number, "x": round(goal[0], 2), "y": round(goal[1], 2), "ok": int(said_ok and error <= ARRIVED),
               "nav_ok": int(said_ok), "error_m": round(error, 3), "closest_cm": round(gap * 100, 1),
               "hit": int(gap < HIT), "seconds": round(time.monotonic() - began), "stalls": len(still),
               "stall_notes": "; ".join(notes)}
        rows.append(row)
        print(f"{number:2d}/{count} {'OK ' if row['ok'] else 'NO '} off {error:.2f} m, closest {gap * 100:.0f} cm, "
              f"{row['seconds']} s {('| stalled ' + row['stall_notes']) if still else ''}", flush=True)
        with open(f"/results/score_{label}.csv", "w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
    errors = sorted(r["error_m"] for r in rows)
    print(f"SUMMARY {label}: {sum(r['ok'] for r in rows)}/{count} arrived, {sum(r['hit'] for r in rows)} touched "
          f"something, {sum(r['stalls'] for r in rows)} stalls, typical miss {errors[count // 2]:.2f} m", flush=True)


if __name__ == "__main__":
    main()
