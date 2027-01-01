"""ROS node: drives to one frontier after another until the whole reachable area is mapped, then returns.

Needs slam_toolbox and Nav2 running (scripts/explore starts everything). Saves the map every two minutes
and when done, then exits and leaves /maps/.NAME.done so scripts/explore can close the simulator.
If the car gets stuck it backs out and marks the spot as blocked. Usage: explore.py MAP_NAME
"""

import math
import os
import shutil
import subprocess
import sys
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from roomcar.core import frontiers, stuck

GOAL_TIMEOUT = 120.0  # seconds before giving up on one goal
SAVE_EVERY = 120.0  # seconds
SKIP_RADIUS = 0.4  # metres: do not return to a frontier this close to one already tried
EMPTY_CHECKS = 8  # seconds without any frontier before declaring the map finished
STUCK_AFTER = 30.0  # seconds with an unchanged lidar scan while trying to drive
NO_PROGRESS_AFTER = 30.0  # seconds without going anywhere (turning and wriggling do not count)
BACK_OUT = 0.3  # metres to retreat when stuck
BACK_SPEED = 0.1  # m/s
GIVE_UP_AFTER = 4  # times stuck in a row, without reaching anywhere, before stopping


class Explorer(Node):
    """Picks the nearest untried frontier and sends it to Nav2."""

    def __init__(self, name):
        """Subscribe to the map, connect to Nav2 and start the once-a-second decision timer."""
        super().__init__("explorer", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.name = name
        self.map = None
        self.tried = []  # frontier centres (x, y) already driven to
        self.goal = None  # handle of the goal being driven
        self.target = None  # frontier centre of that goal; None when free to choose
        self.sent_at = 0.0
        self.empty = 0
        self.returning = False
        self.saved_at = time.monotonic()
        self.scan = None
        self.still_since = None  # (time, scan) the car has been compared against
        self.same_place_since = None  # the same, for the check that ignores turning
        self.speed = 0.0  # last forward speed Nav2 asked for
        self.retreat = None  # (end time, speed) while backing out
        self.stuck_in_a_row = 0
        self.blocked = []  # points (x, y) on spots where the car got stuck
        self.low = []  # points (x, y) of low obstacles, from ros/roomcar/nodes/low_obstacles.py
        self.create_subscription(PointCloud2, "low_obstacles", self.on_low, 10)
        self.done = False
        self.interrupted = False  # the current goal was cancelled early: do not count its frontier as tried
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, "cmd_vel_nav", self.on_nav_command, 10)
        self.drive = self.create_publisher(Twist, "cmd_vel_raw", 10)
        self.block_pub = self.create_publisher(PointCloud2, "blocked", 10)
        self.create_timer(0.05, self.back_out)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(OccupancyGrid, "map", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.create_timer(1.0, self.step)

    def on_map(self, msg):
        """Keep the newest map."""
        self.map = msg

    def on_scan(self, msg):
        """Keep the newest lidar scan."""
        self.scan = msg

    def on_low(self, msg):
        """Keep the newest list of low obstacles."""
        self.low = [(float(p[0]), float(p[1])) for p in point_cloud2.read_points(msg, ("x", "y"))]

    def on_nav_command(self, msg):
        """Remember which way Nav2 is trying to drive."""
        if msg.linear.x:
            self.speed = msg.linear.x

    def robot_position(self):
        """Return the car's (x, y) on the map, or None if not known yet."""
        try:
            t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time()).transform.translation
        except TransformException:
            return None
        return t.x, t.y

    def to_world(self, cell):
        """Convert a map cell (row, column) to (x, y) metres."""
        info = self.map.info
        return (info.origin.position.x + (cell[1] + 0.5) * info.resolution,
                info.origin.position.y + (cell[0] + 0.5) * info.resolution)

    def candidates(self, robot):
        """Return the untried frontiers as (goal x-y, centre x-y), nearest first."""
        info = self.map.info
        grid = np.array(self.map.data, dtype=np.int8).reshape(info.height, info.width)
        cell = (int((robot[1] - info.origin.position.y) / info.resolution),
                int((robot[0] - info.origin.position.x) / info.resolution))
        cell = (min(max(cell[0], 0), info.height - 1), min(max(cell[1], 0), info.width - 1))
        for x, y in self.blocked + self.low:  # stuck spots and low obstacles count as walls
            row = int((y - info.origin.position.y) / info.resolution)
            col = int((x - info.origin.position.x) / info.resolution)
            if 0 <= row < info.height and 0 <= col < info.width:
                grid[row, col] = 100
        out = []
        for _, goal, centre in frontiers.find(grid, cell):
            centre_xy = self.to_world(centre)
            if all(math.dist(centre_xy, old) > SKIP_RADIUS for old in self.tried):
                out.append((self.to_world(goal), centre_xy))
        return out

    def step(self):
        """Once a second: keep driving, drop a goal that is no longer useful, or choose the next one."""
        self.publish_blocked()
        robot = self.robot_position()
        if self.done or self.retreat or self.map is None or robot is None or not self.nav.server_is_ready():
            return
        if self.target is not None and self.check_stuck():
            return
        if time.monotonic() - self.saved_at > SAVE_EVERY:
            self.save()
        if self.target is not None:
            age = time.monotonic() - self.sent_at
            if self.goal and not self.returning:
                gone = age > 5 and all(math.dist(c, self.target) > SKIP_RADIUS for _, c in self.candidates(robot))
                if gone or age > GOAL_TIMEOUT:  # already seen from here, or not getting there
                    self.goal.cancel_goal_async()
                    self.goal = None  # on_result picks up from here
                    self.interrupted = gone  # what is left of that edge may still need a visit
            return
        found = self.candidates(robot)
        if found:
            self.empty = 0
            goal, centre = found[0]
            self.get_logger().info(f"{len(found)} unexplored edges; driving to x={goal[0]:.1f} y={goal[1]:.1f}")
            self.send(goal, math.atan2(centre[1] - goal[1], centre[0] - goal[0]), centre)
            return
        self.empty += 1
        if self.empty == EMPTY_CHECKS and not self.returning:
            self.returning = True
            self.get_logger().info("Nothing left to explore. Saving the map and returning to the start.")
            self.save()
            self.send((0.0, 0.0), 0.0, (0.0, 0.0))

    def send(self, goal, heading, target):
        """Ask Nav2 to drive to goal (x, y) facing heading."""
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = "map"
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(goal[0]), float(goal[1])
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
        self.target, self.goal, self.sent_at = target, None, time.monotonic()
        self.still_since = self.same_place_since = None
        self.nav.send_goal_async(msg).add_done_callback(self.on_accepted)

    def on_accepted(self, future):
        """Keep the goal handle and ask to be told the result."""
        handle = future.result()
        if not handle.accepted:
            self.target = None
            return
        self.goal = handle
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        """Goal over (reached, failed or cancelled): remember the frontier and choose again."""
        ok = future.result().status == GoalStatus.STATUS_SUCCEEDED
        if ok:
            self.stuck_in_a_row = 0
        if self.returning and not self.retreat:
            self.finish(f"Exploration finished{'' if ok else ' (could not get back to the start)'}.")
            return
        if not self.interrupted:  # only places actually reached, or failed to reach, are written off
            self.tried.append(self.target)
        self.interrupted = False
        self.target = self.goal = None

    def check_stuck(self):
        """If the scan has not changed for a while despite a goal, start backing out. True if it did."""
        if self.scan is None:
            return False
        now = time.monotonic()
        ranges = np.array(self.scan.ranges)
        if self.still_since is None or not stuck.unmoved(self.still_since[1], ranges):
            self.still_since = (now, ranges)
        if self.same_place_since is None or not stuck.not_travelled(self.same_place_since[1], ranges):
            self.same_place_since = (now, ranges)
        if now - self.still_since[0] < STUCK_AFTER and now - self.same_place_since[0] < NO_PROGRESS_AFTER:
            return False
        try:
            t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time()).transform
        except TransformException:
            return False
        heading = 2 * math.atan2(t.rotation.z, t.rotation.w)
        backwards = self.speed >= 0  # retreat opposite to the way it was pushing
        self.stuck_in_a_row += 1
        self.get_logger().warn(f"Stuck at x={t.translation.x:.1f} y={t.translation.y:.1f} "
                               f"({self.stuck_in_a_row} in a row). Backing out and marking the spot.")
        self.keep_copy()
        self.blocked += stuck.patch(t.translation.x, t.translation.y, heading, 0.22 if backwards else -0.22)
        if self.goal:
            self.goal.cancel_goal_async()
            self.goal = None
            self.interrupted = True
        # The lidar is 6 cm ahead of the rear bumper and 19 cm behind the front one.
        bumper = 0.07 if backwards else 0.19
        clear = stuck.room_behind(self.scan.ranges, self.scan.angle_min, self.scan.angle_increment, backwards)
        distance = max(min(BACK_OUT, clear - bumper - 0.05), 0.0)
        self.retreat = (now + 1.0 + distance / BACK_SPEED, -BACK_SPEED if backwards else BACK_SPEED)
        self.still_since = self.same_place_since = None
        return True

    def back_out(self):
        """While retreating, drive straight; the first second only lets Nav2 finish cancelling."""
        if not self.retreat:
            return
        end, speed = self.retreat
        left = end - time.monotonic()
        msg = Twist()
        if left > 0:
            msg.linear.x = speed if left < (end - self.sent_at) else 0.0
            self.drive.publish(msg)
            return
        self.drive.publish(msg)
        self.retreat = None
        if self.returning:
            self.finish("Exploration finished (got stuck on the way back to the start).")
        elif self.stuck_in_a_row >= GIVE_UP_AFTER:
            self.finish("Giving up: stuck too many times in a row.")

    def publish_blocked(self):
        """Tell Nav2 about the blocked spots (repeated, in case it clears its costmaps)."""
        if self.blocked:
            header = Header(frame_id="map")
            points = [(x, y, 0.1) for x, y in self.blocked]
            self.block_pub.publish(point_cloud2.create_cloud_xyz32(header, points))

    def keep_copy(self):
        """Before the first time stuck can disturb the map, keep a copy of the last save."""
        source, copy = f"/maps/{self.name}", f"/maps/{self.name}_before_stuck"
        if os.path.exists(copy + ".png") or not os.path.exists(source + ".png"):
            return
        shutil.copy(source + ".png", copy + ".png")
        with open(source + ".yaml") as handle:
            text = handle.read().replace(f"{self.name}.png", f"{self.name}_before_stuck.png")
        with open(copy + ".yaml", "w") as handle:
            handle.write(text)

    def finish(self, message):
        """Save the final map, flag that exploring is over and exit."""
        self.done = True
        self.get_logger().info(message)
        self.save(wait=True)
        open(f"/maps/.{self.name}.done", "w").close()
        raise SystemExit

    def save(self, wait=False):
        """Write maps/NAME.png and .yaml, in the background unless wait is True."""
        self.saved_at = time.monotonic()
        process = subprocess.Popen(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", f"/maps/{self.name}",
                          "--fmt", "png", "--ros-args", "-p", "use_sim_time:=true"],
                         stdout=subprocess.DEVNULL)
        if wait:
            process.wait(timeout=60)


def main():
    """Run the explorer until Ctrl+C."""
    rclpy.init()
    try:
        rclpy.spin(Explorer(sys.argv[1] if len(sys.argv) > 1 else "explored"))
    except (KeyboardInterrupt, SystemExit):
        pass


if __name__ == "__main__":
    main()
