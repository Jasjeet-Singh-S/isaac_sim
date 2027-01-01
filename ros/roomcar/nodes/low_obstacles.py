"""ROS node: remembers obstacles too low for the lidar, so Nav2 keeps away from them.

Reads   /tof (readings of the three low distance sensors), /scan, TF map -> base_link
Writes  /low_obstacles (remembered spots on the map)

Spots are kept until the node is restarted: the sensors only look forwards, so the car must not forget
what it saw once it turns away. Something moved later stays remembered for that run.
"""

import math
from collections import Counter

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from roomcar.core import low_points

HITS_NEEDED = 3  # readings in the same spot before believing it


class LowObstacles(Node):
    """Collects low readings in map coordinates and republishes them."""

    def __init__(self):
        """Subscribe to the sensors and republish the remembered spots five times a second."""
        super().__init__("low_obstacles", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.scan = None
        self.hits = Counter()  # map cell -> number of readings there
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "tof", self.on_tof, 10)
        self.pub = self.create_publisher(PointCloud2, "low_obstacles", 10)
        self.create_timer(0.2, self.publish)

    def on_scan(self, msg):
        """Keep the newest lidar scan."""
        self.scan = msg

    def on_tof(self, msg):
        """Add the new readings that are low obstacles to the memory."""
        if self.scan is None:
            return
        try:
            t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time()).transform
        except TransformException:
            return
        points = np.array([[p[0], p[1], p[2]] for p in point_cloud2.read_points(msg, ("x", "y", "z"))])
        points = low_points.missed_by_lidar(low_points.above_floor(points), self.scan.ranges,
                                            self.scan.angle_min, self.scan.angle_increment)
        heading = 2 * math.atan2(t.rotation.z, t.rotation.w)
        self.hits.update(low_points.cells(points, t.translation.x, t.translation.y, heading))

    def publish(self):
        """Send every spot seen often enough."""
        spots = [low_points.centre(cell) for cell, count in self.hits.items() if count >= HITS_NEEDED]
        if spots:
            cloud = point_cloud2.create_cloud_xyz32(Header(frame_id="map"), [(x, y, 0.1) for x, y in spots])
            self.pub.publish(cloud)


def main():
    """Run the node until Ctrl+C."""
    rclpy.init()
    try:
        rclpy.spin(LowObstacles())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
