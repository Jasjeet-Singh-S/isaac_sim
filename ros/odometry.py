"""ROS node: estimates the car's position from the front wheel encoders and the IMU gyro.

Reads   /joint_states (wheel angles), /imu
Writes  /odom, TF odom -> base_link -> base_scan
Compare /ground_truth (simulator only; printed next to the estimate, never used to compute it)

The maths is in odom_math.py. Start with: scripts/odom
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from odom_math import heading_change, update_pose, wheel_distance

WHEEL_RADIUS = 0.040  # keep in step with sim/ugv02.py
LIDAR_XYZ = (-0.060, 0.0, 0.150)  # lidar position relative to base_link (axle height)
WHEELS = ("front_left_wheel_joint", "front_right_wheel_joint")


def yaw_quaternion(msg_orientation, yaw):
    """Fill a ROS orientation with a rotation of `yaw` about the vertical axis."""
    msg_orientation.z = math.sin(yaw / 2)
    msg_orientation.w = math.cos(yaw / 2)


def seconds(stamp):
    """Convert a ROS time stamp to seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


class OdometryNode(Node):
    """Keeps a running position estimate and publishes it."""

    def __init__(self):
        """Set up publishers, subscribers and the fixed lidar transform."""
        super().__init__("odometry")
        self.pose = (0.0, 0.0, 0.0)  # x, y, heading
        self.gyro_z = 0.0
        self.last_angles = None
        self.last_time = None
        self.truth_start = None
        self.truth = None
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.publish_lidar_transform()
        self.create_subscription(Imu, "imu", self.on_imu, 50)
        self.create_subscription(JointState, "joint_states", self.on_wheels, 50)
        self.create_subscription(Odometry, "ground_truth", self.on_truth, 10)
        self.create_timer(1.0, self.report)

    def publish_lidar_transform(self):
        """Tell ROS where the lidar sits on the car."""
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "base_link"
        transform.child_frame_id = "base_scan"
        t = transform.transform.translation
        t.x, t.y, t.z = LIDAR_XYZ
        transform.transform.rotation.w = 1.0
        self.static_tf.sendTransform(transform)

    def on_imu(self, msg):
        """Remember the latest turn rate."""
        self.gyro_z = msg.angular_velocity.z

    def on_wheels(self, msg):
        """Each new encoder reading: work out the step, update the pose and publish it."""
        angles = [msg.position[msg.name.index(wheel)] for wheel in WHEELS]
        now = seconds(msg.header.stamp)
        if self.last_angles is None or now <= self.last_time:  # first reading, or the simulator restarted
            self.last_angles, self.last_time = angles, now
            return
        left, right = (wheel_distance(a, b, WHEEL_RADIUS) for a, b in zip(angles, self.last_angles))
        distance = (left + right) / 2  # the car's centre moves by the average of both sides
        dt = now - self.last_time
        turn = heading_change(self.gyro_z, dt)  # from the gyro: skidding wheels can't measure turns
        self.pose = update_pose(*self.pose, distance, turn)
        self.last_angles, self.last_time = angles, now
        self.publish(msg.header.stamp, distance / dt)

    def publish(self, stamp, speed):
        """Send the estimate as /odom and as the odom -> base_link transform."""
        x, y, heading = self.pose
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, "odom", "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = float(x), float(y)
        yaw_quaternion(odom.pose.pose.orientation, heading)
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = float(speed), float(self.gyro_z)
        self.odom_pub.publish(odom)
        transform = TransformStamped()
        transform.header.stamp, transform.header.frame_id, transform.child_frame_id = stamp, "odom", "base_link"
        transform.transform.translation.x, transform.transform.translation.y = float(x), float(y)
        yaw_quaternion(transform.transform.rotation, heading)
        self.tf.sendTransform(transform)

    def on_truth(self, msg):
        """Record the simulator's true position, measured from where this node first saw it."""
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.truth_start is None:
            self.truth_start = (p.x, p.y, yaw)
        x0, y0, yaw0 = self.truth_start
        dx, dy = p.x - x0, p.y - y0
        self.truth = (math.cos(yaw0) * dx + math.sin(yaw0) * dy, -math.sin(yaw0) * dx + math.cos(yaw0) * dy,
                      math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))

    def report(self):
        """Print the estimate, and how far off it is, once a second."""
        x, y, heading = self.pose
        line = f"estimate x={x:.2f} y={y:.2f} heading={math.degrees(heading):.0f}"
        if self.truth:
            tx, ty, th = self.truth
            off = math.degrees(math.atan2(math.sin(heading - th), math.cos(heading - th)))
            line += f" | error {math.hypot(x - tx, y - ty):.3f} m, {off:.0f} deg"
        self.get_logger().info(line)


def main():
    """Run the node until Ctrl+C."""
    rclpy.init()
    try:
        rclpy.spin(OdometryNode())
    except KeyboardInterrupt:
        pass
    except NotImplementedError:
        print("Finish the TODOs in ros/odom_math.py first (python3 ros/test_odometry.py).")


if __name__ == "__main__":
    main()
