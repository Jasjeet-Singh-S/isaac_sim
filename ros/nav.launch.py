"""Starts everything the car needs to drive itself: odometry, turning controller, localisation and Nav2.

Speed commands flow: Nav2 -> cmd_vel_nav -> velocity smoother -> cmd_vel_raw -> turning controller -> cmd_vel.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

PARAMS = "/ros/nav2.yaml"
# (package, executable and node name, topic remappings)
SERVERS = [
    ("nav2_map_server", "map_server", []),
    ("nav2_amcl", "amcl", []),
    ("nav2_planner", "planner_server", []),
    ("nav2_controller", "controller_server", [("cmd_vel", "cmd_vel_nav")]),
    ("nav2_behaviors", "behavior_server", [("cmd_vel", "cmd_vel_nav")]),
    ("nav2_velocity_smoother", "velocity_smoother", [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel_raw")]),
    ("nav2_bt_navigator", "bt_navigator", []),
]


def generate_launch_description():
    """List the nodes to start."""
    nodes = [ExecuteProcess(cmd=["python3", "-u", f"/ros/{script}"], output="screen")
             for script in ("odometry.py", "turn_control.py")]
    for package, name, remappings in SERVERS:
        extra = [{"yaml_filename": LaunchConfiguration("map")}] if name == "map_server" else []
        nodes.append(Node(package=package, executable=name, name=name, output="screen",
                          parameters=[PARAMS] + extra, remappings=remappings))
    # The lifecycle manager switches the Nav2 servers on, in this order.
    nodes.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager",
                      output="screen", parameters=[{"autostart": True, "node_names": [n for _, n, _ in SERVERS]}]))
    return LaunchDescription([DeclareLaunchArgument("map", default_value="/maps/myroom.yaml"),
                              SetParameter("use_sim_time", True)] + nodes)
