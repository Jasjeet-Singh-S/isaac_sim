"""Starts everything the car needs to drive itself: odometry, turning controller, localisation and Nav2.

With slam:=True the saved map and AMCL are replaced by slam_toolbox, which builds the map while driving;
explore:=True also starts ros/roomcar/nodes/explore.py, which chooses the goals.
Speed commands flow: Nav2 -> cmd_vel_nav -> velocity smoother -> cmd_vel_raw -> turning controller -> cmd_vel.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

PARAMS = "/ros/config/nav2.yaml"
# (package, executable and node name, topic remappings)
LOCALIZATION = [("nav2_map_server", "map_server", []), ("nav2_amcl", "amcl", [])]  # only with a saved map
SERVERS = [
    ("nav2_planner", "planner_server", []),
    ("nav2_controller", "controller_server", [("cmd_vel", "cmd_vel_nav")]),
    ("nav2_behaviors", "behavior_server", [("cmd_vel", "cmd_vel_nav")]),
    ("nav2_velocity_smoother", "velocity_smoother", [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel_raw")]),
    ("nav2_bt_navigator", "bt_navigator", []),
]


def lifecycle_manager(name, servers, **kwargs):
    """A node that switches the given Nav2 servers on, in order."""
    return Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name=name, output="screen",
                parameters=[{"autostart": True, "node_names": [n for _, n, _ in servers]}], **kwargs)


def generate_launch_description():
    """List the nodes to start."""
    slam = LaunchConfiguration("slam")
    nodes = [ExecuteProcess(cmd=["python3", "-u", "-m", f"roomcar.nodes.{name}"], output="screen")
             for name in ("odometry", "turn_control", "low_obstacles")]
    nodes.append(ExecuteProcess(cmd=["python3", "-u", "-m", "roomcar.nodes.explore", LaunchConfiguration("name")],
                                output="screen", condition=IfCondition(LaunchConfiguration("explore")),
                                on_exit=Shutdown()))  # the explorer exits when there is nothing left to do
    nodes.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource("/opt/ros/jazzy/share/slam_toolbox/launch/online_async_launch.py"),
        launch_arguments={"slam_params_file": "/ros/config/slam.yaml", "use_sim_time": "true"}.items(),
        condition=IfCondition(slam)))
    for package, name, remappings in LOCALIZATION + SERVERS:
        kwargs = {"condition": UnlessCondition(slam)} if (package, name, remappings) in LOCALIZATION else {}
        extra = [{"yaml_filename": LaunchConfiguration("map")}] if name == "map_server" else []
        nodes.append(Node(package=package, executable=name, name=name, output="screen",
                          parameters=[PARAMS] + extra, remappings=remappings, **kwargs))
    nodes.append(lifecycle_manager("lifecycle_manager_localization", LOCALIZATION, condition=UnlessCondition(slam)))
    nodes.append(lifecycle_manager("lifecycle_manager", SERVERS))
    arguments = [DeclareLaunchArgument(n, default_value=v) for n, v in
                 (("map", "/maps/myroom.yaml"), ("slam", "False"), ("explore", "False"), ("name", "explored"))]
    return LaunchDescription(arguments + [SetParameter("use_sim_time", True)] + nodes)
