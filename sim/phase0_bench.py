"""Phase 0 feasibility test: 12x12 ft room, JetBot, 2D RTX lidar, one camera, ROS 2.

--scene picks the single room, a box house or NVIDIA's sample office.
Publishes /clock, /scan and /rgb, drives from /cmd_vel (stops when nothing is received;
spins in place instead with --spin) and prints FPS and real-time factor as "BENCH" lines.
"""

import argparse
import math
import time

from isaacsim import SimulationApp

parser = argparse.ArgumentParser()
parser.add_argument("--minutes", type=float, default=30.0)
parser.add_argument("--no-camera", action="store_true")
parser.add_argument("--spin", action="store_true", help="spin in place when idle (benchmark mode)")
parser.add_argument("--scene", choices=("room", "house", "office"), default="room")
args, _ = parser.parse_known_args()

app = SimulationApp({"headless": True, "renderer": "RealTimePathTracing"})

import isaacsim.core.experimental.utils.app as app_utils

app_utils.enable_extension("isaacsim.ros2.bridge")
app.update()

import omni.graph.core as og
import omni.timeline
import numpy as np
import omni.usd
import rclpy
import usdrt.Sdf
from geometry_msgs.msg import Twist
from std_msgs.msg import Empty
from isaacsim.core.experimental.objects import DomeLight
from isaacsim.core.experimental.utils import stage as stage_utils
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.robot.experimental.wheeled_robots.controllers import DifferentialController
from isaacsim.robot.experimental.wheeled_robots.robots import WheeledRobot
from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, UsdGeom, UsdPhysics

assets = get_assets_root_path()
if assets is None:
    raise RuntimeError("Could not reach the Isaac Sim asset server")

stage_utils.set_stage_up_axis("Z")
stage_utils.set_stage_units(meters_per_unit=1.0)
stage = omni.usd.get_context().get_stage()


def box(name, center, size):
    """Add a static collision box (metres)."""
    cube = UsdGeom.Cube.Define(stage, f"/World/Room/{name}")
    cube.CreateSizeAttr(1.0)
    api = UsdGeom.XformCommonAPI(cube)
    api.SetTranslate(Gf.Vec3d(*center))
    api.SetScale(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())


def wall(name, x0, y0, x1, y1):
    """Add a 1 m high wall between two points that share an x or a y."""
    box(name, ((x0 + x1) / 2, (y0 + y1) / 2, 0.5), (abs(x1 - x0) + 0.1, abs(y1 - y0) + 0.1, 1.0))


def build_room():
    side = 3.66  # 12 ft
    half = side / 2
    box("floor", (0, 0, -0.05), (side, side, 0.1))
    wall("wall_n", -half, half, half, half)
    wall("wall_s", -half, -half, half, -half)
    wall("wall_e", half, -half, half, half)
    wall("wall_w", -half, -half, -half, half)
    box("bed", (-0.9, 0.7, 0.25), (1.5, 1.9, 0.5))
    box("table", (1.3, -1.2, 0.35), (0.8, 0.5, 0.7))
    box("cupboard", (1.45, 1.1, 0.5), (0.5, 1.0, 1.0))
    return (0.3, -0.4), (-half, half, -half, half)


def build_house():
    """Made-up layout: 3 bedrooms, a corridor, then living and drawing rooms (each two bedrooms in area)."""
    west, east = -5.49, 5.49
    south, north = -5.48, 4.26
    top, bottom = 0.6, -0.6  # corridor walls
    door = 0.9
    box("floor", (0, (south + north) / 2, -0.05), (east - west, north - south, 0.1))
    wall("outer_n", west, north, east, north)
    wall("outer_s", west, south, east, south)
    wall("outer_w", west, south, west, north)
    wall("outer_e", east, south, east, north)

    def with_doors(name, y, centres):
        edges = [west] + [v for c in centres for v in (c - door / 2, c + door / 2)] + [east]
        for i in range(0, len(edges), 2):
            wall(f"{name}_{i // 2}", edges[i], y, edges[i + 1], y)

    with_doors("corridor_n", top, (-3.66, 0.0, 3.66))
    with_doors("corridor_s", bottom, (-2.75, 2.75))
    wall("bed_split_a", -1.83, top, -1.83, north)
    wall("bed_split_b", 1.83, top, 1.83, north)
    wall("living_drawing", 0.0, south, 0.0, bottom)
    for i, x in enumerate((-3.66, 0.0, 3.66)):
        box(f"bed_{i}", (x - 0.7, 3.2, 0.25), (1.5, 1.9, 0.5))
        box(f"cupboard_{i}", (x + 1.45, 3.3, 0.5), (0.5, 1.0, 1.0))
        box(f"desk_{i}", (x + 1.2, 1.1, 0.35), (0.9, 0.5, 0.7))
    for side, x in (("living", -2.75), ("drawing", 2.75)):
        box(f"{side}_sofa", (x, -5.0, 0.3), (2.2, 0.8, 0.6))
        box(f"{side}_table", (x, -3.5, 0.2), (1.0, 0.6, 0.4))
        box(f"{side}_cabinet", (x * 1.85, -2.5, 0.5), (0.5, 1.6, 1.0))
    return (0.0, 0.0), (west, east, south, north)


def build_office():
    """NVIDIA's sample office: detailed meshes and textures, as a heavy-scene load test."""
    stage_utils.add_reference_to_stage(assets + "/Isaac/Environments/Office/office.usd", "/World/Office")
    return (0.0, 0.0), None


(START_X, START_Y), BOUNDS = {"room": build_room, "house": build_house, "office": build_office}[args.scene]()
print(f"BENCH scene={args.scene}", flush=True)
DomeLight("/World/DomeLight").set_intensities(800)

robot = WheeledRobot(
    paths="/World/Jetbot",
    wheel_dof_names=["left_wheel_joint", "right_wheel_joint"],
    usd_path=assets + "/Isaac/Robots_Multiphysics/NVIDIA/Jetbot/jetbot.usda",
    positions=[START_X, START_Y, 0.05],
)
controller = DifferentialController(wheel_radius=0.03, wheel_base=0.1125)
app.update()

CHASSIS = "/World/Jetbot/chassis"
if not stage.GetPrimAtPath(CHASSIS).IsValid():
    found = [str(p.GetPath()) for p in stage.Traverse() if str(p.GetPath()).startswith("/World/Jetbot")]
    raise RuntimeError(f"No prim at {CHASSIS}. JetBot prims: {found}")

lidar = Lidar.create(path=f"{CHASSIS}/lidar", config="Example_Rotary_2D", tick_rate=10.0, translations=[[0.0, 0.0, 0.15]])
prim = stage.GetPrimAtPath(lidar.paths[0])
read = lambda name: prim.GetAttribute(f"omni:sensor:Core:{name}").Get()
# The example config ignores anything closer than 1 m; use roughly the RPLIDAR C1's range (up to 12 m).
prim.GetAttribute("omni:sensor:Core:nearRangeM").Set(0.10)  # 0.10: the JetBot body returns hits at ~0.085 m
prim.GetAttribute("omni:sensor:Core:farRangeM").Set(12.0)
# Defaults to 0.4 m, which appears to act as a second blind zone around the lidar.
prim.GetAttribute("omni:sensor:Core:minDistBetweenEchosM").Set(0.05)
rate = float(read("scanRateBaseHz"))
SimulationManager.setup_simulation(dt=1.0 / 60.0, device="cpu")
app.update()
sensor = LidarSensor(lidar, annotators=[])
sensor.attach_writer(
    "RtxLidarROS2PublishLaserScan",
    topicName="scan",
    frameId="base_scan",
    horizontalFov=360.0,
    horizontalResolution=360.0 * rate / int(read("patternFiringRateHz")),
    depthRange=[float(read("nearRangeM")), float(read("farRangeM"))],
    rotationRate=rate,
    azimuthRange=[-180.0, 180.0],
)

keys = og.Controller.Keys
og.Controller.edit(
    {"graph_path": "/ClockGraph", "evaluator_name": "execution"},
    {
        keys.CREATE_NODES: [
            ("Tick", "omni.graph.action.OnPlaybackTick"),
            ("Time", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
        ],
        keys.CONNECT: [
            ("Tick.outputs:tick", "Clock.inputs:execIn"),
            ("Time.outputs:simulationTime", "Clock.inputs:timeStamp"),
        ],
    },
)

if not args.no_camera:
    camera = UsdGeom.Camera.Define(stage, f"{CHASSIS}/camera")
    api = UsdGeom.XformCommonAPI(camera)
    api.SetTranslate(Gf.Vec3d(0.08, 0.0, 0.08))
    api.SetRotate((90, 0, -90), UsdGeom.XformCommonAPI.RotationOrderXYZ)  # look along +X
    camera.CreateFocalLengthAttr(14.0)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.02, 50.0))  # USD default near plane is 1 m: it clipped nearby walls
    graph, _, _, _ = og.Controller.edit(
        {
            "graph_path": "/CameraGraph",
            "evaluator_name": "push",
            "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
        },
        {
            keys.CREATE_NODES: [
                ("Tick", "omni.graph.action.OnTick"),
                ("Product", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                ("Rgb", "isaacsim.ros2.bridge.ROS2CameraHelper"),
            ],
            keys.CONNECT: [
                ("Tick.outputs:tick", "Product.inputs:execIn"),
                ("Product.outputs:execOut", "Rgb.inputs:execIn"),
                ("Product.outputs:renderProductPath", "Rgb.inputs:renderProductPath"),
            ],
            keys.SET_VALUES: [
                ("Product.inputs:cameraPrim", [usdrt.Sdf.Path(f"{CHASSIS}/camera")]),
                ("Product.inputs:width", 640),
                ("Product.inputs:height", 360),
                ("Rgb.inputs:frameId", "camera"),
                ("Rgb.inputs:topicName", "rgb"),
                ("Rgb.inputs:type", "rgb"),
            ],
        },
    )
    og.Controller.evaluate_sync(graph)

rclpy.init()
node = rclpy.create_node("phase0_drive")
IDLE = (0.0, 0.6) if args.spin else (0.0, 0.0)
command = {"v": 0.0, "w": 0.0, "at": 0.0}


def on_cmd(msg):
    command.update(v=msg.linear.x, w=msg.angular.z, at=time.monotonic())


node.create_subscription(Twist, "cmd_vel", on_cmd, 10)
START = ([[START_X, START_Y, 0.05]], [[1.0, 0.0, 0.0, 0.0]])
reset_requested = []
node.create_subscription(Empty, "reset", lambda _: reset_requested.append(True), 10)

app_utils.play()
app_utils.update_app(steps=120)  # warm-up, excluded from the figures
print("BENCH ready", flush=True)

timeline = omni.timeline.get_timeline_interface()
start = last_report = last_pose = time.monotonic()
last_sim = timeline.get_current_time()
frames, sim_elapsed = 0, 0.0
while app.is_running() and time.monotonic() - start < args.minutes * 60:
    rclpy.spin_once(node, timeout_sec=0.0)
    now = time.monotonic()
    live = now - command["at"] < 0.5
    v, w = (command["v"], command["w"]) if live else IDLE
    robot.apply_wheel_actions(controller.forward(np.array([v, w])))
    if reset_requested:
        reset_requested.clear()
        try:
            robot.set_world_poses(positions=START[0], orientations=START[1])
            print("BENCH reset robot to start", flush=True)
        except Exception as exc:  # keep the sim alive if the API differs
            print(f"BENCH reset failed: {exc!r}", flush=True)
    app.update()
    frames += 1
    sim_now = timeline.get_current_time()
    sim_elapsed += max(sim_now - last_sim, 0.0)  # ignore timeline wrap-around
    last_sim = sim_now
    if now - last_pose >= 1.0:
        last_pose = now
        pos, quat = (a.numpy()[0] for a in robot.get_world_poses())
        qw, qx, qy, qz = quat
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (qx * qx + qy * qy)))))
        outside = BOUNDS is not None and not (BOUNDS[0] <= pos[0] <= BOUNDS[1] and BOUNDS[2] <= pos[1] <= BOUNDS[3])
        print(f"POSE x={pos[0]:.2f} y={pos[1]:.2f} z={pos[2]:.2f} tilt={tilt:.0f}deg{' OUTSIDE_ROOM' if outside else ''}", flush=True)
    span = time.monotonic() - last_report
    if span >= 10.0:
        print(f"BENCH t={now - start:.0f}s fps={frames / span:.1f} rtf={sim_elapsed / span:.2f}", flush=True)
        last_report, frames, sim_elapsed = time.monotonic(), 0, 0.0

print("BENCH finished", flush=True)
node.destroy_node()
rclpy.shutdown()
app_utils.stop()
app.close()
