"""The car: Waveshare UGV02 chassis plus Jetson, lidar, camera and low distance sensors.

Every dimension lives here; urdf() turns them into the robot description.
Metres, kilograms, radians. x forward, y left, z up. Heights are measured from the floor.
"""

import math

# Chassis (Waveshare drawing UGV02_PDF; track and wheelbase measured off it, a few mm accuracy)
WHEEL_RADIUS = 0.040
WHEEL_WIDTH = 0.042
TRACK = 0.175
WHEELBASE = 0.171
# Skid steering drags the wheels sideways, so the car turns slower than the geometry suggests. The drive
# controller uses this wider "effective" track instead. Tuned in the simulator: re-measure on the real car.
EFFECTIVE_TRACK = 0.43
BODY_LENGTH = 0.243
BODY_WIDTH = 0.120
BODY_BOTTOM = 0.025
DECK_TOP = 0.084
RAIL_TOP = 0.094
RAIL_SPACING = 0.203
RAIL_LENGTH = 0.214

# Masses: the chassis is about 2 kg with motors and wheels; the rest are estimates
WHEEL_MASS = 0.08
BODY_MASS = 1.52
BATTERY_MASS = 0.14
JETSON_MASS = 0.25
LIDAR_MASS = 0.11
CAMERA_MASS = 0.05
MOUNT_MASS = 0.05

# Motors: JGB37-520 (stall torque 5 kg.cm, 333 RPM no load)
MOTOR_TORQUE = 0.49  # N.m
MOTOR_SPEED = 333 * 2 * math.pi / 60  # rad/s

# Sensor layout: (x, y, height above floor, yaw)
JETSON_POS = (-0.060, 0.0, 0.112)
JETSON_SIZE = (0.100, 0.079, 0.035)
LIDAR_POS = (-0.060, 0.0, 0.190, 0.0)  # scan plane
CAMERA_POS = (0.118, 0.0, 0.120, 0.0)
# Low distance sensors, for things the lidar looks over. Modelled on a VL53L5CX: 8 x 8 zones over 45 degrees,
# so the lower rows look down at the floor ahead. Noise figures are guesses, not datasheet measurements.
TOF_ZONES = 8
TOF_FOV = math.radians(45)
TOF_RANGE = 0.8  # metres; only nearby readings are used
TOF_NOISE = (0.003, 0.01)  # metres, plus this fraction of the distance
TOF_POS = {
    "tof_left": (0.124, 0.045, 0.060, math.radians(35)),
    "tof_front": (0.124, 0.0, 0.060, 0.0),
    "tof_right": (0.124, -0.045, 0.060, -math.radians(35)),
}

DRIVEN_WHEELS = ["front_left_wheel_joint", "front_right_wheel_joint", "rear_left_wheel_joint", "rear_right_wheel_joint"]
PASSIVE_WHEELS = ["middle_left_wheel_joint", "middle_right_wheel_joint"]


def tof_rays():
    """Every zone of the three sensors as (start, direction), both (x, y, height above floor) in the car's frame."""
    step = TOF_FOV / TOF_ZONES
    angles = [-TOF_FOV / 2 + step * (i + 0.5) for i in range(TOF_ZONES)]
    return [((x, y, height), (math.cos(up) * math.cos(yaw + side), math.cos(up) * math.sin(yaw + side), math.sin(up)))
            for x, y, height, yaw in TOF_POS.values() for side in angles for up in angles]


def _inertial(mass, ixx, iyy, izz):
    """URDF <inertial> block from a mass and the three diagonal moments of inertia."""
    return (f'<inertial><mass value="{mass}"/>'
            f'<inertia ixx="{ixx:.3e}" iyy="{iyy:.3e}" izz="{izz:.3e}" ixy="0" ixz="0" iyz="0"/></inertial>')


def _box_inertial(mass, size):
    """URDF <inertial> block for a solid box of the given mass and (x, y, z) size."""
    x, y, z = size
    return _inertial(mass, mass * (y * y + z * z) / 12, mass * (x * x + z * z) / 12, mass * (x * x + y * y) / 12)


def _shape(geometry, xyz=(0, 0, 0), rpy=(0, 0, 0), color="dark"):
    """URDF visual and collision blocks sharing one geometry and pose."""
    origin = f'<origin xyz="{xyz[0]:.4f} {xyz[1]:.4f} {xyz[2]:.4f}" rpy="{rpy[0]:.4f} {rpy[1]:.4f} {rpy[2]:.4f}"/>'
    return (f'<visual>{origin}<geometry>{geometry}</geometry><material name="{color}"/></visual>'
            f'<collision>{origin}<geometry>{geometry}</geometry></collision>')


def _box(size):
    """URDF box geometry of the given (x, y, z) size."""
    return f'<box size="{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}"/>'


def _fixed(name, pos, mass, size, color):
    """A part rigidly attached to base_link; pos is (x, y, height above floor, yaw)."""
    x, y, height, yaw = pos
    return (f'<link name="{name}">{_box_inertial(mass, size)}{_shape(_box(size), color=color)}</link>'
            f'<joint name="{name}_joint" type="fixed"><parent link="base_link"/><child link="{name}"/>'
            f'<origin xyz="{x:.4f} {y:.4f} {height - WHEEL_RADIUS:.4f}" rpy="0 0 {yaw:.4f}"/></joint>')


def urdf():
    """Return the car as URDF text. base_link sits at axle height, in the middle of the car."""
    body_size = (BODY_LENGTH, BODY_WIDTH, DECK_TOP - BODY_BOTTOM)
    body = _shape(_box(body_size), (0, 0, (DECK_TOP + BODY_BOTTOM) / 2 - WHEEL_RADIUS))
    rail_size = (RAIL_LENGTH, 0.020, RAIL_TOP - DECK_TOP)
    for side in (1, -1):
        body += _shape(_box(rail_size), (0, side * RAIL_SPACING / 2, (RAIL_TOP + DECK_TOP) / 2 - WHEEL_RADIUS))

    parts = ['<material name="dark"><color rgba="0.05 0.05 0.05 1"/></material>',
             '<material name="green"><color rgba="0.1 0.5 0.1 1"/></material>',
             '<material name="blue"><color rgba="0.1 0.2 0.8 1"/></material>',
             f'<link name="base_link">{_box_inertial(BODY_MASS + BATTERY_MASS, body_size)}{body}</link>']

    r, w = WHEEL_RADIUS, WHEEL_WIDTH
    spin = WHEEL_MASS * r * r / 2
    across = WHEEL_MASS * (3 * r * r + w * w) / 12
    for end, x in (("front", WHEELBASE / 2), ("middle", 0.0), ("rear", -WHEELBASE / 2)):
        for side, y in (("left", TRACK / 2), ("right", -TRACK / 2)):
            name = f"{end}_{side}_wheel"
            wheel = _shape(f'<cylinder radius="{r}" length="{w}"/>', rpy=(math.pi / 2, 0, 0))
            parts.append(
                f'<link name="{name}">{_inertial(WHEEL_MASS, across, spin, across)}{wheel}</link>'
                f'<joint name="{name}_joint" type="continuous"><parent link="base_link"/><child link="{name}"/>'
                f'<origin xyz="{x:.4f} {y:.4f} 0" rpy="0 0 0"/><axis xyz="0 1 0"/>'
                f'<limit effort="{MOTOR_TORQUE}" velocity="{MOTOR_SPEED:.2f}"/></joint>')

    parts.append(_fixed("jetson", (*JETSON_POS, 0.0), JETSON_MASS, JETSON_SIZE, "green"))
    riser_bottom = JETSON_POS[2] + JETSON_SIZE[2] / 2
    lidar_height = 0.040
    riser_top = LIDAR_POS[2] - lidar_height / 2
    parts.append(_fixed("lidar_riser", (LIDAR_POS[0], 0.0, (riser_bottom + riser_top) / 2, 0.0), MOUNT_MASS,
                        (0.030, 0.030, riser_top - riser_bottom), "dark"))
    # The simulated lidar is placed on this link's origin, so keep the solid body just below the scan plane.
    x, y, height, yaw = LIDAR_POS
    parts.append(_fixed("lidar_body", (x, y, height - lidar_height / 2, yaw), LIDAR_MASS,
                        (0.055, 0.055, lidar_height - 0.006), "blue"))
    parts.append(_fixed("camera", CAMERA_POS, CAMERA_MASS, (0.012, 0.040, 0.030), "dark"))
    for name, pos in TOF_POS.items():
        parts.append(_fixed(name, pos, 0.005, (0.006, 0.022, 0.014), "blue"))

    return '<?xml version="1.0"?>\n<robot name="ugv02">\n' + "\n".join(parts) + "\n</robot>\n"
