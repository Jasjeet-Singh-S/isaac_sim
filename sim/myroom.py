"""The real room, as a list of simple solids.

Plan positions are in inches, as measured: x from the left wall, y from the top wall of the hand-drawn map
(the curtained wall with the AC). Heights are in metres above the floor and are estimated from photos.
parts() converts everything to simulator coordinates: metres, origin at the room's centre, +x right and
+y up on the map. No Isaac Sim imports, so it can also be drawn on the host.
"""

import math
from typing import NamedTuple

INCH = 0.0254

# Measured
ROOM_W, ROOM_H = 182, 160
ALCOVE = 36  # left wall from the top corner to where the almirah starts
ALMIRAH_DEPTH = 22
THICK_WALL = 8
DOOR_W = 28
BED_W, BED_L = 70, 75
SIDE_TABLE = 13
ALMIRAH_TO_BED = 27
TABLE_TO_DOOR = 6
# The widths along the bed wall add up to 6 in less than ROOM_W. The slack falls between the bed and the side
# table (sketched as 10 in, 16 in here).
DESK_W, DESK_D = 30, 21
ROUND_D = 19
ARMCHAIR = 23  # square
TUB_W, TUB_D = 26, 23

# Movable furniture: centre (x, y) and heading in degrees, read off the sketch. Heading 0 faces down the map.
ARMCHAIR_LEFT = (44, 18, 20)
ARMCHAIR_RIGHT = (108, 18, -15)
ROUND_TABLE = (76, 14)
TUB_CHAIR = (162, 46, 180)

BED_UNDERSIDE = 0.05  # measured: height of the bed legs (m)

# Estimated heights (m)
CEILING = 3.0

CAR_START = (91, 60)  # open floor in the middle, facing right

# Colours (r, g, b)
CREAM = (0.80, 0.74, 0.62)
STONE = (0.52, 0.50, 0.46)
MARBLE = (0.62, 0.62, 0.61)
CURTAIN = (0.82, 0.81, 0.77)
WOOD = (0.30, 0.14, 0.05)
LIGHT_WOOD = (0.45, 0.28, 0.12)
DARK_WOOD = (0.06, 0.03, 0.02)
UPHOLSTERY = (0.72, 0.68, 0.58)
BEIGE = (0.50, 0.40, 0.28)
BEDCOVER = (0.55, 0.62, 0.56)
BLACK = (0.02, 0.02, 0.02)
WHITE = (0.85, 0.85, 0.85)
MIRROR = (0.45, 0.55, 0.60)


class Part(NamedTuple):
    """One solid: a box, or an upright cylinder if round, centred at `center` and turned `yaw` degrees."""

    name: str
    center: tuple
    size: tuple
    yaw: float
    color: tuple
    round: bool
    solid: bool  # has collision


def to_world(x, y):
    """Convert a plan position in inches to simulator (x, y) in metres."""
    return (x - ROOM_W / 2) * INCH, (ROOM_H / 2 - y) * INCH


def bounds():
    """Return the room's inner faces as (west, east, south, north) in simulator metres."""
    west, north = to_world(0, 0)
    east, south = to_world(ROOM_W, ROOM_H)
    return west, east, south, north


def _slab(name, x0, y0, x1, y1, z0, z1, color, solid=True):
    """An axis-aligned box given by its plan corners (inches) and its bottom and top heights (m)."""
    cx, cy = to_world((x0 + x1) / 2, (y0 + y1) / 2)
    size = ((x1 - x0) * INCH, (y1 - y0) * INCH, z1 - z0)
    return Part(name, (cx, cy, (z0 + z1) / 2), size, 0.0, color, False, solid)


def _local(name, at, offset, size, z0, z1, color, round_=False):
    """A solid placed at `offset` (inches, x right, y up) from a piece of furniture at `at` (x, y, heading)."""
    x, y, heading = at
    cx, cy = to_world(x, y)
    c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
    dx, dy = offset[0] * INCH, offset[1] * INCH
    center = (cx + c * dx - s * dy, cy + s * dx + c * dy, (z0 + z1) / 2)
    return Part(name, center, (size[0] * INCH, size[1] * INCH, z1 - z0), heading, color, round_, True)


def _legs(name, at, half_w, half_d, thick, top, color, round_=False):
    """Four legs at (+/-half_w, +/-half_d) inches from the furniture centre, from the floor up to `top` m."""
    return [_local(f"{name}_leg_{i}", at, (sx * half_w, sy * half_d), (thick, thick), 0.0, top, color, round_)
            for i, (sx, sy) in enumerate(((-1, -1), (1, -1), (-1, 1), (1, 1)))]


def _shell():
    """Floor, walls, the two doors, curtains and things hung on the walls."""
    w, h, t, door_x = ROOM_W, ROOM_H, 4, ROOM_W - DOOR_W
    face = h - THICK_WALL  # front of the thick wall behind the bed
    return [
        _slab("floor", 0, 0, w, h, -0.1, 0.0, MARBLE),
        # Outer walls sit outside the measured size, so the inside dimensions are exact.
        _slab("wall_top", -t, -t, w + t, 0, 0.0, CEILING, CREAM),
        _slab("wall_bottom", -t, h, w + t, h + t, 0.0, CEILING, CREAM),
        _slab("wall_left", -t, 0, 0, h, 0.0, CEILING, CREAM),
        _slab("wall_right", w, 0, w + t, h, 0.0, CEILING, STONE),
        _slab("wall_thick", ALMIRAH_DEPTH, face, door_x, h, 0.0, CEILING, CREAM),
        _slab("door_main", door_x + 0.5, h - 1, w - 0.5, h, 0.0, 2.1, WOOD),
        _slab("door_alcove", 0, 3, 1, ALCOVE - 2, 0.0, 2.1, WOOD),
        _slab("curtain_top", 60, 0, 126, 3, 0.02, 2.2, CURTAIN),
        _slab("curtain_right", w - 3, 55, w, 130, 0.02, 2.2, CURTAIN),
        _slab("mirror", 134, face - 1, 150, face, 0.8, 1.7, MIRROR),
        _slab("photo_frame", 72, face - 1, 112, face, 1.35, 1.9, BLACK),
        _slab("ac", 106, 0, 140, 8, 2.3, 2.6, WHITE),
    ]


def _almirah():
    """Built-in cupboards with their doors closed: four lower bays of two doors, and the upper cabinets."""
    d, h = ALMIRAH_DEPTH, ROOM_H
    parts = [_slab("almirah_body", 0, ALCOVE, d - 0.7, h, 0.0, 2.1, DARK_WOOD)]
    leaf = (h - ALCOVE) / 8
    for i in range(8):
        y0 = ALCOVE + i * leaf
        parts.append(_slab(f"almirah_door_{i}", d - 0.7, y0 + 0.2, d, y0 + leaf - 0.2, 0.05, 2.08, LIGHT_WOOD))
        knob = y0 + leaf - 2 if i % 2 == 0 else y0 + 2  # handles meet in the middle of each pair
        parts.append(_slab(f"almirah_handle_{i}", d, knob - 0.4, d + 0.6, knob + 0.4, 0.95, 1.1, BLACK))
    parts.append(_slab("upper_body", 0, 0, d - 0.7, h, 2.1, 2.95, LIGHT_WOOD))
    for i in range(5):
        y0 = i * h / 5
        parts.append(_slab(f"upper_door_{i}", d - 0.7, y0 + 1.5, d, y0 + h / 5 - 1.5, 2.2, 2.85, WHITE))
    return parts


def _bed():
    """Two single beds pushed together: a shared frame and mattress on eight legs, with headboard and cover."""
    x0, foot_to_head = ALMIRAH_DEPTH + ALMIRAH_TO_BED, ROOM_H - THICK_WALL
    x1 = x0 + BED_W
    y0 = foot_to_head - BED_L
    parts = [
        _slab("bed_frame", x0, y0, x1, foot_to_head, BED_UNDERSIDE, 0.34, DARK_WOOD),
        _slab("bed_mattress", x0 + 0.5, y0 + 0.5, x1 - 0.5, foot_to_head - 2, 0.34, 0.48, BEDCOVER),
        _slab("bed_headboard", x0, foot_to_head - 2, x1, foot_to_head, 0.34, 1.0, DARK_WOOD),
        _slab("bed_cover_foot", x0, y0 - 0.3, x1, y0, 0.22, 0.48, BEDCOVER),
    ]
    half, inset = BED_W / 2, 2
    columns = (x0 + inset, x0 + half - inset, x0 + half + inset, x1 - inset)
    for i, x in enumerate(columns):
        for j, y in enumerate((y0 + inset, foot_to_head - inset)):
            parts.append(_slab(f"bed_leg_{i}{j}", x - 1.25, y - 1.25, x + 1.25, y + 1.25, 0.0, BED_UNDERSIDE, DARK_WOOD))
    return parts


def _side_table():
    """Small carved table beside the bed: four short legs under a lattice-sided body."""
    x = ROOM_W - DOOR_W - TABLE_TO_DOOR - SIDE_TABLE / 2
    y = ROOM_H - THICK_WALL - SIDE_TABLE / 2 - 0.5
    at, half = (x, y, 0), SIDE_TABLE / 2 - 1
    return _legs("side_table", at, half, half, 1.6, 0.08, DARK_WOOD) + [
        _local("side_table_body", at, (0, 0), (SIDE_TABLE - 1, SIDE_TABLE - 1), 0.08, 0.38, DARK_WOOD),
        _local("side_table_top", at, (0, 0), (SIDE_TABLE, SIDE_TABLE), 0.38, 0.42, WOOD),
    ]


def _desk():
    """Computer desk in the top-right corner, with a drawer and the monitor."""
    at = (ROOM_W - DESK_W / 2, DESK_D / 2, 0)
    return _legs("desk", at, DESK_W / 2 - 1.5, DESK_D / 2 - 1.5, 1.8, 0.73, WOOD) + [
        _local("desk_top", at, (0, 0), (DESK_W, DESK_D), 0.73, 0.76, LIGHT_WOOD),
        _local("desk_drawer", at, (0, 0), (DESK_W - 5, DESK_D - 4), 0.62, 0.73, WOOD),
        _local("desk_monitor_stand", at, (-2, 4), (7, 5), 0.76, 0.86, BLACK),
        _local("desk_monitor", at, (-2, 4), (20, 1.5), 0.86, 1.16, BLACK),
    ]


def _round_table():
    """Round table with a cloth hanging over its edge."""
    at = (*ROUND_TABLE, 0)
    half = ROUND_D / 2 * 0.6
    return _legs("round_table", at, half, half, 1.4, 0.52, WOOD, round_=True) + [
        _local("round_table_cloth", at, (0, 0), (ROUND_D, ROUND_D), 0.30, 0.55, WHITE, round_=True),
    ]


def _armchair(name, at):
    """Wooden armchair with four legs, a cushioned seat, two arms and a tall back (at heading 0, back is up)."""
    half = ARMCHAIR / 2
    parts = _legs(name, at, half - 1.5, half - 1.5, 2.0, 0.34, WOOD) + [
        _local(f"{name}_seat", at, (0, 0), (ARMCHAIR - 1, ARMCHAIR - 1), 0.34, 0.46, UPHOLSTERY),
        _local(f"{name}_back", at, (0, half - 1.5), (ARMCHAIR - 4, 2.5), 0.46, 1.05, LIGHT_WOOD),
    ]
    for side, sx in (("left", -1), ("right", 1)):
        parts.append(_local(f"{name}_arm_{side}", at, (sx * (half - 1.25), -1), (2.5, ARMCHAIR - 4), 0.62, 0.67, WOOD))
        parts.append(_local(f"{name}_arm_post_{side}", at, (sx * (half - 1.5), -(half - 3)), (2, 2), 0.46, 0.62, WOOD))
    return parts


def _tub_chair():
    """Upholstered desk chair: four dark legs, a seat and a low wrap-around back."""
    at, hw, hd = TUB_CHAIR, TUB_W / 2, TUB_D / 2
    return _legs("tub_chair", at, hw - 3, hd - 2.5, 1.7, 0.28, DARK_WOOD) + [
        _local("tub_chair_seat", at, (0, 0), (TUB_W - 1, TUB_D - 1), 0.28, 0.45, BEIGE),
        _local("tub_chair_back", at, (0, hd - 2), (TUB_W, 4), 0.45, 0.80, BEIGE),
        _local("tub_chair_side_left", at, (-(hw - 2), 0), (4, TUB_D - 4), 0.45, 0.68, BEIGE),
        _local("tub_chair_side_right", at, (hw - 2, 0), (4, TUB_D - 4), 0.45, 0.68, BEIGE),
    ]


def parts():
    """Return every solid in the room."""
    return (_shell() + _almirah() + _bed() + _side_table() + _desk() + _round_table()
            + _armchair("armchair_left", ARMCHAIR_LEFT) + _armchair("armchair_right", ARMCHAIR_RIGHT)
            + _tub_chair())
