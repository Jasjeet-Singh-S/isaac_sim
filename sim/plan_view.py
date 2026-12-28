"""Draw top-down plans of the real room from sim/myroom.py: run `python3 sim/plan_view.py` (needs Pillow).

Left: everything seen from above. Right: only what crosses the lidar's height, which is what a map will show.
"""

import math
import os

from PIL import Image, ImageDraw, ImageFont

import myroom
import ugv02

SCALE, MARGIN, TITLE = 200, 60, 50  # pixels per metre, border, heading height
LABELS = {  # text: plan position in inches
    "almirah (doors)": (11, 100), "bed": (90, 115), "13 in table": (141.5, 139), "desk": (167, 10),
    "chair": (44, 18), "round\ntable": (76, 14), "chair ": (108, 18), "desk chair": (162, 46),
    "thick wall": (60, 156), "door": (168, 155), "door ": (9, 19), "curtain": (93, 6), "curtain ": (170, 100),
}


def corners(part):
    """Return a box part's four footprint corners in simulator metres."""
    cx, cy, _ = part.center
    c, s = math.cos(math.radians(part.yaw)), math.sin(math.radians(part.yaw))
    w, d = part.size[0] / 2, part.size[1] / 2
    return [(cx + c * x - s * y, cy + s * x + c * y) for x, y in ((-w, -d), (w, -d), (w, d), (-w, d))]


def panel(draw, left, parts, font):
    """Draw the parts, lowest first, into the panel starting at pixel column `left`."""
    west, _, _, north = myroom.bounds()

    def px(x, y):
        """Convert simulator metres to pixel coordinates in this panel."""
        return left + (x - west) * SCALE, TITLE + MARGIN + (north - y) * SCALE

    for part in sorted(parts, key=lambda p: p.center[2] + p.size[2] / 2):
        if part.name in ("floor", "ac") or part.name.startswith("upper_"):
            continue
        fill = tuple(int(255 * c ** (1 / 2.2)) for c in part.color)
        if part.round:
            (x0, y0), r = px(*part.center[:2]), part.size[0] / 2 * SCALE
            draw.ellipse((x0 - r, y0 - r, x0 + r, y0 + r), fill=fill, outline="black")
        else:
            draw.polygon([px(*p) for p in corners(part)], fill=fill, outline="black")
    return px


def main():
    """Draw both panels with labels, measurements and the car's start, and save the PNG."""
    west, east, south, north = myroom.bounds()
    width = int((east - west) * SCALE) + 2 * MARGIN
    height = int((north - south) * SCALE) + 2 * MARGIN + TITLE
    image = Image.new("RGB", (2 * width, height), "white")
    draw = ImageDraw.Draw(image)
    font, big = ImageFont.load_default(15), ImageFont.load_default(20)
    lidar = ugv02.LIDAR_POS[2]
    parts = myroom.parts()

    px = panel(draw, MARGIN, parts, font)
    for text, (x, y) in LABELS.items():
        draw.multiline_text(px(*myroom.to_world(x, y)), text.strip(), fill="black", font=font, anchor="mm",
                            align="center", stroke_width=3, stroke_fill="white")
    sx, sy = px(*myroom.to_world(*myroom.CAR_START))
    draw.polygon([(sx - 20, sy - 17), (sx + 26, sy), (sx - 20, sy + 17)], fill=(220, 40, 40))
    draw.text((sx, sy + 30), "car start", fill=(180, 0, 0), font=font, anchor="mm")

    sliced = [p for p in parts if p.center[2] - p.size[2] / 2 <= lidar <= p.center[2] + p.size[2] / 2]
    panel(draw, width + MARGIN, [p._replace(color=(0.02, 0.02, 0.02)) for p in sliced], font)

    draw.text((MARGIN, 20), "From above (upper cupboards hidden)", fill="black", font=big)
    draw.text((width + MARGIN, 20), f"Slice at lidar height, {lidar * 100:.0f} cm", fill="black", font=big)
    for left in (MARGIN, width + MARGIN):
        draw.text((left + (east - west) * SCALE / 2, TITLE + 30), f"{myroom.ROOM_W} in", fill="black",
                  font=font, anchor="mm")
        draw.text((left + (east - west) * SCALE + 30, TITLE + MARGIN + (north - south) * SCALE / 2),
                  f"{myroom.ROOM_H}\nin", fill="black", font=font, anchor="mm")

    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results", "myroom_plan.png")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    image.save(out)
    print(os.path.normpath(out))


if __name__ == "__main__":
    main()
