"""
Will it print without supports? Looks at a head layer by layer, as the printer builds it.

Plastic over air is fine if it lies on the edge of the layer below (up to EDGE), or if it is a BRIDGE: straight lines that end on
plastic at both sides and are at most SPAN long. Everything else hangs in the air and comes out as loose threads.

Checked against the first printed head (photo of 2026-12-28): it names the middle thermal window, which failed, and nothing else.
"""
import math

import numpy as np
from PIL import Image, ImageDraw

LAYER, PX = 0.2, 0.2            # layer height; size of a pixel, mm
EDGE = 0.7                      # the side windows lean 20 degrees = 0.55 mm per layer, and printed well
SPAN = 22.0                     # the event ribbon's notch is a 20 mm bridge, and printed well


def picture(cs, x0, y0, w, h, angle):
    """The cross-section as pixels, turned by `angle` degrees."""
    im, c, s = Image.new("1", (w, h)), math.cos(math.radians(angle)), math.sin(math.radians(angle))
    d = ImageDraw.Draw(im)
    polys = sorted(cs.to_polygons(), key=lambda p: -abs(np.dot(p[:, 0], np.roll(p[:, 1], 1)) - np.dot(p[:, 1], np.roll(p[:, 0], 1))))
    for p in polys:                                             # outlines counter-clockwise, holes clockwise; big ones first
        area = np.dot(p[:, 0], np.roll(p[:, 1], -1)) - np.dot(p[:, 1], np.roll(p[:, 0], -1))
        q = np.stack([p[:, 0] * c - p[:, 1] * s, p[:, 0] * s + p[:, 1] * c], 1)
        d.polygon([(float((a - x0) / PX), float((b - y0) / PX)) for a, b in q], fill=1 if area > 0 else 0)
    return np.asarray(im)


def bridged(air, held):
    """Pixels of `air` in rows that end on `held` (or one pixel beside it) at both sides and are short enough."""
    out = np.zeros_like(air)
    near = held.copy()
    near[:, 1:] |= held[:, :-1]
    near[:, :-1] |= held[:, 1:]
    for r in np.flatnonzero(air.any(1)):
        row = np.concatenate([[False], air[r], [False]])
        starts, ends = np.flatnonzero(row[1:] & ~row[:-1]), np.flatnonzero(~row[1:] & row[:-1])
        for a, b in zip(starts, ends):
            if a > 0 and b < air.shape[1] and near[r, a - 1] and near[r, b] and (b - a) * PX <= SPAN:
                out[r, a:b] = True
    out[1:] |= out[:-1].copy()                                  # a line beside a bridged line lies against it (one pixel)
    out[:-1] |= out[1:].copy()
    return out & air


def hanging(solid, min_area=5.0):
    """[(height, area in mm2, (x0, x1, y0, y1))] of plastic that is neither on the layer below nor a bridge."""
    b, found = solid.bounding_box(), []
    R = math.hypot(max(abs(b[0]), abs(b[3])), max(abs(b[1]), abs(b[4]))) + 2
    n = int(2 * R / PX)
    below = solid.slice(LAYER / 2)
    for i in range(1, int(b[5] / LAYER + 0.5)):
        z = (i + 0.5) * LAYER
        now = solid.slice(z)
        air = now - below.offset(EDGE)
        if air.area() >= min_area:
            best = None
            for part in air.decompose():
                if part.area() < min_area:
                    continue
                left = part.area()
                for angle in range(0, 180, 15):                  # the slicer picks the direction that holds best
                    a = picture(part.offset(EDGE) ^ (now - below), -R, -R, n, n, angle)
                    k = picture(now ^ below, -R, -R, n, n, angle)
                    left = min(left, float((a & ~bridged(a, k & ~a)).sum()) * PX * PX)
                if left >= min_area:
                    x0, y0, x1, y1 = part.bounds()
                    found.append((round(z - LAYER / 2, 1), round(left, 1), tuple(round(v, 1) for v in (x0, x1, y0, y1))))
        below = now
    return found


def check(solid):
    left = hanging(solid)
    assert not left, "hangs in the air: " + "; ".join(f"{a:.0f} mm2 at height {z}, x {b[0]}..{b[1]}, y {b[2]}..{b[3]}" for z, a, b in left)
    print(f"print check: no supports needed (every ceiling slopes or is a bridge of at most {SPAN:.0f} mm)")
