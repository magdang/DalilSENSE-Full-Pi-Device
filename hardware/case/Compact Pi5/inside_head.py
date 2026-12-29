"""
ALL-INSIDE sensor head for the compact Pi 5 case (2026-12-26): the event camera, the RGB camera and the
three thermal cameras all stand inside the case's outline (96.5 x 70.1 mm), so that a front cover could close it.

Layout, seen from the front as worn:
  * EVENT camera: top left, in its own column. Camera, wall and the GoPro-to-1/4" adapter below it take 66 of the
    70 mm. As in the 133 mm version the camera stands 5 mm further out, so the posts on its back pass over the plate.
  * THERMAL dome: top right, three MLX90640 at -20 / 0 / +20 deg, facets narrowed from 23.6 to 20.6 mm.
  * RGB camera: under the dome, connector edge UP (its ribbon drops into the case between dome and board).

Printed and assembled once (photos of 2026-12-28). Everything fitted but two things, changed since then:
  * MIDDLE THERMAL WINDOW: its flat floor was printed over air and came out as loose threads. It is now 2 mm thick and made of
    short bridges: two bars from side to side first, then the lens hole in steps (middle_window). Its back stays flat and
    where it was, because the thermal boards are screwed on from INSIDE, their lenses through the holes.
  * MUX: the hole in the back was 54.4 x 34.1 mm, the SparkFun board is 54.6 x 35.6. The board now lies in that hole, parts
    towards the front, put in from the back with its cables plugged. Gaps in the wall let the plugs of ports 0..3 (or 4..7)
    and of one "Main" socket stick out. Four screws, one in each corner. For the plugs the RGB camera sits RGB_DOWN lower
    than on the first print.
And one new part, asked for by Marco: the IMU (Adafruit 9-DOF, 1714) lies in the plate behind the event camera, parts to the
front, its pins to the back. Four screws.
Both boards lie deep enough for their screws' heads to stay inside the head: the frame ring covers most of the holes.

Print as it is: flat back on the bed, 0.2 mm layers, supports OFF (print_check.py).

Run: python inside_head.py --output-dir /tmp/compact-head      (needs: pip install manifold3d numpy pillow)
"""
import argparse
from contextlib import contextmanager
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import manifold3d as m3

import print_check
import thermal_head as th           # helpers only; its positions are replaced below

cc, ch, mh, pm = th.cc, th.ch, th.mh, th.pm
box, cyl, hexagon, total = cc.box, th.cyl, th.hexagon, th.total
T, HALF_W, HALF_D = mh.T, ch.HALF_W, ch.HALF_D

OUT_STL = "Compact Sensor Head INSIDE - print ready.stl"
TEST_STL = "Compact Sensor Head INSIDE fit test - print ready.stl"

# ----------------------------- PARAMETERS ------------------------------------
APOTHEM = 58.5                  # 20.6 mm facets: 1.0 mm of plastic each side of the 18.6 mm board pockets
FACET_TOP = 24.0
DOME_LEN = 39.1                 # end wall 2.5 + 0.8 + board 25.4 + 0.4 + plugs 7.5 + end wall 2.5
EVENT_EDGE = 0.5                # event camera's top below the plate's upper edge
RGB_DOWN = 3.5                  # the RGB camera's move since the first print: room for the mux's plugs
RIBBON_GAP = 3.5 + RGB_DOWN     # dome -> RGB board: the mux's plugs, then the camera's ribbon turns down here

MID_FLOOR = 2.0                 # middle thermal window: plastic in front of its board (was 1.2)
STEP = 0.4                      # height of each of the two steps under its lens hole (two layers)
THERMAL_CHECK_SHANK = 8.0       # modeled clearance envelope in mm; not a nominal screw length

# The mux in the hole: heights above the plate's back
MUX_AIR = 0.45                  # round the board, for printing tolerance
MUX_BACK = 2.6                  # its back above the frame ring: room for M3 screw heads (at most 2.4)
MUX_REST = MUX_BACK + th.MUX[2]             # the corners it rests against (4.2)
MUX_WALL = 1.2                  # what is left of the dome's upper wall beside the board
PLUG_GAP = (7.6, 11.2, 5.8)     # opening for one plug: width, height (its wires turn back over it), depth from the board's edge
MAIN_GAP = (7.6, 7.8, 5.9)      # the same for the "Main" plug, towards the event camera's column
MUX_SCREW_L = 6.0               # M3 x 6, self-tapping
MUX_BOSS = 3.6                  # height of the corner rests: higher ones would meet the thermal boards' longer screws

# The IMU, Adafruit 9-DOF (LSM303DLHC + L3GD20). Official board file: 38.10 x 22.86 mm, 2.5 mm holes at +-16.51 / +-8.89 in
# ears of 2.54 mm radius, ten pins on the line through two of the holes. Long side up/down, pins on the mux's side.
IMU = (38.10, 22.86, 1.6)
IMU_HOLES = (33.02, 17.78)
IMU_BODY = 27.94                # length of the board between the ears
IMU_AIR = 0.45
IMU_C = (-27.15, -13.1)         # its four holes lie between the four posts on the event camera's back
IMU_BACK = 2.2                  # room for M2.5 screw heads (at most 2.0)
IMU_REST = IMU_BACK + IMU[2]    # 3.8: the event camera's posts come down to 4.3 at the low end of its slot
IMU_BOSS = 2.6                  # plastic over the ears, for M2.5 x 6 self-tapping screws
POST_CLEAR = 0.3                # free space round the event camera's posts
IMU_PLUG = (10.2, 2.6, 14.0, 5.0)   # 4-pin jumper housing: length, width, height (at most, from the photos), its wires' bend behind it
IMU_PLUG_PIN = 1                # it leaves the first pin (VIN) free: 3Vo, GND, SCL, SDA (photos)
SKIN = 1.2                      # closed back plate between the rails and beams (which stay 2.4): no see-through openings
SLOT_Z, NOTCH_H, GUSSET, GUIDE = (22.4, 26.0), 13.0, (3.0, 24.0), (1.6, 9.0)     # as in the 133 mm version; the slot began
                                # at 22.0: its low end moved for the IMU's upper screws
# ------------------------------------------------------------------------------

ch.STEP_DEG, ch.APOTHEM, ch.AXIS_DROP, ch.PLATE_T = 20.0, APOTHEM, APOTHEM - FACET_TOP, T
HALF_OUT = max(abs(p[0]) for p in ch.fan_polygon(APOTHEM))
HALF_IN = max(abs(p[0]) for p in ch.fan_polygon(APOTHEM - ch.WALL))
ch.FAN_X = DOME_X = HALF_W - HALF_OUT
ch.FAN_LEN, ch.FAN_Y = DOME_LEN, (-HALF_D, -HALF_D + DOME_LEN)
DOME_Y = ch.FAN_Y

mh.GENX_X = -HALF_W + mh.WALL_W / 2
mh.WALL_FACE_Y = -HALF_D + EVENT_EDGE + mh.STACK_H + 0.4
mh.WALL_BACK_Y = WALL_BACK = mh.WALL_FACE_Y + mh.WALL_T
mh.SLOT_Z, mh.WALL_H, mh.NOTCH, mh.GUSSET, mh.GUIDE = SLOT_Z, SLOT_Z[1] + 7.0, (mh.NOTCH[0], NOTCH_H), GUSSET, GUIDE
mh.AI_X, mh.AI_CONN_UP = DOME_X, True
POST_Y = mh.WALL_FACE_Y - 0.4 - (mh.STACK_H - mh.BODY_W) - mh.BODY_W / 2                 # middle of the event camera's back posts
mh.AI_Y = DOME_Y[1] + RIBBON_GAP + ch.AI_BOARD[1] - ch.AI_LENS_FROM_TOP


MUX_X = (DOME_X - th.MUX[0] / 2, DOME_X + th.MUX[0] / 2)
MUX_Y = (-HALF_D + MUX_WALL + MUX_AIR, -HALF_D + MUX_WALL + MUX_AIR + th.MUX[1])
MUX_C = (DOME_X, sum(MUX_Y) / 2)
MUX_PLUGS = [DOME_X + (k - 1.5) * 10.16 for k in range(4)]                              # the four sockets of one long edge


def mux_screws():
    return [(MUX_C[0] + a * th.MUX_HOLES[0] / 2, MUX_C[1] + b * th.MUX_HOLES[1] / 2) for a in (-1, 1) for b in (-1, 1)]


def middle_window(head):
    """The middle camera's window again, for printing over air: every new piece is a bridge with both ends on plastic."""
    m = ch.APOTHEM - ch.AXIS_DROP + T                           # the facet's outer face
    c, back = ch.mlx_centre_y(), m - ch.WALL                    # board centre; the floor's back, where the board lies
    top = back + MID_FLOOR
    y0, y1 = DOME_Y[0] + ch.END_WALL, DOME_Y[1] - ch.END_WALL
    half = (ch.APOTHEM - ch.WALL) * np.tan(np.radians(ch.STEP_DEG / 2))
    r = ch.MLX_LENS_D / 2
    pw, pl = ch.MLX_PCB[0] / 2 + ch.MLX_CLEAR, ch.MLX_PCB[1] / 2 + ch.MLX_CLEAR
    head += box(DOME_X - pw, DOME_X + pw, c - pl, c + pl, back, top)                     # closes the old holes and slots
    head += box(DOME_X - 5.0, DOME_X + 5.0, c + pl - 2.0, y1 + 0.5, back, back + 2.0)    # and the recess over the plug
    head -= box(DOME_X - half, DOME_X + half, c - r, c + r, back - 0.01, back + STEP)    # 1: only two bars, side to side
    head -= box(DOME_X - r, DOME_X + r, c - r, c + r, back - 0.01, back + 2 * STEP)      # 2: a square, its sides on the bars
    head -= cyl(r, 10, DOME_X, c, back, 48)                                              # 3: the round hole
    for sx in (-1, 1):
        for sy in (-1, 1):                                      # screw holes: closed by the first layer, the screw goes through it
            head -= cyl(ch.MLX_PILOT_D / 2, 10, DOME_X + sx * ch.MLX_HOLES[0] / 2, c + sy * ch.MLX_HOLES[1] / 2, back + 0.2, 20)
    return head


def imu_shape(clear=0.0):
    """The IMU's outline (long side along y), larger by `clear`: (whole board, ears only)."""
    rect = lambda w, l: m3.CrossSection.square((w + 2 * clear, l + 2 * clear), True)
    ears = m3.CrossSection()
    for a in (-1, 1):
        for b in (-1, 1):
            x, y = a * IMU_HOLES[1] / 2, b * IMU_HOLES[0] / 2
            ears += m3.CrossSection.circle(2.54 + clear, 32).translate((x, y)) + m3.CrossSection.square((2 * (2.54 + clear), 3.0), True).translate((x, y - b * 1.5))
    return (rect(IMU[1], IMU_BODY) + ears).translate(IMU_C), ears.translate(IMU_C)


def imu_holes():
    return [(IMU_C[0] + a * IMU_HOLES[1] / 2, IMU_C[1] + b * IMU_HOLES[0] / 2) for a in (-1, 1) for b in (-1, 1)]


def imu_seat(head):
    """An opening for the IMU's body, and a pocket with a thick ceiling for each ear."""
    y0, y1 = IMU_C[1] - IMU[0] / 2 - IMU_AIR, IMU_C[1] + IMU[0] / 2 + IMU_AIR
    whole, ears = imu_shape(IMU_AIR)
    for x, y in imu_holes():
        up = y < IMU_C[1]
        head += box(x - 4.3, x + 4.3, max(y0 - 1.5, -HALF_D) if up else y - 3.4, y + 3.4 if up else y1 + 0.4, 0, IMU_REST + IMU_BOSS)
    body = m3.CrossSection.square((IMU[1] + 2 * IMU_AIR, IMU_BODY + 2 * IMU_AIR), True).translate(IMU_C)
    head -= body.extrude(1 + IMU_REST + IMU_BOSS + 0.01).translate([0, 0, -1])
    head -= whole.extrude(1 + IMU_REST).translate([0, 0, -1])
    for x, y in imu_holes():
        head -= cyl(ch.MLX_PILOT_D / 2, IMU_BOSS + 1, x, y, IMU_REST + 0.2)              # its first layer is closed, as a bridge
    d, _, c = mh.REAR_POST
    for x in (-1, 1):                                           # room for the event camera's posts, anywhere in its slot
        for y in (-1, 1):
            head -= cyl(d / 2 + POST_CLEAR, 20, mh.GENX_X + x * c / 2, POST_Y + y * c / 2, IMU_REST + 2 * print_check.LAYER)
    return head


def mux_seat(head):
    """The hole in the back for the mux, its four rests, and the gaps for the plugs."""
    x0, x1, y0, y1 = MUX_X[0] - MUX_AIR, MUX_X[1] + MUX_AIR, MUX_Y[0] - MUX_AIR, MUX_Y[1] + MUX_AIR
    z = MUX_REST + th.MUX_SOCKET_H + 0.4                        # above the unplugged sockets
    inner = DOME_Y[0] + ch.END_WALL
    head -= box(x0, x1, y0, y1, -1, z)
    slope = m3.CrossSection([[(y0, z - 0.01), (inner + 0.01, z - 0.01), (inner + 0.01, z + inner - y0)]]).extrude(x1 - x0)
    low = DOME_Y[1] - ch.END_WALL
    slope += m3.CrossSection([[(low - 0.01, z - 0.01), (y1, z - 0.01), (low - 0.01, z + y1 - low)]]).extrude(x1 - x0)
    head -= slope.transform([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]])                 # back to the full walls at 45 degrees
    for sx in (-1, 1):
        for sy in (-1, 1):                                      # rests: a triangle in each corner, a bridge from wall to wall
            cx, cy = (x1 if sx > 0 else x0), (y1 if sy > 0 else y0)
            leg, side = (8.4, 9.2) if sy > 0 else (9.4, 9.4)   # along the wall with the plug gaps; along the side wall
            wx, wy = cx + sx * 1.0, cy + sy * 0.6               # into both walls
            pts = [(wx, wy), (cx - sx * leg, wy), (cx - sx * leg, cy), (cx, cy - sy * side), (wx, cy - sy * side)]
            tri = m3.CrossSection([pts if sx * sy > 0 else pts[::-1]])
            head += tri.extrude(MUX_BOSS).translate([0, 0, MUX_REST])
    for x, y in mux_screws():
        head -= cyl(th.MUX_BOSS[1] / 2, MUX_BOSS + 0.5, x, y, MUX_REST + 0.2)          # its first layer is closed, as a bridge
    w, h, d = PLUG_GAP
    a, b, c, e = MUX_PLUGS                                      # the two in the middle share one gap
    for xa, xb in ((a, a), (b, c), (e, e)):
        head -= box(xa - w / 2, xb + w / 2, low - 0.5, MUX_Y[1] + d, -1, h)              # through the whole wall
    w, h, d = MAIN_GAP
    head -= box(MUX_X[0] - d, x0 + 0.5, MUX_C[1] - w / 2, MUX_C[1] + w / 2, -1, h)
    return head


def build():
    head = m3.Manifold.extrude(mh.skeleton_cs(), T) + mh.wall()
    head += m3.Manifold.extrude(cc.outline_cs().translate([-cc.CX, -cc.CZ]), SKIN)                 # closes every window
    d, h = mh.AI_STUD
    for x, y in mh.ai_holes():
        head += cyl(d / 2, T + h, x, y, 0) + cyl(th.RGB_BOSS[0] / 2, th.RGB_BOSS[1], x, y, 0, 40)
    rw, rh = mh.AI_RIB
    gw, gh = mh.GUIDE
    for s in (-1, 1):
        xe = mh.AI_X + s * (mh.AI_RAIL[0] + mh.AI_RAIL[1] / 2)
        head += box(min(xe, xe - s * rw), max(xe, xe - s * rw), DOME_Y[1] - 1.0, HALF_D - 1.0, T - 0.2, T + rh)
        xa = mh.GENX_X + s * (mh.BODY_W / 2 + mh.SIDE_GAP)
        head += box(min(xa, xa + s * gw), max(xa, xa + s * gw), -HALF_D + 1.0, mh.WALL_FACE_Y + 0.2, T - 0.2, T + gh)
    head += box(DOME_X - HALF_OUT - 2.0, HALF_W, DOME_Y[0], DOME_Y[1], 0, T)
    head -= ch.prism(ch.fan_polygon(APOTHEM - ch.WALL, inset=1.0), DOME_Y[0] + ch.END_WALL, DOME_Y[1] - ch.END_WALL, DOME_X)
    head += ch.thermal_fan()
    head -= box(DOME_X - HALF_IN + 1.0, DOME_X + HALF_IN - 1.0, DOME_Y[0] + ch.END_WALL, DOME_Y[1] - ch.END_WALL, -1, T + 1)   # open back
    yc = mh.ai_board_y()[1]                                         # the only two openings: one slot for each ribbon
    head -= box(mh.GENX_X - 10.0, mh.GENX_X + 10.0, WALL_BACK - 0.01, WALL_BACK + 4.0, -1, T + 1)
    head -= box(mh.AI_X - 9.5, mh.AI_X + 9.5, DOME_Y[1] + 0.2, yc + 0.3, -1, T + 1)
    for x, y in mh.ai_holes():
        head -= cyl(th.RGB_HOLE_D / 2, 20, x, y, -1) + hexagon(th.RGB_NUT[0], th.RGB_NUT[1] + 1.0, x, y, -1.0)
    head = mux_seat(imu_seat(middle_window(head)))
    for x, y in ch.screw_xy():
        head -= cyl(ch.SCREW_D / 2, T + 2, x, y, -1, 32) + cyl(3.4, 60, x, y, T, 32)       # hole, and room for the screw's head and the driver
    return head ^ box(-200, 200, -200, 200, 0, 200)


def fit_test(head=None):
    """The lowest 8 mm of the head round the mux and the IMU, with the two upper corner ears: the real boards go in, and two
    corner screws hold it on the real case, so that the frame's grip and the room behind the IMU's plug can be tried too."""
    if head is None:
        head = build()
    return head ^ box(-60, 60, -60, 12.5, 0, 8.0)


def parts():
    grey, dark, teal = (0.62, 0.63, 0.67), (0.12, 0.12, 0.13), (0.10, 0.36, 0.40)
    out = list(mh.placeholders())
    ai_top = T + mh.AI_STUD[1]
    ai_holes = total(cyl(1.1, 30, x, y, -5) for x, y in mh.ai_holes())
    out = [(n, s - ai_holes if n == "RGB camera" else s, c) for n, s, c in out]
    out.append(("RGB screws", total(cyl(1.9, 1.6, x, y, ai_top + 1.1) + cyl(1.0, 6.0, x, y, ai_top - 4.9) for x, y in mh.ai_holes()), grey))
    kd, kt, fd, length = th.ADAPTER
    for zs, name in zip((sum(SLOT_Z) / 2,) + SLOT_Z, ("adapter", "tool: adapter, slot's low end", "tool: adapter, slot's high end")):
        a = (cyl(kd / 2, kt, 0, 0, 0, 40) + cyl(fd / 2, length, 0, 0, 0, 40)).rotate([-90, 0, 0])
        out.append((name, a.translate([mh.GENX_X, WALL_BACK + 0.05, T + zs]), dark))
    for k, ang in enumerate(ch.facet_angles()):                 # as in the photos: the board behind the window, screwed from the front
        m, f = ch.facet_frame(ang).tolist(), -ch.WALL - 0.03
        floor = -ch.WALL + (MID_FLOOR if ang == 0 else ch.WALL - ch.MLX_POCKET_D)
        holes = [(a * 6.35, b * 10.16) for a in (-1, 1) for b in (-1, 1)]
        pcb = box(-8.89, 8.89, -12.7, 12.7, f - 1.6, f) - total(cyl(1.25, 9, x, y, -8) for x, y in holes)
        can = cyl(4.65, 11.25, 0, 0, f, 40) - cyl(3.2, 9, 0, 0, f + 6, 40)
        back = total(box(-3, 3, min(s * 7.9, s * 12.6), max(s * 7.9, s * 12.6), f - 4.6, f - 1.6) for s in (-1, 1)) + box(-2.6, 2.6, 12.7, 17.0, f - 4.4, f - 1.8)
        shanks = total(cyl(2.4, 1.6, x, y, floor + 0.03)
                       + cyl(0.84, THERMAL_CHECK_SHANK, x, y, floor - THERMAL_CHECK_SHANK) for x, y in holes)
        out += [(f"thermal {k + 1} board", pcb.transform(m), teal), (f"thermal {k + 1} lens", can.transform(m), (0.20, 0.75, 0.80)),
                (f"thermal {k + 1} plug", back.transform(m), dark), (f"thermal {k + 1} screws", shanks.transform(m), grey)]
    zb, zs = MUX_REST - th.MUX[2] - 0.03, MUX_REST - 0.03
    holes = [(MUX_C[0] + a * th.MUX_HOLES[0] / 2, MUX_C[1] + b * th.MUX_HOLES[1] / 2) for a in (-1, 1) for b in (-1, 1)]
    out.append(("mux", box(*MUX_X, *MUX_Y, zb, zs) - total(cyl(1.65, 6, x, y, -1) for x, y in holes), (0.85, 0.10, 0.13)))
    top = zs + th.MUX_SOCKET_H
    sockets = [box(x - 3, x + 3, e0, e0 + 4.7, zs, top) for x in MUX_PLUGS for e0 in (MUX_Y[0] + 0.4, MUX_Y[1] - 5.1)]
    sockets += [box(e0, e0 + 4.7, MUX_C[1] - 3, MUX_C[1] + 3, zs, top) for e0 in (MUX_X[0] + 0.4, MUX_X[1] - 5.1)]
    out.append(("mux sockets", total(sockets), dark))
    plugs = [box(x - 2.6, x + 2.6, MUX_Y[1], MUX_Y[1] + 4.3, zs + 0.2, zs + 2.8) for x in MUX_PLUGS]
    out.append(("mux plugs", total(plugs + [box(MUX_X[0] - 4.3, MUX_X[0], MUX_C[1] - 2.6, MUX_C[1] + 2.6, zs + 0.2, zs + 2.8)]), (0.92, 0.92, 0.90)))
    whole, _ = imu_shape()
    zi, (xi, yi) = IMU_REST - 0.03, IMU_C
    xp, (pl, pw, ph, pb) = xi + IMU_HOLES[1] / 2, IMU_PLUG
    out.append(("IMU", whole.extrude(IMU[2]).translate([0, 0, zi - IMU[2]]) - total(cyl(1.25, 9, x, y, -3) for x, y in imu_holes()), (0.10, 0.25, 0.75)))
    out.append(("IMU parts", box(xi - 10.0, xi + 10.0, yi - 13.0, yi + 13.0, zi, zi + 1.6) + box(xp - 1.2, xp + 1.2, yi - 12.7, yi + 12.7, zi, zi + 2.2), dark))
    out.append(("IMU pins", box(xp - 1.27, xp + 1.27, yi - 12.7, yi + 12.7, zi - IMU[2] - 2.54, zi - IMU[2]), dark))
    b0 = zi - IMU[2] - 2.54
    out.append(("IMU plug", box(xp - pw / 2, xp + pw / 2, yi - 12.7 + 2.54 * IMU_PLUG_PIN, yi - 12.7 + 2.54 * IMU_PLUG_PIN + pl, b0 - ph - pb, b0), (0.2, 0.2, 0.22)))
    out.append(("IMU screws", total(cyl(2.4, 2.0, x, y, zi - IMU[2] - 2.0) + cyl(0.84, 5.8, x, y, zi - IMU[2] - 0.01) for x, y in imu_holes()), grey))
    out.append(("mux screws", total(cyl(2.8, 2.4, x, y, zb - 2.4) + cyl(1.24, MUX_SCREW_L, x, y, zb - 0.01) for x, y in mux_screws()), grey))
    return out


PIERCED = {"thermal 2 screws": 2.0, "IMU screws": 2.0, "mux screws": 4.2}        # mm3: closed first layers that the screws go through
NOT_WITH_HAT = ("IMU plug",)                                                    # needs the depth that the AI HAT+ 2 would take


def check(head, body=None, frame=None):
    if body is None:
        body = cc.build_body()
    if frame is None:
        frame = cc.build_frame()
    stacks = {}
    original_hat = pm.WITH_AI_HAT
    try:
        for hat in (False, True):
            pm.WITH_AI_HAT = hat
            stacks[hat] = pm.union(pm.build_board())
    finally:
        pm.WITH_AI_HAT = original_hat
    assert head.status() == m3.Error.NoError and len(head.decompose()) == 1, "the head is not one piece"
    mounted = parts()
    solids = [("head", head)] + [(n, s) for n, s, _ in mounted]
    for name, s in solids:
        b = ch.in_body(s)
        for what, other in (("body", body), ("frame", frame), ("Pi", stacks[False]), ("Pi + HAT", stacks[True])):
            if what == "Pi + HAT" and name in NOT_WITH_HAT:
                continue
            assert (b ^ other).volume() < 0.05, f"{name} hits the {what}: {(b ^ other).volume():.2f} mm3"
        if name != "head":
            v = (s ^ head).volume()
            assert v < PIERCED.get(name, 0.05), f"{name} hits the head: {v:.2f} mm3"
    for name in NOT_WITH_HAT:
        v = (ch.in_body(dict(solids)[name]) ^ stacks[True]).volume()
        print(f"{name}: {'hits' if v >= 0.05 else 'clears'} the AI HAT+ 2 ({v:.2f} mm3 overlap)")
    ways = [box(x - 2.6, x + 2.6, -2.0, MUX_Y[1] + 5.5, MUX_REST + 3.2, PLUG_GAP[1] - 0.3) for x in MUX_PLUGS]     # over the plugs, into the dome
    ways += [box(x - 2.6, x + 2.6, MUX_Y[1] + 0.1, MUX_Y[1] + 5.5, MUX_BACK, PLUG_GAP[1] - 0.3) for x in MUX_PLUGS]
    ways.append(box(MUX_X[0] - 5.5, MUX_X[0] + 0.2, MUX_C[1] - 2.6, MUX_C[1] + 2.6, -0.5, MAIN_GAP[1] - 0.3))
    assert (total(ways) ^ head).volume() < 0.01, "something is in the way of the mux's cables"
    print("cables: a clear way from each of the mux's four plugs into the dome, and from its Main plug to the back")
    p = dict(solids)
    for what, names in (("mux", ("mux", "mux sockets", "mux plugs")), ("IMU", ("IMU", "IMU parts", "IMU pins", "IMU plug"))):
        board = total(p[n] for n in names)
        for d in np.arange(0.5, 32.0, 0.5):                     # straight out of the back, plugs on
            assert (board.translate([0, 0, -float(d)]) ^ head).volume() < 0.05, f"the {what} catches on the head {d} mm out"
        assert p[what + " screws"].bounding_box()[2] > 0.05, f"the {what}'s screw heads stick out of the head's back"
        print(f"{what}: goes in from the back with its plugs on; four screws, heads {p[what + ' screws'].bounding_box()[2]:.1f} mm inside the head's back")
    low = min(p[f"thermal {k} plug"].bounding_box()[2] for k in (1, 2, 3))
    print(f"room for the thermal cables between the mux's sockets and the thermal boards' plugs: {low - p['mux sockets'].bounding_box()[5]:.1f} mm")
    plug, free = ch.in_body(p["IMU plug"]), 0.0
    while free < 30 and (plug.translate([0, free + 0.5, 0]) ^ stacks[False]).volume() < 0.05:
        free += 0.5
    assert free >= 2.0, "the IMU's plug comes too close to the Pi"
    print(f"IMU plug: {free:.1f} mm free behind its wires, without the HAT")
    fixed = [(n, s) for n, s in solids[1:] if not n.startswith("tool")]
    for i, (n, s) in enumerate(fixed):
        for n2, s2 in fixed[i + 1:]:
            assert (s ^ s2).volume() < 0.05, f"{n} hits {n2}: {(s ^ s2).volume():.2f} mm3"
    for zs in SLOT_Z:
        for n, s, _ in mh.placeholders(thread_z=zs):
            if n.startswith("event"):
                assert (s ^ head).volume() < 0.05 and (ch.in_body(s) ^ frame).volume() < 0.05, f"{n} hits the head or frame at thread {zs}"
                for what in ("mux", "mux plugs", "mux screws", "IMU", "IMU parts", "IMU screws"):
                    assert (s ^ p[what]).volume() < 0.05, f"{n} hits the {what} at thread {zs}"
    print(f"fit checks passed for {len(solids)} modeled solids with the body, frame and bare Pi")
    print(f"thermal screw clearance: {THERMAL_CHECK_SHANK:g} mm modeled shanks; 14 mm nominal screws have not been verified")
    hx, hy = zip(*mh.ai_holes())
    assert np.allclose((max(hx) - min(hx), max(hy) - min(hy)), (21.0, 12.5)), "RGB hole spacing changed"
    assert np.allclose(sorted(th.current_head().ch.screw_xy()), sorted(ch.screw_xy())), "corner holes moved"
    print(f"specs kept: thermal cameras {ch.STEP_DEG:.0f} deg apart, RGB holes 21 x 12.5 mm and {th.RGB_HOLE_D} mm wide with M2 nut pockets, "
          f"corner holes {ch.SCREW_D} mm at the same 4 points, event slot {mh.SLOT_W} mm; head {head.volume() / 1000:.1f} cm3")

    bb = np.asarray(total(s for n, s in solids[1:] if "ribbon" not in n).bounding_box())
    print(f"sensors and adapter: x {bb[0]:.1f}..{bb[3]:.1f} (plate +-{HALF_W:.1f}), y {bb[1]:.1f}..{bb[4]:.1f} (plate +-{HALF_D:.1f}), {bb[5]:.1f} mm out")
    assert bb[0] > -HALF_W - 0.01 and bb[3] < HALF_W + 0.01 and bb[1] > -HALF_D - 0.01 and bb[4] < HALF_D + 0.01, "something is outside the outline"
    for x, y in ch.screw_xy():
        near = min((np.hypot(max(b[0] - x, 0, x - b[3]), max(b[1] - y, 0, y - b[4])), n)
                   for n, s in solids[1:] for b in [np.asarray(s.bounding_box())] if b[5] > T + 1 and not n.startswith("tool"))
        print(f"  corner screw at ({x:.1f}, {y:.1f}): nearest sensor {near[0]:.1f} mm away ({near[1]})")
    lens = mh.lens_points()
    d = lens["AI Camera"] - lens["GenX320"]
    print(f"event lens to RGB lens: {abs(d[0]):.1f} mm sideways, {abs(d[1]):.1f} mm up/down")
    for dist in (0.5, 1.0, 2.0, 5.0):
        print(f"thermal cameras see {100 * th.coverage(dist):.1f} % of the RGB picture at {dist:g} m")
    ok = True
    for name, (ang, what, need) in th.free_views([s for s in solids if not s[0].startswith("tool")]).items():
        print(f"  {name:13s} free to {ang:4.0f} deg ({what}), needs {need:.0f}{'' if ang > need else '   <-- BLOCKED'}")
        ok &= ang > need
    return ok


def checked_fit_test(head, body, frame):
    if not check(head, body, frame):
        raise ValueError("a camera view is blocked")
    print_check.check(head)
    test = fit_test(head)
    assert test.status() == m3.Error.NoError and len(test.decompose()) == 1, "the fit test is not one piece"
    assert (ch.in_body(test) ^ (body + frame)).volume() < 0.05, "the fit test does not sit on the case"
    print_check.check(test)
    return test


def output_directory(description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--output-dir", required=True, type=Path, help="new output directory outside the repository")
    output = parser.parse_args().output_dir.resolve()
    if output.is_relative_to(cc.HERE.parents[2]):
        parser.error("--output-dir must be outside the repository")
    if output.exists():
        parser.error("--output-dir must not already exist")
    if not __debug__:
        parser.error("run with Python assertions enabled")
    return output


@contextmanager
def stage_exports(output):
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".compact-", dir=output.parent) as temporary:
        stage = Path(temporary) / "exports"
        stage.mkdir()
        yield stage
        stage.rename(output)
    print(f"Published exports to {output}")


def save_head(head, test, output):
    th.save(head, output / OUT_STL, b"Compact Pi5 all-inside head print ready")
    th.save(test, output / TEST_STL, b"Compact Pi5 all-inside head fit test print ready")


def render_head(head, test, body, frame, OUT):
    from render_compact import BODY_RGB, FRAME_RGB, WORN, hp, render, worn

    OUT.mkdir()
    W = lambda s: ch.in_body(s).transform(WORN)
    case = [(body.transform(WORN), BODY_RGB), (frame.transform(WORN), FRAME_RGB)]
    front = [(W(head), (0.93, 0.52, 0.13))] + [(W(s), c) for n, s, c in parts() if not n.startswith("tool")]
    lens = {k: worn(hp(*v)) for k, v in mh.lens_points().items()}
    labels = [("RGB camera", lens["AI Camera"], (60, 90)), ("event camera", lens["GenX320"], (-260, -150)),
              ("3 thermal cameras, 20 degrees apart", worn(hp(DOME_X, sum(DOME_Y) / 2, T + FACET_TOP + 11)), (40, -190))]
    render(case + front, 62, 14, OUT / "i1_inside_as_worn.png", "All-inside head, as worn: nothing reaches past the case's outline", labels=labels)
    render(case + front, 90, 0, OUT / "i2_inside_front.png", "All-inside head, from the front", labels=labels)
    behind = [(W(head), (0.93, 0.52, 0.13))] + [(W(s), c) for n, s, c in parts() if not n.startswith("tool")]
    render(behind, 250, 12, OUT / "i3_boards_behind.png", "From behind, case and frame taken off: the mux and the IMU lie in the head",
           labels=[("mux, in the hole", worn(hp(*MUX_C, 0)), (150, -190)), ("IMU, pins to the back", worn(hp(*IMU_C, 0)), (40, 330)),
                   ("4 screws each, heads inside the head", worn(hp(*mux_screws()[1], 0)), (60, 190))])
    render([(W(head), (0.93, 0.52, 0.13))], 250, 12, OUT / "i4_head_behind.png", "The head to print, from behind")
    render([(W(head), (0.93, 0.52, 0.13))], 62, 14, OUT / "i5_head_front.png", "The head to print, from the front")
    boards = [(W(s), c) for n, s, c in parts() if n.startswith(("mux", "IMU"))]
    render([(W(test), (0.93, 0.52, 0.13))] + boards, 250, 20, OUT / "i7_fit_test.png", "Fit test, from behind, with the IMU (blue) and the mux (red) in it")
    render(case + [(W(test), (0.93, 0.52, 0.13))] + boards, 62, 20, OUT / "i8_fit_test_on_case.png", "Fit test on the case, held by the two upper corner screws")
    y = ch.mlx_centre_y()
    cut = (head ^ box(DOME_X - HALF_OUT, 60, y, DOME_Y[1] - 1.0, 14.0, 60)).rotate([90, 0, 0])
    render([(cut, (0.93, 0.52, 0.13))], 270, 25, OUT / "i6_middle_window.png", "Cut through the lens holes, as printed: the middle window starts with bars from side to side, then steps to the round hole")


if __name__ == "__main__":
    output = output_directory("Rebuild the Compact Pi 5 INSIDE head and fit test")
    body, frame, head = cc.build_body(), cc.build_frame(), build()
    test = checked_fit_test(head, body, frame)
    with stage_exports(output) as stage:
        save_head(head, test, stage)
        render_head(head, test, body, frame, stage / "renders")
