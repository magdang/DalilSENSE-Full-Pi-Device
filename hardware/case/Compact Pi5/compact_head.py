"""
COMPACT sensor head (top layer) for the compact Pi 5 case: one plate on the middle frame.

Layout as worn (top to bottom):
  * EVENT + RGB side by side at the top. The Prophesee GenX320 module is held the way it is held
    now, by its own foot: a 1/4"-20 screw goes through a slot in an upright wall into the captive
    nut in the foot. The camera stands UPRIGHT on the wall. Its ribbon leaves the module's lower
    edge right at the foot, so the wall has a notch under the foot: the ribbon drops through it into
    the 8 mm gap behind the wall and from there through the plate. The screw head is in that gap too.
    The Raspberry Pi AI Camera sits on its pedestal beside it, looking the same way.
  * THERMAL: 3 x Adafruit MLX90640 on a 3-facet fan (straight out and +/-36 deg to the sides) at
    the bottom. The fan stands on a tongue of the plate that reaches ~13 mm past the body's lower
    edge: with the harness prongs on the port wall (the first print) that is beside the prongs, which
    reach 27 mm below the body, so the device did not get taller. With the prongs on the back wall
    (compact_case.PRONG_WALL = "back", 2026-12-13) the fan is the lowest part; it stays 34 mm in front
    of a cable plugged into the USB-C socket from below.

Sizes of the GenX320 module: Prophesee drawing "CCAM5_Pi_Assembly_S-Mount" in the product brief
"Raspberry Pi 5 GENX320 Starter Kit (M12)": front 30 x 30 mm, 37 mm tall with the foot, 24 mm deep
(rear to the foot's front), lens holder 10 mm beyond the housing, four M2.5 holes on 25 x 25 mm,
"1/4-20 UNC captive nut" in the foot, flex connector at the rear lower edge.

Head coordinates: plate underside on the frame at z = 0, sensors look along +z (away from the chest).
x = body X - CX (width), y = body Z - CZ: +y is the port wall = DOWN when worn, -y is up.
Print as is: plate on the bed, no supports.
"""
import math

import numpy as np
import manifold3d as m3

import compact_case as cc

box = cc.box
HALF_W, HALF_D = (cc.XO1 - cc.XO0) / 2, (cc.ZO1 - cc.ZO0) / 2

# ----------------------------- PARAMETERS ------------------------------------
PLATE_T = 3.0
SCREW_D = 3.4                   # M3 clearance; four ears outside the corners, same as the middle frame's

# thermal fan
N_THERMAL = 3
STEP_DEG = 36.0                 # facets at -36, 0, +36 deg from straight out
APOTHEM = 36.0                  # fan axis -> outer facet surface (facet width 23.4 mm)
AXIS_DROP = 12.0                # the fan axis lies this far BELOW the plate top: top facet 24 mm above the plate
WALL = 3.0
FAN_X = 0.0
FAN_LEN = 39.0                  # along y: end wall 2.5 + board 25.4 + room for the cable plugs 7.5 + end wall
END_WALL = 2.5

# Adafruit MLX90640 breakout (4407 / 4469). Official: board file + fab print give 17.78 x 25.40 mm, four
# 2.5 mm holes on 12.70 x 20.32 mm, sensor can (9.3 mm) at the exact centre, the two STEMMA QT sockets on
# the BACK, one at each short edge, opening outward. The 32-pixel (wide) field of view runs along the long
# side = up/down when worn; the narrow one (35 deg on the 55-deg sensor) left/right, one facet step (36 deg).
MLX_PCB = (17.78, 25.4, 1.6)    # across facet, along y, thickness
MLX_CLEAR = 0.4                 # pocket is 26.2 long: Adafruit lists 25.7-25.8 with the panel nubs
MLX_TOP_GAP = 0.8               # upper end wall -> pocket
MLX_CABLE_ROOM = 7.5            # below the board's lower edge, inside the fan: plug (4.3 mm) + wire bend
MLX_CABLE_SKIN = 1.5            # wall left outside that room (the plug sits behind the board's plane)
MLX_POCKET_D = 1.8
MLX_LENS_D = 12.0
MLX_LENS_OFFSET = (0.0, 0.0)    # official: centred
MLX_HOLES = (12.7, 20.32)       # official: 0.5" x 0.8"
MLX_PILOT_D = 2.2               # M2.5 self-tapping (board holes 2.5 mm)
MLX_CONN_SLOT = (9.0, 5.0)
FAN_WINDOW_MARGIN = 3.0         # wide: the sensor plug's wires come up into the fan here

# event camera (GenX320 starter-kit module, held by the 1/4"-20 nut in its foot)
GENX_X = -13.5                  # centre of the camera
GENX_STACK_H = 37.0             # official: foot face -> top of the module
GENX_BODY_W = 30.0              # official: 30 x 30 mm front
GENX_FOOT_W = 17.78             # official: the foot's centre block
GENX_DEPTH = 24.0               # official: rear of the module -> front of the foot
GENX_THREAD_BACK = 16.0         # read off the drawing (+-1): thread axis -> rear of the module
GENX_LENS_TIP = 14.0            # MEASURE: thread axis -> tip of the lens (holder 10 mm beyond the housing + the lens)
GENX_TOP_Y = -HALF_D + 0.8      # top of the module, just inside the plate's upper edge
GENX_FACE_Y = GENX_TOP_Y + GENX_STACK_H + 0.4      # the foot stands on this face of the wall
GENX_WALL_T = 6.0
GENX_CLEAR_W = 36.0             # free width between the two gussets (module 30)
GENX_GUSSET = (3.0, 12.0, 20.0) # thickness, length along the plate, height
GENX_SLOT_W = 6.8               # 1/4" = 6.35 mm + clearance
GENX_SLOT_Z = (20.0, 26.0)      # height of the thread above the plate (module's rear 4..10 mm off the plate)
GENX_WALL_H = GENX_SLOT_Z[1] + 8.0      # above the plate: the foot reaches 8 mm in front of the thread
GENX_WALL_CORNER = 5.0          # cut-off top corners (nothing sharp sticks out)
GENX_SEAT = (18.0, 2.0)         # recess for the screw head on the wall's back: width, depth (4 mm left under the head,
                                # so a 1/4"-20 screw with 8..10 mm of thread reaches 4..5.5 mm into the nut)
GENX_NOTCH = (23.0, 11.5)       # ribbon notch through the wall under the foot: width, height above the plate
GENX_GAP = 8.0                  # behind the wall: screw head + ribbon, then the thermal fan
GENX_RIB_DX = 15.5              # two ribs tie the wall to the fan across the gap, this far from the centre

FAN_Y = (GENX_FACE_Y + GENX_WALL_T + GENX_GAP, GENX_FACE_Y + GENX_WALL_T + GENX_GAP + FAN_LEN)
TONGUE_R = 3.0

# RGB camera pedestal (Raspberry Pi AI Camera)
# Raspberry Pi AI Camera. Official (product brief RP-008147, drawing p.4): board 25 x 23.862 mm, four 2.2 mm
# holes 2.0 mm from the sides and 2.0 / 14.5 mm from the edge OPPOSITE the connector, lens centre 12.5 mm
# from the side and 14.4 mm from that edge, connector on the rear face at the other (lower) edge.
AI_X = 24.5
AI_Y = GENX_FACE_Y - (GENX_STACK_H - GENX_BODY_W) - GENX_BODY_W / 2     # LENS centre, level with the GenX320 lens
AI_HEIGHT = 16.0                # pedestal top above the plate
AI_STANDOFF = 2.0               # four studs on the pedestal: room for the parts on the board's rear face
AI_BOARD = (25.0, 23.862)
AI_LENS_FROM_TOP = 14.4
AI_HOLE_ROWS = (2.0, 14.5)      # from the board's upper edge
AI_HOLE_DX = 21.0               # 25 - 2 x 2.0
AI_PILOT_D = 1.7                # M2 self-tapping (board holes 2.2 mm)
AI_CONN_H = 6.5                 # the lowest part of the rear face is the connector (5.71 mm): no pedestal there
AI_RIBBON_SLOT = (18.0, 3.0)    # under the board's lower edge, where the cable leaves the camera

# openings in the plate: less plastic, and warm air from the AI HAT can leave (its brief asks for an
# uncovered case)
VENT_OPENING = (27.0, 20.0)     # below the RGB camera: width, length (takes in its ribbon slot)
# ------------------------------------------------------------------------------


def screw_xy():
    return [(x - cc.CX, z - cc.CZ) for x, z in cc.ear_xz()]


def fan_polygon(apothem, inset=0.0):
    """Cross-section in (u = x, v = height above the plate top): three facets, then straight down."""
    rc = apothem / math.cos(math.radians(STEP_DEG / 2))
    half = N_THERMAL * STEP_DEG / 2
    arc = [(rc * math.sin(math.radians(a)), rc * math.cos(math.radians(a)) - AXIS_DROP)
           for a in np.arange(half, -half - 0.1, -STEP_DEG)]            # right to left
    pts = [(arc[0][0], -1.0 - inset)] + arc + [(arc[-1][0], -1.0 - inset)]
    area = 0.5 * sum(p[0] * q[1] - q[0] * p[1] for p, q in zip(pts, pts[1:] + pts[:1]))
    return pts if area > 0 else pts[::-1]       # counter-clockwise, or the cross-section comes out empty


def prism(poly, y0, y1, x0=0.0):
    """Extrude a (u, v) polygon along y from y0 to y1 (proper rotation)."""
    solid = m3.CrossSection([poly]).extrude(y1 - y0)
    return solid.transform([[1, 0, 0, x0], [0, 0, -1, y1], [0, 1, 0, PLATE_T]])


def mlx_centre_y():
    return FAN_Y[0] + END_WALL + MLX_TOP_GAP + MLX_CLEAR + MLX_PCB[1] / 2


def facet_frame(theta_deg):
    th = math.radians(theta_deg)
    n = np.array([math.sin(th), 0.0, math.cos(th)])
    t = np.array([math.cos(th), 0.0, -math.sin(th)])
    y = np.array([0.0, 1.0, 0.0])
    c = np.array([FAN_X, mlx_centre_y(), PLATE_T - AXIS_DROP]) + APOTHEM * n
    return np.column_stack([t, y, n, c])


def facet_angles():
    return [-STEP_DEG * (N_THERMAL - 1) / 2 + k * STEP_DEG for k in range(N_THERMAL)]


def thermal_fan():
    outer = prism(fan_polygon(APOTHEM), FAN_Y[0], FAN_Y[1], FAN_X)
    inner = prism(fan_polygon(APOTHEM - WALL, inset=1.0), FAN_Y[0] + END_WALL, FAN_Y[1] - END_WALL, FAN_X)
    fan = (outer - inner) ^ box(-200, 200, -200, 200, PLATE_T - 0.5, 200)
    pw, pl, _ = MLX_PCB
    for th in facet_angles():
        cut = [box(-pw / 2 - MLX_CLEAR, pw / 2 + MLX_CLEAR, -pl / 2 - MLX_CLEAR, pl / 2 + MLX_CLEAR, -MLX_POCKET_D, 1.0)]
        oa, ob = MLX_LENS_OFFSET
        cut.append(m3.Manifold.cylinder(WALL + 2.0, MLX_LENS_D / 2, MLX_LENS_D / 2, 40).translate([oa, ob, -WALL - 1.0]))
        ha, hb = MLX_HOLES
        for sa in (-1, 1):
            for sb in (-1, 1):
                cut.append(m3.Manifold.cylinder(WALL + 2.0, MLX_PILOT_D / 2, MLX_PILOT_D / 2, 20)
                           .translate([sa * ha / 2, sb * hb / 2, -WALL - 1.0]))
        ca, cb = MLX_CONN_SLOT
        for sb in (-1, 1):
            b_end = sb * (pl / 2 - 0.8)
            cut.append(box(-ca / 2, ca / 2, min(b_end, b_end - sb * cb), max(b_end, b_end - sb * cb), -WALL - 1.0, 1.0))
        # the cable plugs into the LOWER socket from below: thin the wall there, from the inside
        cut.append(box(-ca / 2, ca / 2, pl / 2 - 1.0, pl / 2 + MLX_CLEAR + MLX_CABLE_ROOM, -WALL - 1.0, -MLX_CABLE_SKIN))
        m = facet_frame(th).tolist()
        for c in cut:
            fan -= c.transform(m)
    return fan


def fan_window():
    x_in = fan_polygon(APOTHEM - WALL)[0][0]
    w = abs(x_in) - FAN_WINDOW_MARGIN
    fy0, fy1 = frame_window()[2:]
    y0 = max(FAN_Y[0] + END_WALL + 1.0, fy0 + 1.0)
    y1 = min(FAN_Y[1] - END_WALL - 1.0, fy1 - 0.4)
    return box(FAN_X - w, FAN_X + w, y0, y1, -1.0, PLATE_T + 1.0)


def genx_span():
    gt = GENX_GUSSET[0]
    return GENX_X - GENX_CLEAR_W / 2 - gt, GENX_X + GENX_CLEAR_W / 2 + gt


def genx_mount():
    gt, gl, gh = GENX_GUSSET
    x0, x1 = genx_span()
    yf, yb = GENX_FACE_Y, GENX_FACE_Y + GENX_WALL_T
    c, top = GENX_WALL_CORNER, PLATE_T + GENX_WALL_H
    mount = m3.Manifold.batch_hull([box(x0, x1, yf, yb, PLATE_T - 0.5, top - c),
                                    box(x0 + c, x1 - c, yf, yb, top - c, top)])
    tri = m3.CrossSection([[(0, 0), (gl, 0), (0, gh)]]).extrude(gt)          # (along -y, up, thickness)
    for x_hi in (x0 + gt, x1):
        mount += tri.transform([[0, 0, -1, x_hi], [-1, 0, 0, yf + 0.2], [0, 1, 0, PLATE_T - 0.5]])
    # ribs across the gap, wall -> fan (as high as the fan is there), clear of the screw head and the ribbon
    fan = thermal_fan()
    for sx in (-1, 1):
        xr = GENX_X + sx * GENX_RIB_DX
        probe = box(min(xr, xr + sx * gt), max(xr, xr + sx * gt), FAN_Y[0] + 0.2, FAN_Y[0] + 1.0, PLATE_T, 200) ^ fan
        h = np.asarray(probe.bounding_box())[5] - PLATE_T - 1.0
        mount += box(min(xr, xr + sx * gt), max(xr, xr + sx * gt), yb - 0.2, FAN_Y[0] + 0.5, PLATE_T - 0.5,
                     PLATE_T + min(h, GENX_WALL_H - c))
    z0, z1 = GENX_SLOT_Z
    r = GENX_SLOT_W / 2
    cut = box(GENX_X - r, GENX_X + r, yf - 1, yb + 1, PLATE_T + z0, PLATE_T + z1)
    for z in (z0, z1):
        cut += m3.Manifold.cylinder(GENX_WALL_T + 2, r, r, 32).rotate([90, 0, 0]).translate([GENX_X, yb + 1, PLATE_T + z])
    nw, nh = GENX_NOTCH
    cut += box(GENX_X - nw / 2, GENX_X + nw / 2, yf - 1, yb + 1, PLATE_T - 1, PLATE_T + nh)
    sw, sd = GENX_SEAT
    cut += box(GENX_X - sw / 2, GENX_X + sw / 2, yb - sd, yb + 1, PLATE_T + nh + 1.5, 200)
    return mount - cut


def tongue():
    """The plate carries on under the fan, past the body's lower edge."""
    x_out = abs(fan_polygon(APOTHEM)[0][0]) + 2.0
    cs = cc.rrect(FAN_X - x_out, FAN_X + x_out, HALF_D - 10.0, FAN_Y[1] + 0.5, TONGUE_R)
    return m3.Manifold.extrude(cs, PLATE_T)


def ai_board_y():
    """Upper and lower edge of the AI Camera board."""
    y0 = AI_Y - AI_LENS_FROM_TOP
    return y0, y0 + AI_BOARD[1]


def ai_holes():
    y0 = ai_board_y()[0]
    return [(AI_X + sx * AI_HOLE_DX / 2, y0 + r) for sx in (-1, 1) for r in AI_HOLE_ROWS]


def ai_ped_y():
    y0, y1 = ai_board_y()
    return y0 - 0.6, y1 - AI_CONN_H


def ai_mount():
    bw = AI_BOARD[0]
    y0, y1 = ai_ped_y()
    top = PLATE_T + AI_HEIGHT
    ped = box(AI_X - bw / 2 + 1, AI_X + bw / 2 - 1, y0, y1, PLATE_T - 0.5, top)
    ped -= box(AI_X - bw / 2 + 3.4, AI_X + bw / 2 - 3.4, y0 + 2.4, y1 - 2.4, PLATE_T, top - 3.0)    # hollow, solid top
    for x, y in ai_holes():                 # studs the board sits on, and plastic under them for the screws
        ped += m3.Manifold.cylinder(8 + AI_STANDOFF, 2.4, 2.4, 24).translate([x, y, top - 8])
    ped ^= box(AI_X - bw / 2 + 1, AI_X + bw / 2 - 1, y0, y1, 0, 200)
    for x, y in ai_holes():
        ped -= m3.Manifold.cylinder(12, AI_PILOT_D / 2, AI_PILOT_D / 2, 20).translate([x, y, top + AI_STANDOFF - 11])
    return ped


def cable_cuts():
    """Openings a cable goes through: under the fan, behind the event camera's wall, below the RGB camera."""
    cuts = fan_window()
    yb = GENX_FACE_Y + GENX_WALL_T
    nw = GENX_NOTCH[0]
    cuts += box(GENX_X - nw / 2, GENX_X + nw / 2, yb + 0.5, FAN_Y[0] - 0.5, -1, PLATE_T + 1)
    vw, vl = VENT_OPENING
    ay = ai_ped_y()[1] + 0.5
    cuts += box(AI_X - vw / 2, AI_X + vw / 2, ay, ay + vl, -1, PLATE_T + 1)
    return cuts


def plate_cuts():
    return cable_cuts()


def frame_window():
    """The frame ring's opening in head coordinates (x0, x1, y0, y1), without its cut corners."""
    return (cc.XI0 + cc.LEDGE - cc.CX, cc.XI1 - cc.LEDGE - cc.CX, cc.ZI0 + cc.LEDGE - cc.CZ, cc.ZI1 - cc.LEDGE - cc.CZ)


def check_cable_openings():
    """Every cable opening must lie over the frame's opening, or the cables cannot reach the case."""
    win = m3.Manifold.extrude(cc.window_cs().translate([-cc.CX, -cc.CZ]), PLATE_T + 4).translate([0, 0, -2])
    blocked = (cable_cuts() - win).volume()
    assert blocked < 1e-6, f"a cable opening is covered by the frame ring ({blocked:.1f} mm3)"
    return blocked


def build():
    check_cable_openings()
    plate = m3.Manifold.extrude((cc.outline_cs() + cc.ears_cs()).translate([-cc.CX, -cc.CZ]), PLATE_T)
    head = plate + tongue() + thermal_fan() + genx_mount() + ai_mount()
    head -= plate_cuts()
    for x, y in screw_xy():
        head -= m3.Manifold.cylinder(PLATE_T + 2, SCREW_D / 2, SCREW_D / 2, 24).translate([x, y, -1])
    head = head ^ box(-200, 200, -200, 200, 0.0, 200)
    assert head.status() == m3.Error.NoError and len(head.decompose()) == 1
    return head


AI_LENS_UP = 11.9 - 2.75        # official: 11.9 mm overall depth, of which the connector is 2.75 behind the board
MLX_CAN_UP = 5.0                # the sensor's window above the facet (can 5.7 mm on the 110-deg, 11.25 on the 55-deg)
# half of the DIAGONAL field of view, official: MLX90640 55 x 35 / 110 x 75 deg, GenX320 kit lens 76 deg
# diagonal, AI Camera 78.3 deg diagonal
HALF_VIEW = {"thermal 55": 31.6, "thermal 110": 58.3, "GenX320": 38.0, "AI Camera": 39.2}


def lens_points():
    out = {}
    for k, th in enumerate(facet_angles()):
        p = facet_frame(th) @ np.array([MLX_LENS_OFFSET[0], MLX_LENS_OFFSET[1], MLX_CAN_UP, 1.0])
        out[f"thermal {k + 1} ({th:+.0f} deg)"] = p
    zc = PLATE_T + sum(GENX_SLOT_Z) / 2
    out["GenX320"] = np.array([GENX_X, GENX_TOP_Y + GENX_BODY_W / 2, zc + GENX_LENS_TIP])
    out["AI Camera"] = np.array([AI_X, AI_Y, PLATE_T + AI_HEIGHT + AI_STANDOFF + AI_LENS_UP])
    return out


def view_axes():
    """Sensor name -> (lens point, unit view direction)."""
    out = {}
    pts = lens_points()
    for k, th in enumerate(facet_angles()):
        name = f"thermal {k + 1} ({th:+.0f} deg)"
        out[name] = (pts[name], facet_frame(th)[:, 2])
    for name in ("GenX320", "AI Camera"):
        out[name] = (pts[name], np.array([0.0, 0.0, 1.0]))
    return out


def view_clearance(head):
    """For every sensor: the smallest angle off its view axis at which anything of the device (head, the two
    camera stand-ins) appears. The sensor sees freely if that is larger than half its field of view."""
    solids = {"head": head}
    for name, solid, _ in placeholders():
        solids[name] = solid
    cloud = {}
    for name, solid in solids.items():
        mesh = solid.refine_to_length(2.0).to_mesh()
        cloud[name] = np.asarray(mesh.vert_properties)[:, :3]
    own = {"GenX320": ("event camera", "event camera ribbon"), "AI Camera": ("RGB camera",)}
    out = {}
    for name, (p, n) in view_axes().items():
        best = (180.0, "")
        for other, pts in cloud.items():
            if other in own.get(name, ()):
                continue
            d = pts - p
            along = d @ n
            keep = along > 0.5
            if not keep.any():
                continue
            ang = np.degrees(np.arccos(np.clip(along[keep] / np.linalg.norm(d[keep], axis=1), -1, 1)))
            if ang.min() < best[0]:
                best = (float(ang.min()), other)
        out[name] = best
    return out


def placeholders(thread_z=None):
    """Stand-ins for the two cameras, for the pictures and the clearance check.
    GenX320: official outline (30 x 30 front, 37 with the foot, 24 deep); the lens tip is an estimate."""
    zc = PLATE_T + (sum(GENX_SLOT_Z) / 2 if thread_z is None else thread_z)
    yf, hw, zr = GENX_FACE_Y - 0.4, GENX_BODY_W / 2, zc - GENX_THREAD_BACK
    foot_h = GENX_STACK_H - GENX_BODY_W
    genx = box(GENX_X - GENX_FOOT_W / 2, GENX_X + GENX_FOOT_W / 2, yf - foot_h, yf, zr + 5, zr + GENX_DEPTH)   # foot
    genx += box(GENX_X - hw, GENX_X + hw, yf - GENX_STACK_H, yf, zr, zr + 3)                                    # board
    genx += box(GENX_X - hw, GENX_X + hw, yf - GENX_STACK_H, yf - foot_h, zr + 3, zr + 14)                     # housing
    genx += m3.Manifold.cylinder(zc + GENX_LENS_TIP - zr - 14, 9, 9, 40).translate([GENX_X, yf - foot_h - hw, zr + 14])
    ribbon = box(GENX_X - 8, GENX_X + 8, yf, yf + GENX_WALL_T + 3, zr - 1.5, zr)                                # leaves downward
    top = PLATE_T + AI_HEIGHT + AI_STANDOFF
    y0, y1 = ai_board_y()
    ai = box(AI_X - 12.5, AI_X + 12.5, y0, y1, top, top + 1.1)
    ai += box(AI_X - 6.4, AI_X + 6.4, y0 + 4.2, y1, top + 1.1, top + 6.0)                 # sensor block
    ai += m3.Manifold.cylinder(11.9 - 2.75 - 6.0, 2.9, 2.9, 30).translate([AI_X, AI_Y, top + 6.0])
    ai += box(AI_X - 9.8, AI_X + 9.8, y1 - 5.71, y1, top - 2.75, top)                     # connector, rear face
    return [("event camera", genx, (0.75, 0.20, 0.18)), ("event camera ribbon", ribbon, (0.95, 0.60, 0.15)),
            ("RGB camera", ai, (0.15, 0.50, 0.25))]


TO_BODY = [[1, 0, 0, cc.CX], [0, 0, -1, cc.RIM_Y - cc.DECK_T], [0, 1, 0, cc.CZ]]


def in_body(solid):
    """Head coords -> body coords, sitting on the compact middle frame."""
    return solid.transform(TO_BODY)
