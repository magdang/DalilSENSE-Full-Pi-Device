"""
COMPACT case for the Raspberry Pi 5 + AI HAT+ 2 wearable (2026-12-11): BODY and MIDDLE FRAME.

Same three layers and the same logic as the Jetson-size case (Case Body Pi5), shrunk to the Pi:
  body          holds the Pi 5 + AI HAT+ 2 on four posts, harness prongs on the back wall (PRONG_WALL)
  middle frame  a ring that clips onto the body's rim (snap clips into windows in the walls)
  sensor head   a plate screwed onto the frame (compact_head.py)

What changed against "Case Body Pi5 v2" (115 x 100 mm outline)
  * The walls sit right around the board: outline about 97 x 70.5 mm (39 % less area).
    The board is in exactly the same place relative to the port wall and the +X wall, so the three
    openings and the harness prongs are the ones already simulated; only the -X wall (now right at
    the USB / Ethernet sockets) and the back wall (4.5 mm behind the HAT) moved in.
  * The rim is new (nothing is taken from the Jetson STL any more): a plain wall top, four snap-clip
    windows (two in the port wall, two in the back wall). The clips themselves are V3's.
  * The sensor head is screwed into four bosses that hang from the frame INSIDE the corners,
    so nothing sticks out of the outline (the old frame had four ears outside the corners).

Harness mount (2026-12-13): the device is worn HANGING from the harness hook, so the prongs moved from the
port wall to the back wall (PRONG_WALL = "back"). The port wall with the USB-C socket is then the bottom
and has nothing else on it: the wearer plugs the power-bank cable in from below. With the prongs on the
port wall (the body printed on 2026-12-11) the socket pointed up, right beside the hook.
The two prongs also turned by 90 degrees (PRONG_DIR = "chest"): they now point at the chest, so the hook comes
straight into them when the case is square to the chest plate, and the case can be tilted both ways from
there. With the prongs straight out of the wall, square was past the end of the hinge's travel (the hook's
body ran into the prongs about 40 degrees before it).

Coordinates: the case body's, see ../Case Body Pi5/pi5_model.py (every board dimension lives there).
Run build_compact.py to write the STL files and the fit report.
"""
import math
import os
import sys
from pathlib import Path

import numpy as np
import manifold3d as m3

TOP_ROOM = 36.0               # Pi PCB top -> rim (the Jetson-size body needs 40.8). What sets it here:
                              #   AI HAT's push pin, top at 28.1  -> under the frame ring (33.0)
                              #   sensor plug on the stacking pins, top at 32.6, its wires bend up to 38.6
                              #   -> they turn inside the frame ring's opening, under the head plate (39.0)
os.environ["PI5_TOP_ROOM"] = str(TOP_ROOM)      # read by pi5_model at import

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "Case Body Pi5"))
import build_case_body_pi5 as bp      # noqa: E402  (window / prong helpers; puts Case Body V3 on the path)
import pi5_model as pm                # noqa: E402

v3 = bp.v3
box = bp.box
assert abs(pm.TOP_ROOM - TOP_ROOM) < 1e-9, "import compact_case before pi5_model / build_case_body_pi5"

# ----------------------------- PARAMETERS ------------------------------------
RIM_Y = pm.RIM_Y
WALL = 2.6                    # -X wall and back wall
SD_WALL_T = 3.9               # +X wall: 2.2 mm groove for the microSD card / PCIe ribbon + 1.7 mm skin
USB_GAP = 0.6                 # USB socket faces (88.4 mm from the microSD edge) -> inner face of the -X wall
BACK_GAP = 4.5                # AI HAT's GPIO edge -> back wall (room for the sensor wires)

XI1 = pm.INNER_X_MAX                          # +X wall inner face (1 mm from the microSD edge), as before
XI0 = pm.X0 - 88.4 - USB_GAP                  # -X wall inner face
ZI1 = pm.PORT_WALL_IN_Z                       # port wall inner face, as before
ZI0 = pm.Z_EDGE - pm.HAT_D - BACK_GAP         # back wall inner face
XO0, XO1 = XI0 - WALL, XI1 + SD_WALL_T
ZO0, ZO1 = ZI0 - WALL, v3.PORT_WALL_OUT_Z     # port wall 4.3 mm, as before
R_OUT, R_IN = 6.0, 1.5
CX, CZ = (XO0 + XO1) / 2, (ZO0 + ZO1) / 2     # centre of the outline
FLOOR_IN_Y, FLOOR_OUT_Y = bp.FLOOR_IN_Y, bp.FLOOR_OUT_Y

# snap clips (V3's clip: 10 wide, 2 thick, 11 long, 0.8 mm barb) and their windows
SNAPS = [("port", 38.0), ("port", -18.0),     # clear of the camera cables (X -1.4..8.6)
         ("back", 38.0), ("back", -18.0)]
SNAP_W, SNAP_T, SNAP_L, SNAP_GAP, BARB = v3.SNAP_W, v3.SNAP_T, v3.SNAP_L, v3.SNAP_GAP, v3.BARB
BARB_CATCH_Y, WINDOW_PAD = v3.BARB_CATCH_Y, v3.WINDOW_PAD

# middle frame
DECK_T = 3.0                  # ring thickness on top of the rim
LEDGE = 3.5                   # how far the ring reaches in over the cavity
WIN_CHAMFER = 7.0             # corners of the ring's opening (covers the bosses)
LIP_T, LIP_H, LIP_GAP = 1.6, 3.0, 0.25        # locating lip just inside the walls
# The head is screwed to four EARS that stick out of the corners, outside the box (as on the Jetson frame):
# M3 screw through head ear + frame ear, nut underneath, both reachable from outside.
EAR_R = 5.5                   # ear radius around the hole
EAR_HOLE_D = 3.4              # M3 clearance
EAR_OUT = 10.0                # hole centre from the centre of the corner's rounding, along the diagonal:
                              # an M3 nut (6.4 mm across corners) then clears the body's corner by 0.8 mm

# The frame is LOCKED to the body by four M3 screws through the body's four windows. (The windows were made
# for snap clips. With only 8 mm between rim and window a clip can hook in by 0.6 mm at most without
# breaking, and the printed frame came off by hand.) Behind each window the frame has a rigid block with a
# slot for an M3 nut, pushed in from the side; the screw goes in from outside, through the window.
LOCK_GAP = 0.15               # block <-> inner face of the wall
LOCK_SKIN = 1.4               # plastic between the wall and the nut
LOCK_NUT = (5.7, 2.7)         # slot for an M3 nut: 5.5 across flats, 2.4 thick
LOCK_T = LOCK_SKIN + LOCK_NUT[1] + 1.2          # block thickness, inward
LOCK_HOLE_D = 3.3
LOCK_PLAY = 0.3               # screw <-> upper edge of the window (that edge is a printed bridge and sags a little)
LOCK_Y = v3.BARB_CATCH_Y - v3.WINDOW_PAD + 1.5 + LOCK_PLAY      # screw axis
LOCK_TIP_Y = LOCK_Y + 4.6     # lower end of the block

# harness mount: GoPro-style prongs (bp.prongs) with the thumbscrew axis along X
PRONG_WALL = "back"           # "back": worn hanging from the hook; the port wall (USB-C) is the bottom and free
                              # "port": the body printed on 2026-12-11 (prongs beside the USB-C window)
MOUNT_X = 12.0                # back wall: over the centre of mass (X 11.5), so the case hangs level;
                              # also a vent position, so the vents stay symmetric around the pad
MOUNT_RIB_T = 2.0             # back wall (2.6 mm) thickened inside behind the prongs' pad; the HAT is 4.5 mm away
MOUNT_RIB_W = 22.0
MOUNT_NEAR = 11.0             # vents this close to MOUNT_X stop above the pad and the rib
PRONG_DIR = "chest"           # which way the two prongs point (back wall only):
                              #   "chest": at the chest. The hook comes straight in when the case is square to the
                              #            chest plate; the prongs hang from a shelf that stands out of the wall
                              #   "out":   straight out of the wall (bp.prongs, as on the first print)
MOUNT_ROOT = 11.0             # "chest": shelf this far in front of the thumbscrew axis = room for the tips of the
                              # hook's prongs (the old pad left the same 11 mm)
MOUNT_SHELF_T = 6.0           # shelf thickness
MOUNT_SHELF_W = 12.0          # shelf and inner rib width: fits between the two vents beside MOUNT_X
MOUNT_PIVOT_UP = 6.5          # thumbscrew axis above the floor's outside face (= the print bed). Less than the
                              # prongs' 7.5 mm radius: their round ends are cut flat and stand on the bed
MOUNT_VENT_MIN = 6.0          # a vent shortened by the mount is left out when less than this would remain

# the harness hook as simulated (a GoPro-style buckle with three prongs). ASSUMED sizes, not measured on the
# user's hook; chosen so that the first print stops about where the photo of 2026-12-13 shows it.
HOOK_SLOT_R = 9.0             # thumbscrew axis -> bottom of the slots between the hook's prongs
HOOK_WRAP = 75.0              # the slot bottoms follow a circle round the axis this far each side of the arm, deg
HOOK_HALF_H = 9.0             # half thickness of the hook's arm behind the prongs
HOOK_ARM = 28.0               # thumbscrew axis -> chest plate
# print anchor of the chest-pointing prongs: printed with the body, CUT OFF afterwards (print_anchor())
PRINT_PAD_T = 0.4             # sheet on the bed that joins the two prong feet to the floor: two 0.2 mm layers
PRINT_PAD_W = 30.0            # its width
PRINT_PAD_OUT = 9.0           # how far it reaches past the prongs' outer edge
PRINT_FIN_T = 1.2             # upright wall across both prongs: holds them against a sideways push of the nozzle
PRINT_FIN_W = 24.0
PRINT_FIN_GAP = 0.8           # air between that wall and the prongs' edges; only the two necks cross it
PRINT_NECK_W = 1.2            # neck from the wall into the middle of each prong's edge: the place to cut
PRINT_FIN_BELOW_SHELF = 1.5   # wall and necks stop this far under the shelf

# vents
VENT_W = bp.VENT_W
VENT_Y = bp.VENT_Y
VENT_BACK_X = np.arange(XI0 + 8.9, XI1 - 5.0, 9.0)
VENT_PORT_LOW_X = (-27.5, -18.5)              # beside the Ethernet corner (clear of the pad of port-wall prongs)
VENT_PORT_HIGH_X = np.arange(14.0, 50.1, 9.0)  # above the USB-C / HDMI window
VENT_SD_Z = (ZI0 + 5.4, ZI0 + 14.4)           # +X wall, behind the finger window

# fit test
FIT_H = 5.5
FIT_BAND = 4.0
FIT_STRIP = 8.0
# ------------------------------------------------------------------------------


def rrect(x0, x1, z0, z1, r):
    core = m3.CrossSection.square([x1 - x0 - 2 * r, z1 - z0 - 2 * r]).translate([x0 + r, z0 + r])
    return core.offset(r, m3.JoinType.Round, 2.0, 64)


def outline_cs():
    return rrect(XO0, XO1, ZO0, ZO1, R_OUT)


def cavity_cs():
    return rrect(XI0, XI1, ZI0, ZI1, R_IN)


def window_cs():
    """The frame's opening: the cavity less a ledge, corners cut off (the screw bosses hang there)."""
    x0, x1, z0, z1, c = XI0 + LEDGE, XI1 - LEDGE, ZI0 + LEDGE, ZI1 - LEDGE, WIN_CHAMFER
    return m3.CrossSection([[(x0 + c, z0), (x1 - c, z0), (x1, z0 + c), (x1, z1 - c),
                             (x1 - c, z1), (x0 + c, z1), (x0, z1 - c), (x0, z0 + c)]])


def wall_box(wall, pos, u0, u1, s0, s1, y0, y1):
    """Box in wall-local coords: u = distance inward from the wall's inner face, s = along the wall."""
    if wall == "back":
        return box(pos + s0, pos + s1, y0, y1, ZI0 + u0, ZI0 + u1)
    if wall == "port":
        return box(pos + s0, pos + s1, y0, y1, ZI1 - u1, ZI1 - u0)
    raise ValueError(wall)


def body_windows():
    """The four windows through the body walls (unchanged since the body was printed on 2026-12-11)."""
    tip, hw = RIM_Y + SNAP_L, SNAP_W / 2
    return [wall_box(wall, pos, -8.0, 0.01, -hw - WINDOW_PAD, hw + WINDOW_PAD, BARB_CATCH_Y - WINDOW_PAD, tip + WINDOW_PAD)
            for wall, pos in SNAPS]


def _cyl_wall(wall, pos, d, u0, u1):
    """Cylinder along the wall's normal at (pos, LOCK_Y), from u0 to u1 (u = distance inward from the inner face)."""
    z_in, sgn = (ZI0, 1) if wall == "back" else (ZI1, -1)
    z0, z1 = sorted((z_in + sgn * u0, z_in + sgn * u1))
    return m3.Manifold.cylinder(z1 - z0, d / 2, d / 2, 32).translate([pos, LOCK_Y, z0])


def lock_parts():
    """[(block, screw)]: the frame's block behind each window, and a stand-in for its M3 screw."""
    out = []
    hw, g = SNAP_W / 2, LOCK_GAP
    nw, nt = LOCK_NUT
    for wall, pos in SNAPS:
        block = wall_box(wall, pos, g, g + LOCK_T, -hw, hw, RIM_Y - 0.5, LOCK_TIP_Y)
        block -= wall_box(wall, pos, g + LOCK_SKIN, g + LOCK_SKIN + nt, -hw - 1, 3.4, LOCK_Y - nw / 2, LOCK_Y + nw / 2)
        block -= _cyl_wall(wall, pos, LOCK_HOLE_D, g - 1, g + LOCK_T + 1)
        screw = _cyl_wall(wall, pos, 3.0, -6.0, g + LOCK_SKIN + nt)
        out.append((block, screw))
    return out


def ear_xz():
    """Centres of the four ear holes (body X, Z)."""
    k = EAR_OUT / math.sqrt(2)
    return [(cx + sx * k, cz + sz * k) for cx, sx in ((XO0 + R_OUT, -1), (XO1 - R_OUT, 1))
            for cz, sz in ((ZO0 + R_OUT, -1), (ZO1 - R_OUT, 1))]


def ears_cs():
    k = EAR_OUT / math.sqrt(2)
    cs = m3.CrossSection()
    for (x, z) in ear_xz():
        sx, sz = (1 if x > CX else -1), (1 if z > CZ else -1)
        root = m3.CrossSection.circle(R_OUT, 48).translate([x - sx * k, z - sz * k])
        cs += (root + m3.CrossSection.circle(EAR_R, 48).translate([x, z])).hull()
    return cs


def _on_back_wall(solid):
    """A bp solid built on the Jetson-size body's back wall at bp.MOUNT_X -> this body's back wall at MOUNT_X."""
    return solid.translate([MOUNT_X - bp.MOUNT_X, 0, ZO0 - bp.BACK_OUT_Z])


def chest_mount():
    """True: the prongs point at the chest (PRONG_DIR), which exists on the back wall only."""
    if PRONG_DIR == "chest" and PRONG_WALL != "back":
        raise ValueError('PRONG_DIR = "chest" needs PRONG_WALL = "back"')
    return PRONG_DIR == "chest"


def prong_axis():
    """(Y, Z) of the thumbscrew axis; it runs along X."""
    if chest_mount():
        return FLOOR_OUT_Y - MOUNT_PIVOT_UP, ZO0 - bp.PRONG_REACH
    y, z = bp.prong_axis()
    return (y, z + ZO0 - bp.BACK_OUT_Z) if PRONG_WALL == "back" else (y, bp.TURN_Z - z)


def mount_x():
    """X of the middle of the mount (port-wall prongs are bp's, turned onto that wall)."""
    return MOUNT_X if PRONG_WALL == "back" else 2 * v3.BODY_CX - bp.MOUNT_X


def _prism_x(pts_zy, x0, x1):
    """A polygon given in (Z, Y), extruded along X from x0 to x1."""
    pts = [(float(z), float(y)) for z, y in pts_zy]
    if 0.5 * sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1])) < 0:
        pts = pts[::-1]
    return m3.Manifold.extrude(m3.CrossSection([pts]), x1 - x0).transform([[0, 0, -1, x1], [0, 1, 0, 0], [1, 0, 0, 0]])


def mount_zone_y():
    """(Y from, Y to) of the back wall covered by the mount (pad, or shelf and gusset)."""
    if chest_mount():
        yc, zc = prong_axis()
        return yc - MOUNT_ROOT - MOUNT_SHELF_T, yc - MOUNT_ROOT + (ZO0 - zc - bp.PRONG_R)
    return FLOOR_OUT_Y - 2 * bp.PRONG_R, FLOOR_OUT_Y


def prongs_to_chest():
    """Two GoPro-style prongs that point at the chest, hanging from a shelf on the back wall.

    Seen from the side as printed (floor on the bed): the prongs stand on the bed on their flat ends, the shelf
    lies on top of them and runs to the wall, and a 45-degree gusset under the shelf grows out of the wall, so
    nothing needs supports. The gusset stays 13 mm from the thumbscrew axis: clear of the hook's prongs."""
    yc, zc = prong_axis()
    r, t, gap = bp.PRONG_R, bp.PRONG_T, bp.PRONG_GAP
    y_bed, y_shelf = FLOOR_OUT_Y, yc - MOUNT_ROOT
    y_top = y_shelf - MOUNT_SHELF_T
    z_far, z_near, z_wall = zc - r, zc + r, ZO0 + 0.5
    half = MOUNT_SHELF_W / 2
    # one prong: a strip from the shelf to the axis, a round end below it, cut flat at the bed
    side = [(z_far, y_shelf - 0.5)]
    side += [(zc - r * np.cos(a), min(yc + r * np.sin(a), y_bed)) for a in np.linspace(0, np.pi, 41)]
    side += [(z_near, y_shelf - 0.5)]
    out = m3.Manifold()
    for x0 in (MOUNT_X - gap / 2 - t, MOUNT_X + gap / 2):
        out += _prism_x(side, x0, x0 + t)
    out += box(MOUNT_X - half, MOUNT_X + half, y_top, y_shelf, z_far, z_wall)                       # shelf
    out += _prism_x([(z_near, y_shelf), (z_wall, y_shelf), (z_wall, y_shelf + (ZO0 - z_near))],     # gusset
                    MOUNT_X - half, MOUNT_X + half)
    lip = half - (gap / 2 + t)                           # the shelf's edges beside the prongs: 45 degrees, not a ledge
    for sign in (-1, 1):
        xa, xb = MOUNT_X + sign * (gap / 2 + t), MOUNT_X + sign * half
        out += m3.Manifold.hull_points([(x, y, z) for z in (z_far, z_near)
                                        for x, y in ((xa, y_shelf + lip), (xa, y_shelf - 0.01), (xb, y_shelf - 0.01))])
    out -= m3.Manifold.cylinder(40, bp.PRONG_HOLE_D / 2, bp.PRONG_HOLE_D / 2, 40).rotate([0, 90, 0]).translate(
        [MOUNT_X - 20, yc, zc])
    return out


def prongs():
    """The harness prongs with what holds them, in body coordinates."""
    if chest_mount():
        return prongs_to_chest()
    return _on_back_wall(bp.prongs()) if PRONG_WALL == "back" else bp.turn(bp.prongs())


def print_anchor():
    """Print-only help for the chest-pointing prongs, in body coordinates. Cut it off after printing.

    Why: as printed the two prongs stand alone on feet of 23 mm2 each until the shelf joins them 17.5 mm up,
    and beside the thumbscrew hole each one is two columns of 5 x 2.9 mm. In the first print of this mount
    (2026-12-13) the nozzle knocked both off the bed at about 10 mm. Nothing permanent can brace them down
    there: the hook's prongs, its web and the thumbscrew knob use that space. So the brace is temporary:
      pad    a 0.4 mm sheet on the bed from the floor's edge out past the prongs; feet, wall and floor become
             one first layer
      fin    an upright wall across both prongs, PRINT_FIN_GAP beyond their outer edges
      necks  one thin web per prong from the fin into the middle of the prong's edge, from the bed up
    After printing: cut the two necks at the prongs (under 1 mm may stay: the hook's slots pass 1.5 mm from
    there), then cut the pad off along the wall and round the two feet."""
    if not chest_mount():
        return m3.Manifold()
    yc, zc = prong_axis()
    r, t, gap = bp.PRONG_R, bp.PRONG_T, bp.PRONG_GAP
    y_bed, z_far = FLOOR_OUT_Y, zc - r
    y_top = yc - MOUNT_ROOT + PRINT_FIN_BELOW_SHELF
    z_fin = z_far - PRINT_FIN_GAP
    half, z_out, z_in, cut = PRINT_PAD_W / 2, z_far - PRINT_PAD_OUT, ZO0 + 4.0, 6.0
    outline = [(MOUNT_X - half, z_in), (MOUNT_X - half, z_out + cut), (MOUNT_X - half + cut, z_out),
               (MOUNT_X + half - cut, z_out), (MOUNT_X + half, z_out + cut), (MOUNT_X + half, z_in)]
    if 0.5 * sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(outline, outline[1:] + outline[:1])) < 0:
        outline = outline[::-1]
    out = m3.Manifold.extrude(m3.CrossSection([outline]), PRINT_PAD_T).transform(      # (X, Z) sheet, up from the bed
        [[1, 0, 0, 0], [0, 0, -1, y_bed], [0, 1, 0, 0]])
    out += box(MOUNT_X - PRINT_FIN_W / 2, MOUNT_X + PRINT_FIN_W / 2, y_top, y_bed, z_fin - PRINT_FIN_T, z_fin)
    for x0 in (MOUNT_X - gap / 2 - t, MOUNT_X + gap / 2):
        xc = x0 + t / 2
        out += box(xc - PRINT_NECK_W / 2, xc + PRINT_NECK_W / 2, y_top, y_bed, z_fin - 0.1, zc - 3.0)
    return out


def body_print_ready(body):
    """The body as it goes to the printer: floor on the bed, with the print anchor of the prongs."""
    return bp.print_ready(body + print_anchor())


def loose_until(ready, step=0.4):
    """Print height up to which something stands on the bed by itself (not yet joined to the rest); 0 if never.

    At each height everything printed so far (the solid below that height) should be one piece."""
    top, loose = np.asarray(ready.bounding_box())[5], 0.0
    for z in np.arange(step / 2, top, step):
        if len((ready ^ box(-500, 500, -500, 500, -1, z)).decompose()) > 1:
            loose = z
    return loose


def check_print(body):
    """What stands on the bed, and how the prongs are held while they print."""
    ready, bare = body_print_ready(body), bp.print_ready(body)
    first = sorted((p.area() for p in ready.slice(0.1).decompose()), reverse=True)
    print("--- printing the body ---")
    print(f"first layer: {len(first)} piece(s) on the bed, {sum(first):.0f} mm2"
          + ("" if len(first) == 1 else f"; the small ones: {', '.join(f'{a:.0f}' for a in first[1:])} mm2"))
    lone = loose_until(ready)
    print("everything printed so far is one piece at every height: "
          + ("yes (must be yes)" if lone == 0 else f"NO, something stands alone up to {lone:.1f} mm"))
    if not chest_mount():
        return
    yc, zc = prong_axis()
    feet = sorted(p.area() for p in bare.slice(0.1).decompose())[:2]
    anchor = print_anchor() - body
    print(f"without the anchor: the two prongs stand alone on {feet[0]:.0f} and {feet[1]:.0f} mm2 up to {loose_until(bare):.1f} mm")
    turn = m3.Manifold.cylinder(60, bp.PRONG_R, bp.PRONG_R, 60).rotate([0, 90, 0]).translate([MOUNT_X - 30, yc, zc])
    print(f"anchor to cut off after printing: {anchor.volume() / 1000:.2f} cm3, of it {(anchor ^ turn).volume():.0f} mm3 where "
          f"the hook's prongs turn (radius {bp.PRONG_R:.1f} round the thumbscrew); the body without it is unchanged")


def hook(tilt_deg, arm=None):
    """The harness hook on the thumbscrew axis, with the case tilted by tilt_deg against the chest plate.

    0 = the case is square to the plate: the hook's arm comes straight from the chest, at right angles to the
    floor. Positive = the cameras look down (the case's lower edge swings toward the chest), negative = up.
    Three prongs, the web that joins them (slot bottoms on a circle round the axis) and the arm behind it;
    the sizes are the HOOK_* assumptions. Works for both walls and both prong directions."""
    yc, zc = prong_axis()
    away = 1.0 if PRONG_WALL == "back" else -1.0         # +1: the case hangs toward +Z from the axis
    a = np.radians(tilt_deg)
    d = np.array([away * np.sin(a), np.cos(a)])          # the arm's direction in (Z, Y); +Y is toward the chest
    n = np.array([d[1], -d[0]])
    at = lambda along, across: (zc + along * d[0] + across * n[0], yc + along * d[1] + across * n[1])
    arm = HOOK_ARM if arm is None else arm
    r = bp.PRONG_R
    finger = [at(r * np.cos(b), r * np.sin(b)) for b in np.linspace(np.pi / 2, 3 * np.pi / 2, 25)]
    finger += [at(HOOK_SLOT_R + 2.0, -r), at(HOOK_SLOT_R + 2.0, r)]
    wrap = np.radians(np.linspace(-HOOK_WRAP, HOOK_WRAP, 31))
    outer = HOOK_SLOT_R + 3.0
    web_ring = [at(outer * np.cos(b), outer * np.sin(b)) for b in wrap[::-1]]
    out, mx = m3.Manifold(), mount_x()
    for x0 in (mx - 7.7, mx - 1.5, mx + 4.7):
        out += _prism_x(finger, x0, x0 + 3.0)
    ring = [at(HOOK_SLOT_R * np.cos(b), HOOK_SLOT_R * np.sin(b)) for b in wrap] + web_ring
    out += _prism_x(ring, mx - 7.7, mx + 7.7)
    body_pts = [at(HOOK_SLOT_R * np.cos(b), HOOK_SLOT_R * np.sin(b)) for b in np.radians(np.linspace(-60, 60, 25))]
    body_pts += [at(arm, HOOK_HALF_H), at(arm, -HOOK_HALF_H)]
    out += _prism_x(body_pts, mx - 7.7, mx + 7.7)
    return out


def tilt_range(body, others=None, step=1):
    """How far the case can be tilted each way from square before the hook touches it.

    Returns (most up, most down, what stops it up, what stops it down); (None, None, ...) when the hook
    does not fit with the case square."""
    solids = [("the case's own prongs / body", body)] + ([("the frame or the head", others)] if others is not None else [])
    def hit(tilt):
        h = hook(tilt)
        return [name for name, s in solids if (h ^ s).volume() > 0.01]
    if hit(0):
        return None, None, hit(0)[0], hit(0)[0]
    lo = hi = 0
    while lo > -180 and not hit(lo - step):
        lo -= step
    while hi < 180 and not hit(hi + step):
        hi += step
    return lo, hi, (hit(lo - step) or ["nothing"])[0], (hit(hi + step) or ["nothing"])[0]


def check_prongs(body, others=None):
    """Tilt the case on the hook: report the free range around square (see hook)."""
    lo, hi, stop_lo, stop_hi = tilt_range(body, others)
    how = "hanging from the hook" if PRONG_WALL == "back" else "standing on the hook"
    way = "at the chest" if chest_mount() else "straight out of the wall"
    print(f"--- harness prongs on the {PRONG_WALL} wall, pointing {way} (worn {how}) ---")
    print(f"simulated hook (assumed sizes): slots {HOOK_SLOT_R:.1f} mm deep from the axis, wrapping {HOOK_WRAP:.0f} deg each side")
    if lo is None:
        square = [t for t in range(-180, 181) if (hook(t) ^ body).volume() < 0.01]
        near = min(square, key=abs) if square else None
        print(f"case square to the chest plate: the hook does NOT fit (it hits {stop_lo}); "
              + (f"nearest free position: {abs(near)} deg {'up' if near < 0 else 'down'} from square" if square else "no free position"))
        return None
    print(f"case square to the chest plate: hook fits, overlap {(hook(0) ^ (body if others is None else body + others)).volume():.2f} mm3 (must be 0)")
    print(f"free tilt from square: {-lo} deg up (then {stop_lo}), {hi} deg down (then {stop_hi})")
    return lo, hi


def build_body():
    outline, cavity = outline_cs(), cavity_cs()
    walls = bp.prism(outline - cavity, RIM_Y, FLOOR_IN_Y + 0.01)
    floor = m3.Manifold.batch_hull([
        bp.prism(outline, FLOOR_IN_Y, FLOOR_OUT_Y - bp.BOTTOM_CHAMFER),
        bp.prism(outline.offset(-bp.BOTTOM_CHAMFER, m3.JoinType.Round), FLOOR_OUT_Y - 0.01, FLOOR_OUT_Y),
    ])
    body = walls + floor
    h_y, bx_x, by_z = bp.h_y, bp.bx_x, bp.by_z

    # ---- port wall: USB-C + both micro-HDMI ----
    body -= bp.chamfered(bx_x(bp.PORT_WIN_BX[1]), bx_x(bp.PORT_WIN_BX[0]), h_y(bp.PORT_WIN_H[1]), h_y(bp.PORT_WIN_H[0]),
                         ZI1 - 0.5, ZO1 + 1, bp.PORT_WIN_CORNER, "x")

    # ---- +X wall: power button / LEDs / microSD finger window, flared outside; groove above it ----
    z0, z1 = by_z(bp.SIDE_WIN_BY[1]), by_z(bp.SIDE_WIN_BY[0])
    yt, yb = h_y(bp.SIDE_WIN_H[1]), h_y(bp.SIDE_WIN_H[0])
    c, f, xo = bp.SIDE_WIN_CORNER, bp.SIDE_FLARE, XO1
    body -= bp.chamfered(XI1 - 0.01, xo + 1, yt, yb, z0, z1, c, "z")
    body -= m3.Manifold.batch_hull([bp.chamfered(xo + 0.01, xo + 0.02, yt - f, yb + f, z0 - f, z1 + f, c, "z"),
                                    bp.chamfered(xo - f - 0.01, xo - f, yt, yb, z0, z1, c, "z")])
    body -= box(XI1 - 0.01, XI1 + bp.SD_GROOVE_DEPTH, RIM_Y - 1, yt + c + 0.01,
                by_z(bp.SD_GROOVE_BY[1]), by_z(bp.SD_GROOVE_BY[0]))

    # ---- -X wall: USB / Ethernet window (the sockets are right behind this wall) ----
    body -= bp.chamfered(XO0 - 5, XI0 + 0.01, h_y(bp.USB_WIN_H[1]), h_y(bp.USB_WIN_H[0]),
                         by_z(bp.USB_WIN_BY[1]), by_z(bp.USB_WIN_BY[0]), bp.USB_WIN_CORNER, "z")

    # ---- snap-clip windows near the rim ----
    for window in body_windows():
        body -= window

    # ---- vents ----
    hw = VENT_W / 2
    y0, y1 = VENT_Y
    on_back = PRONG_WALL == "back"
    mount_top = mount_zone_y()[0]                        # the mount covers the wall from here down
    rib_w = MOUNT_SHELF_W if chest_mount() else MOUNT_RIB_W
    reach = rib_w / 2 + hw + 0.5 if chest_mount() else MOUNT_NEAR      # vents this close to MOUNT_X meet the mount
    for x in VENT_BACK_X:
        y_end = mount_top - 3.0 if on_back and abs(x - MOUNT_X) < reach else y1
        if y_end - y0 >= MOUNT_VENT_MIN:
            body -= box(x - hw, x + hw, y0, y_end, ZO0 - 1, ZI0 + 0.5)
    if on_back:                                          # solid, thicker wall behind the mount, down to the floor
        body += box(MOUNT_X - rib_w / 2, MOUNT_X + rib_w / 2, mount_top - 2.0, FLOOR_IN_Y + 0.5,
                    ZI0 - 0.5, ZI0 + MOUNT_RIB_T)
    for x in VENT_PORT_LOW_X:
        body -= box(x - hw, x + hw, y0, h_y(bp.PORT_WIN_H[0]) - 1.0, ZI1 - 0.5, ZO1 + 1)
    for x in VENT_PORT_HIGH_X:
        body -= box(x - hw, x + hw, y0, h_y(bp.PORT_WIN_H[1]) - 4.0, ZI1 - 0.5, ZO1 + 1)
    for z in VENT_SD_Z:
        body -= box(XI1 - 0.5, XO1 + 1, y0, y1, z - hw, z + hw)

    # ---- floor: posts, harness prongs, screw holes with recessed heads ----
    for x, z in pm.hole_xz():
        body += bp.cyl_y(bp.POST_D, pm.Y_BOT, FLOOR_IN_Y + 0.5, x, z)
    body += prongs()
    for x, z in pm.hole_xz():
        body -= bp.cyl_y(bp.SCREW_D, pm.Y_BOT - 1, FLOOR_OUT_Y + 1, x, z, seg=32)
        body -= bp.cyl_y(bp.CBORE_D, FLOOR_OUT_Y - bp.CBORE_DEPTH, FLOOR_OUT_Y + 1, x, z)

    assert body.status() == m3.Error.NoError, body.status()
    assert len(body.decompose()) == 1, "body fell into several pieces"
    return body


def build_frame():
    """Middle frame in body coordinates, seated on the rim."""
    outline, cavity = outline_cs() + ears_cs(), cavity_cs()
    frame = bp.prism(outline - window_cs(), RIM_Y - DECK_T, RIM_Y)
    lip_cs = cavity.offset(-LIP_GAP, m3.JoinType.Round) - cavity.offset(-LIP_GAP - LIP_T, m3.JoinType.Round)
    frame += bp.prism(lip_cs, RIM_Y - 0.5, RIM_Y + LIP_H)
    for block, _ in lock_parts():
        frame += block
    for x, z in ear_xz():
        frame -= bp.cyl_y(EAR_HOLE_D, RIM_Y - DECK_T - 1, RIM_Y + 1, x, z, seg=32)
    assert frame.status() == m3.Error.NoError and len(frame.decompose()) == 1
    return frame


def frame_print_ready(frame):
    """Ring flat on the bed, lip and lock blocks pointing up (no supports)."""
    r = frame.transform([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, -(RIM_Y - DECK_T)]])
    lo = np.asarray(r.bounding_box())[:3]
    return r.translate([-lo[0], -lo[1], -lo[2]])


def fit_test(body):
    """Quick test print: the bottom of the real compact body, all four walls cut FIT_H above the board,
    floor opened between strips. Shows that the Pi drops in and that every plug reaches its socket."""
    bottom = FLOOR_OUT_Y + 1
    test = body ^ box(-200, 200, bp.h_y(FIT_H), bottom, -200, 300)
    test -= box(-200, 200, -200, 300, ZO1, 300)                      # no harness prongs (port wall)
    test -= box(-200, 200, -200, FLOOR_IN_Y, -200, ZI0 + 0.5)        # no back wall: it has no opening to try
    if PRONG_WALL == "back":                                         # no harness prongs there, nor the rib behind them
        test -= box(-200, 200, -200, 300, -300, ZO0)
        test -= box(MOUNT_X - MOUNT_RIB_W / 2 - 0.01, MOUNT_X + MOUNT_RIB_W / 2 + 0.01, -200, FLOOR_IN_Y,
                    ZI0, ZI0 + MOUNT_RIB_T + 0.01)
    hole = box(XI0 + FIT_BAND, XI1 - FIT_BAND, FLOOR_IN_Y - 1, bottom, ZI0 + FIT_BAND, ZI1 - FIT_BAND)
    half = FIT_STRIP / 2
    for x in sorted({x for x, _ in pm.hole_xz()}):
        hole -= box(x - half, x + half, -200, 300, -200, 300)
    for z in sorted({z for _, z in pm.hole_xz()}):
        hole -= box(-200, 200, -200, 300, z - half, z + half)
    test -= hole
    assert test.status() == m3.Error.NoError and len(test.decompose()) == 1
    return test


def check_frame(body, frame):
    screws = m3.Manifold()
    for _, screw in lock_parts():
        screws += screw
    seated = (frame ^ body).volume()
    through = (screws ^ body).volume()
    lifted = [p for p in (screws.translate([0, -(LOCK_PLAY + 0.2), 0]) ^ body).decompose() if p.volume() > 1e-4]
    pushed = [(frame.translate([dx, 0, dz]) ^ body).volume() for dx, dz in ((0.6, 0), (-0.6, 0), (0, 0.6), (0, -0.6))]
    print("--- middle frame on the rim ---")
    print(f"seated: overlap frame/body {seated:.2f} mm3, lock screws/body {through:.2f} mm3 (both must be 0: "
          f"the screws pass through the body's windows)")
    print(f"lifted {LOCK_PLAY + 0.2:.1f} mm: {len(lifted)} of {len(SNAPS)} screws hit the upper edge of their window "
          f"(frame cannot come off; free play {LOCK_PLAY:.1f} mm before the screws are tightened)")
    print(f"pushed 0.6 mm sideways each way: overlap {min(pushed):.1f}..{max(pushed):.1f} mm3 (> 0 = located by the lip)")
    return seated, len(lifted), min(pushed)
