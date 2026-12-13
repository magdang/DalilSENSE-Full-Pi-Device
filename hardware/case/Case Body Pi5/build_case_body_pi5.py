"""
Second prototype - case BODY for a Raspberry Pi 5 with the Raspberry Pi AI HAT+ 2 stacked on top
(pi5_model.WITH_AI_HAT), powered by a USB-C power bank outside the case.

Follows Case Body V4 and keeps the V3/V4 RIM exactly as it is (same outline,
same snap-clip windows, same tab notches), so the middle frame and the top
sensor plate fit unchanged. Same harness prongs as V4, but on the PORT wall; no tie-back tabs.

WORN WITH THE PORTS DOWN (2026-11-25): every opening and cable faces down or sideways,
nothing faces up. The port wall (USB-C + micro-HDMI) is the bottom when worn and carries the
harness prongs beside its window; the back wall is the top. The sensor head is screwed on
turned 180 deg relative to the case, so it stays upright (IMU end up, GenX320 under the drum).

What is different from V4
  1. No UPS / batteries: the body is 50.4 mm tall with the AI HAT+ 2 (40.4 without; V4: 70,
     V3: 30.6). The board sits 40.8 mm below the rim: Pi, 16 mm spacers, HAT with its heatsink,
     and the sensor plug on the stacking header's pins, all under the frame.
  2. The board sits on four printed posts (5 mm). M2.5 x 12 screws come in from
     outside through the floor (heads recessed), through the board, into the HAT's
     16 mm spacers (or into an M2.5 nut when there is no HAT).
  3. Openings (the board's microSD / power-button edge is against the +X wall;
     corrected 2026-12-11: the first version had the board mirrored, see pi5_model.py):
       USB-C power + 2 micro-HDMI   -> port wall (+Z, the BOTTOM when worn), one window
       power button, LEDs, microSD  -> +X wall, flared finger window; a groove inside
                                       the wall lets the board go in with the card fitted
       2 x USB + Ethernet           -> -X wall, one window (the ports sit 16 mm in
                                       from the wall, so the plug bodies reach in)
  4. Camera cables (GenX320 + RGB): the space above both camera connectors is kept
     free up to the frame, and the middle frame has a ribbon slot for each
     (build_middle_frame_pi5.py).
  5. Passive cooling: vents low on the port wall (the bottom when worn) and high on
     the back wall (the top), so warm air rises through the case.

Assembly (from the top): lower the Pi straight down onto the posts with the
microSD / power-button edge against the +X wall (the microSD card slides down its groove),
fit the four screws from underneath and the nuts on top. Plug the camera
cables in, lead them up to the slots, then clip the middle frame on.

Coordinates: see pi5_model.py (every board dimension lives there).

Run:  python build_case_body_pi5.py    (needs: pip install manifold3d numpy)
"""
import sys
from pathlib import Path

import numpy as np
import manifold3d as m3

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "Case Body V3"))
import build_case_body as v3          # noqa: E402  (rim geometry, clip windows, STL helpers)
import pi5_model as pm                # noqa: E402

# "v2": the first files (2026-12-10) had the Pi mirrored and no room for the AI HAT+ 2. Do not print those.
OUT = HERE / "Case Body Pi5 v2.stl"
OUT_PRINT = HERE / "Case Body Pi5 v2 - print ready.stl"
OUT_BOARD = HERE / "Board simulation (Pi 5 + AI HAT+ 2).stl"
OUT_TEST = HERE / "Fit test Pi5 v2 (full outline) - print ready.stl"

# ----------------------------- PARAMETERS ------------------------------------
Y_CUT = 53.0                 # V3 geometry is kept above this (rim, clip windows, tab notches)
INNER_Z_BACK = v3.INNER_Z_BACK                      # 4.44
INNER_Z_PORT = pm.PORT_WALL_IN_Z                    # 96.3
FLOOR_T = 3.0
FLOOR_IN_Y = pm.Y_FLOOR
FLOOR_OUT_Y = FLOOR_IN_Y + FLOOR_T
BOTTOM_CHAMFER = 1.2
EMBED = 0.5

# posts + floor screws (M2.5 from outside, nut on top of the board)
POST_D = 6.0                 # the Pi keeps a 6 mm circle free around each hole
SCREW_D = 2.9                # M2.5 clearance
CBORE_D = 5.6                # M2.5 pan / socket head ~4.5 mm
CBORE_DEPTH = 2.0            # head fully recessed

# port wall: USB-C + both micro-HDMI, one window (plug bodies are bigger than the sockets)
PORT_WIN_BX = (3.5, 46.5)                 # along the board edge
PORT_WIN_H = (-4.0, 9.0)                  # height above the PCB top (USB-C body ~12 x 6.5, HDMI ~11 x 7)
PORT_WIN_CORNER = 2.5                     # chamfered top corners

# +X wall: finger window for the power button, the LEDs and the microSD card
SIDE_WIN_BY = (9.0, 37.0)                 # along the board edge: LEDs 11.6, button 16..20.7, card 22.5..33.5
SIDE_WIN_H = (-5.0, 6.5)                  # above the PCB top (card is under the board)
SIDE_WIN_CORNER = 3.0
SIDE_FLARE = 3.0                          # 45 deg flare on the outside (the +X wall is 4.9 mm thick)
SD_WALL_OUT_X = 62.0                      # outer face of the +X wall (outline X -53..62)
USB_WALL_OUT_X = -53.0                    # outer face of the -X wall
SD_GROOVE_DEPTH = 2.2                     # inside the +X wall, rim -> card: the card sticks out 1.8 mm
SD_GROOVE_BY = (21.5, 37.5)               # also the room for the AI HAT's PCIe ribbon loop (24.6..35.3)

# fit test (a low tray with the whole outline; see fit_test)
FIT_H = 5.5                               # walls cut this far above the PCB top (plugs still go in)
FIT_BACK_Z = 39.5                         # behind this the case has no openings: floor outline only
FIT_BAND = 5.0                            # floor kept inside the walls
FIT_STRIP = 8.0                           # floor strips through the posts

# -X wall: USB / Ethernet window
USB_WINDOW = True
USB_WIN_BY = (1.0, 55.0)
USB_WIN_H = (-2.0, 17.4)                  # ports are 16 mm tall; top edge is a ~45 mm bridge
USB_WIN_CORNER = 5.0                      # chamfered top corners shorten the bridge

# harness mount on the back wall: GoPro-style prongs (as V4)
PRONG_T = 2.9
PRONG_GAP = 3.3
PRONG_R = 7.5
PRONG_HOLE_D = 5.3
PRONG_REACH = 20.0
PRONG_PAD = 9.0
PRONG_WALL = "port"                      # "port": ports face down when worn; "back": as V4 (ports up)
MOUNT_X = 9.75 if PRONG_WALL == "port" else 3.0   # built on the back wall, then turned onto the port wall:
                                         # lands at X = 2 * BODY_CX - MOUNT_X = -0.75, between the USB-C/HDMI
                                         # window and the Ethernet corner (56.85 mm from the microSD edge)
MOUNT_BLOCK_W = 24.0
MOUNT_BLOCK_H = 22.0
MOUNT_BLOCK_Z1 = 15.4                     # same depth as V4; the board starts at Z ~38
BACK_OUT_Z = 0.64

# tie-back tabs on the port wall (V4 had them; off here)
TIE_TABS = False                          # removed on request (2026-11-24)
TAB_X = (v3.BODY_CX - 32.5, v3.BODY_CX + 32.5)
TAB_W, TAB_LEN, TAB_T = 30.0, 15.0, 5.0
TAB_SLOT_W, TAB_SLOT_H = 22.0, 5.0

# vents (vertical slots; their 3.5 mm tops bridge without supports)
VENT_W = 3.5
VENT_Y = (56.0, FLOOR_IN_Y - 2.5)
VENT_BACK_X = np.arange(-38.0, 48.1, 9.5)
VENT_SIDE_Z = np.arange(14.0, 86.1, 9.0)
VENT_PORT_X = np.arange(-40.75, 4.26, 9.0)   # beside the camera connectors / Ethernet, clear of the port window
# ------------------------------------------------------------------------------

box = v3.box
BACK = [[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]]      # (x, zb, -y) -> (x, y, zb)
FWD = [[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0]]       # (x, y, zb) -> (x, zb, -y)
TURN_Z = 2 * 50.64                                       # back wall <-> port wall (outline centre Z = 50.64)


def turn(solid):
    """Half turn about the case's Y axis through the outline centre: back wall <-> port wall, -X <-> +X.
    Used to put the (back-wall) prongs on the port wall, and to show the case as worn with ports down."""
    return solid.transform([[-1, 0, 0, 2 * v3.BODY_CX], [0, 1, 0, 0], [0, 0, -1, TURN_Z]])


def port_x(x):
    return 2 * v3.BODY_CX - x


def prism(cs, y0, y1):
    """Extrude a CrossSection given in (X, Zbody) from body Y = y0 down to y1."""
    return m3.Manifold.extrude(cs, y1 - y0).translate([0, 0, -y1]).transform(BACK)


def rect(x0, x1, z0, z1):
    return m3.CrossSection.square([x1 - x0, z1 - z0]).translate([x0, z0])


def cyl_y(d, y0, y1, x, z, seg=48):
    return pm.cyl_y(d, y0, y1, x, z, seg)


def bx_x(bx):
    return pm.X0 - bx


def by_z(by):
    return pm.Z_EDGE - by


def h_y(h):
    return pm.Y_TOP - h


def chamfered(x0, x1, y_top, y_bot, z0, z1, c, along="x"):
    """Window solid with the two TOP corners chamfered by c (shorter bridge when printed rim-up).
    along = the horizontal axis of the window ("x" for the port wall, "z" for the side walls)."""
    if along == "x":
        a = box(x0, x1, y_top + c, y_bot, z0, z1)
        b = box(x0 + c, x1 - c, y_top, y_top + c, z0, z1)
    else:
        a = box(x0, x1, y_top + c, y_bot, z0, z1)
        b = box(x0, x1, y_top, y_top + c, z0 + c, z1 - c)
    return m3.Manifold.batch_hull([a, b])


def prong_axis():
    return FLOOR_OUT_Y - PRONG_R, BACK_OUT_Z - PRONG_REACH


def prongs():
    """Two GoPro-style prongs standing on the print bed, sticking out of the back wall, plus a pad (V4)."""
    yc, zc = prong_axis()
    y_bed, y_top, z_root = FLOOR_OUT_Y, FLOOR_OUT_Y - 2 * PRONG_R, BACK_OUT_Z + 2.0
    k = PRONG_R * np.sin(np.pi / 4)
    pts = [(z_root, y_bed), (zc - (k - (PRONG_R - k)), y_bed)]
    pts += [(zc - PRONG_R * np.cos(a), yc - PRONG_R * np.sin(a)) for a in np.linspace(-np.pi / 4, np.pi / 2, 28)]
    pts += [(z_root, y_top)]
    area = 0.5 * sum(p[0] * q[1] - q[0] * p[1] for p, q in zip(pts, pts[1:] + pts[:1]))
    if area < 0:
        pts = pts[::-1]
    side = m3.Manifold.extrude(m3.CrossSection([pts]), PRONG_T)
    side = side.transform([[0, 0, -1, 0], [0, 1, 0, 0], [1, 0, 0, 0]])
    out = m3.Manifold()
    for x_hi in (MOUNT_X - PRONG_GAP / 2, MOUNT_X + PRONG_GAP / 2 + PRONG_T):
        out += side.translate([x_hi, 0, 0])
    half = PRONG_GAP / 2 + PRONG_T + 2.5
    out += box(MOUNT_X - half, MOUNT_X + half, y_top, y_bed, BACK_OUT_Z - PRONG_PAD, z_root)
    out -= m3.Manifold.cylinder(40, PRONG_HOLE_D / 2, PRONG_HOLE_D / 2, 40).rotate([0, 90, 0]).translate(
        [MOUNT_X - 20, yc, zc])
    return out


def j_buckle_prongs(angle_deg):
    """The J-buckle's three prongs on the thumbscrew axis, arm at angle_deg (0 = straight down)."""
    yc, zc = prong_axis()
    a = np.radians(angle_deg)
    d = np.array([np.sin(a), -np.cos(a)])
    out = m3.Manifold()
    for x0 in (MOUNT_X - 7.7, MOUNT_X - 1.5, MOUNT_X + 4.7):
        disc = m3.Manifold.cylinder(3.0, PRONG_R, PRONG_R, 40).rotate([0, 90, 0]).translate([x0, yc, zc])
        far = m3.Manifold.cylinder(3.0, PRONG_R, PRONG_R, 40).rotate([0, 90, 0]).translate(
            [x0, yc + 14 * d[0], zc + 14 * d[1]])
        out += m3.Manifold.batch_hull([disc, far])
    return out


def build():
    # ---- upper part: V3's rim zone, unchanged ----
    v3.RIB_ENABLED = False
    v3.BACK_STOP_ENABLED = False
    old = v3.build()
    upper = old ^ box(-200, 200, v3.RIM_Y - 5, Y_CUT, -200, 300)

    # ---- lower part: clean shell with the same outline ----
    outline = old.transform(FWD).slice(-56.0).hull()                 # outer rounded rectangle
    cavity = rect(v3.INNER_X_MIN, v3.INNER_X_MAX, INNER_Z_BACK, INNER_Z_PORT)
    shell = prism(outline - cavity, Y_CUT - 0.01, FLOOR_IN_Y + 0.01)
    # V3/V4 had the Jetson's port opening in the port wall right up to the rim: close it again
    port_fill = prism(outline - cavity, v3.RIM_Y, Y_CUT) ^ box(-200, 200, v3.RIM_Y - 1, Y_CUT + 1, INNER_Z_PORT - 0.01, 300)   # port wall only: keep the side clip windows
    floor = m3.Manifold.batch_hull([
        prism(outline, FLOOR_IN_Y, FLOOR_OUT_Y - BOTTOM_CHAMFER),
        prism(outline.offset(-BOTTOM_CHAMFER, m3.JoinType.Round), FLOOR_OUT_Y - 0.01, FLOOR_OUT_Y),
    ])
    body = upper + port_fill + shell + floor
    # port wall: thin it to the outer 4.3 mm layer (V3's inner fence is not needed)
    body -= box(v3.INNER_X_MIN, v3.INNER_X_MAX, v3.RIM_Y - 1, FLOOR_IN_Y, 94.0, INNER_Z_PORT)

    # ---- port wall window: USB-C + micro-HDMI ----
    body -= chamfered(bx_x(PORT_WIN_BX[1]), bx_x(PORT_WIN_BX[0]), h_y(PORT_WIN_H[1]), h_y(PORT_WIN_H[0]),
                      93.5, v3.PORT_WALL_OUT_Z + 1, PORT_WIN_CORNER, "x")

    # ---- +X wall: power button / LED / microSD finger window, flared outside ----
    xo = SD_WALL_OUT_X                                              # outer face of the +X wall
    z0, z1 = by_z(SIDE_WIN_BY[1]), by_z(SIDE_WIN_BY[0])
    yt, yb = h_y(SIDE_WIN_H[1]), h_y(SIDE_WIN_H[0])
    c, f = SIDE_WIN_CORNER, SIDE_FLARE
    body -= chamfered(v3.INNER_X_MAX - 0.01, xo + 1, yt, yb, z0, z1, c, "z")
    body -= m3.Manifold.batch_hull([chamfered(xo + 0.01, xo + 0.02, yt - f, yb + f, z0 - f, z1 + f, c, "z"),
                                    chamfered(xo - f - 0.01, xo - f, yt, yb, z0, z1, c, "z")])
    # groove for the microSD card, from the rim down to the window
    # (down past the window's chamfered top corner, so the AI HAT's PCIe ribbon loop has the same room all the way)
    body -= box(v3.INNER_X_MAX - 0.01, v3.INNER_X_MAX + SD_GROOVE_DEPTH, v3.RIM_Y - 1, yt + c + 0.01,
                by_z(SD_GROOVE_BY[1]), by_z(SD_GROOVE_BY[0]))

    # ---- -X wall: USB / Ethernet window ----
    if USB_WINDOW:
        body -= chamfered(-70, v3.INNER_X_MIN + 0.01, h_y(USB_WIN_H[1]), h_y(USB_WIN_H[0]),
                          by_z(USB_WIN_BY[1]), by_z(USB_WIN_BY[0]), USB_WIN_CORNER, "z")

    # ---- vents ----
    hw = VENT_W / 2
    y0, y1 = VENT_Y
    for x in VENT_BACK_X:                                           # back wall
        if PRONG_WALL == "back" and abs(x - MOUNT_X) < 14.5:
            continue                                                # the prong block backs the wall here
        body -= box(x - hw, x + hw, y0, y1, -1, INNER_Z_BACK + EMBED)
    for x in VENT_PORT_X:                                           # port wall
        if PRONG_WALL == "port" and abs(x - port_x(MOUNT_X)) < 12.0:
            continue                                                # the prongs' pad is here
        body -= box(x - hw, x + hw, y0, h_y(PORT_WIN_H[0]) - 1.0, INNER_Z_PORT - EMBED, v3.PORT_WALL_OUT_Z + 1)
    for z in VENT_SIDE_Z:
        if z + hw < z0 - f - 2.0:                                   # +X wall, clear of the finger window
            body -= box(v3.INNER_X_MAX - EMBED, 63, y0, y1, z - hw, z + hw)
        if not USB_WINDOW or z + hw < by_z(USB_WIN_BY[1]) - 2.0:    # -X wall, clear of the USB window
            body -= box(-54, v3.INNER_X_MIN + EMBED, y0, y1, z - hw, z + hw)

    # ---- floor: posts, screw holes, recessed heads ----
    for x, z in pm.hole_xz():
        body += cyl_y(POST_D, pm.Y_BOT, FLOOR_IN_Y + EMBED, x, z)
    if PRONG_WALL == "back":
        body += box(MOUNT_X - MOUNT_BLOCK_W / 2, MOUNT_X + MOUNT_BLOCK_W / 2, FLOOR_OUT_Y - MOUNT_BLOCK_H,
                    FLOOR_IN_Y + EMBED, INNER_Z_BACK - EMBED, MOUNT_BLOCK_Z1)
        body += prongs()
    else:
        # no solid block inside: the Pi's Ethernet jack and its pins sit right behind this wall.
        # The prongs' 15 mm pad joins the port wall AND the floor edge instead.
        body += turn(prongs())
    if TIE_TABS:
        zw, ty0, ty1 = v3.PORT_WALL_OUT_Z, FLOOR_OUT_Y - TAB_T, FLOOR_OUT_Y
        for xc in TAB_X:
            xa, xb = xc - TAB_W / 2, xc + TAB_W / 2
            tab = m3.Manifold.batch_hull([box(xa, xb, ty0, ty1, zw - 2.0, zw + 1.0),
                                          cyl_y(10.0, ty0, ty1, xa + 5.0, zw + TAB_LEN - 5.0),
                                          cyl_y(10.0, ty0, ty1, xb - 5.0, zw + TAB_LEN - 5.0)])
            tab -= box(xc - TAB_SLOT_W / 2, xc + TAB_SLOT_W / 2, ty0 - 1, ty1 + 1, zw + 4.5, zw + 4.5 + TAB_SLOT_H)
            body += tab
    for x, z in pm.hole_xz():
        body -= cyl_y(SCREW_D, pm.Y_BOT - 1, FLOOR_OUT_Y + 1, x, z, seg=32)
        body -= cyl_y(CBORE_D, FLOOR_OUT_Y - CBORE_DEPTH, FLOOR_OUT_Y + 1, x, z)

    assert body.status() == m3.Error.NoError, body.status()
    assert len(body.decompose()) == 1, "body fell into several pieces"
    return body


def print_ready(solid):
    """Outer floor on the bed (Z = 0), open rim up."""
    r = solid.transform([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, FLOOR_OUT_Y]])
    lo = np.asarray(r.bounding_box())[:3]
    return r.translate([-lo[0], -lo[1], -lo[2]])


def fit_test(body):
    """Quick test print: the bottom of the REAL body as a low tray with the WHOLE 115 x 100 mm outline,
    so the Pi is seen sitting inside the full case. All four posts; the three walls with openings
    (USB-C / HDMI, button / microSD, USB / Ethernet) cut FIT_H above the board, so every plug can be
    tried; the plain back part is floor only; the floor is opened between strips to print fast.
    The rim that the middle frame clips onto is 30 mm higher and is not part of this test."""
    bottom = FLOOR_OUT_Y + 1
    test = body ^ box(-200, 200, h_y(FIT_H), bottom, -200, 300)
    test -= box(-200, 200, -200, FLOOR_IN_Y, -200, FIT_BACK_Z)                       # back part: floor only
    test -= box(-200, 200, -200, 300, v3.PORT_WALL_OUT_Z, 300)                       # no harness prongs (already tried)
    xi0, xi1 = v3.INNER_X_MIN + FIT_BAND, v3.INNER_X_MAX - FIT_BAND
    zi0, zi1 = INNER_Z_BACK + FIT_BAND, INNER_Z_PORT - FIT_BAND
    hole = box(xi0, xi1, FLOOR_IN_Y - 1, bottom, zi0, zi1)
    half = FIT_STRIP / 2
    for x in sorted({x for x, _ in pm.hole_xz()}):
        hole -= box(x - half, x + half, -200, 300, -200, 300)
    for z in sorted({z for _, z in pm.hole_xz()}):
        hole -= box(-200, 200, -200, 300, z - half, z + half)
    test -= hole
    assert test.status() == m3.Error.NoError and len(test.decompose()) == 1
    return test


def frame_in_place():
    import build_middle_frame_pi5 as fr
    return fr.to_body(fr.build())


def check_fit(body, frame, verbose=True):
    parts = pm.build_board()
    board = pm.union(parts)
    cables = pm.union(pm.camera_cables())
    res = {
        "board_vs_body": (board ^ body).volume(),
        "board_vs_frame": (board ^ frame).volume(),
        "cables_vs_board": (cables ^ board).volume(),
        "cables_vs_body": (cables ^ body).volume(),
        "cables_vs_frame": (cables ^ frame).volume(),
        "gap_board_body": board.min_gap(body, 20.0),
        "gap_board_frame": board.min_gap(frame, 30.0),
    }
    by_name = {}
    for name, solid, _ in parts:
        by_name[name] = by_name[name] + solid if name in by_name else solid
    res["gaps"] = {n: s.min_gap(body, 20.0) for n, s in by_name.items()}
    if verbose:
        bb = np.asarray(board.bounding_box())
        print("--- fit simulation (Pi 5 screwed in place, middle frame on) ---")
        print(f"board envelope: X {bb[0]:.1f}..{bb[3]:.1f}  Y {bb[1]:.1f}..{bb[4]:.1f}  Z {bb[2]:.1f}..{bb[5]:.1f}")
        print(f"overlap board/body  {res['board_vs_body']:.2f} mm3   (must be 0; the nuts sit on the board, not the case)")
        print(f"overlap board/frame {res['board_vs_frame']:.2f} mm3   (must be 0)")
        print(f"camera-cable zones vs board/body/frame: {res['cables_vs_board']:.2f} / {res['cables_vs_body']:.2f} / "
              f"{res['cables_vs_frame']:.2f} mm3 (all must be 0: nothing blocks the cables)")
        print(f"smallest gap board-body {res['gap_board_body']:.2f} mm, board-frame {res['gap_board_frame']:.2f} mm")
        names = ["pcb", "usb_c", "hdmi_0", "power_button", "microsd_card", "ethernet", "usb_upper",
                 "heatsink_fin", "sensor_wires", "csi_0", "csi_1", "port_pins"]
        names += [n for n in ("hat_pcb", "hat_heatsink", "hat_push_pin", "hat_gpio_pins", "pcie_ribbon") if n in res["gaps"]]
        frame_gap = {n: s.min_gap(frame, 40.0) for n, s in by_name.items()}
        for n in names:
            print(f"   {n:15s} nearest case surface {res['gaps'][n]:.2f} mm, nearest frame surface {frame_gap[n]:.2f} mm")
    return res


def check_frame(body, frame):
    seated = (frame ^ body).volume()
    lifted = [p for p in (frame.translate([0, -1.0, 0]) ^ body).decompose() if p.volume() > 1e-3]
    pushed = [(frame.translate([dx, 0, dz]) ^ body).volume() for dx, dz in ((0.6, 0), (-0.6, 0), (0, 0.6), (0, -0.6))]
    print("--- middle frame on the rim ---")
    print(f"seated: overlap {seated:.2f} mm3 (flat rim contact only; V3/V4 had the same)")
    print(f"lifted 1 mm: {len(lifted)} catch points hit the wall (5 snap clips + 2 side tabs = frame is locked on)")
    print(f"pushed 0.6 mm sideways each way: overlap {min(pushed):.1f}..{max(pushed):.1f} mm3 (> 0 = located)")


def check_insertion(body):
    """The Pi (microSD card fitted) lowered straight down from above the rim onto the posts."""
    board = pm.union(pm.build_board())
    worst = max((board.translate([0, -lift, 0]) ^ body).volume() for lift in np.arange(60.0, -0.01, -1.0))
    print(f"insertion from the top, card fitted: worst overlap while lowering {worst:.2f} mm3 (must be 0)")
    return worst


def check_prongs(body):
    if PRONG_WALL == "port":
        body = turn(body)                     # same check as V4, with the port wall turned onto the back wall
    yc, zc = prong_axis()
    clear = [a for a in range(0, 181, 5) if (j_buckle_prongs(a) ^ body).volume() < 0.01]
    worst = max((j_buckle_prongs(a) ^ body).volume() for a in range(0, 91, 10))
    print("--- harness prongs (as V4) ---")
    print(f"J-buckle swung from straight down to toward the chest: worst overlap {worst:.2f} mm3 (must be 0); "
          f"free from {min(clear)} to {max(clear)} degrees")


if __name__ == "__main__":
    body = build()
    frame = frame_in_place()
    v3.save_stl(body, OUT, header=b"Case body Pi5")
    v3.save_stl(print_ready(body), OUT_PRINT, header=b"Case body Pi5 print ready")
    v3.save_stl(pm.union(pm.build_board()), OUT_BOARD, header=b"Raspberry Pi 5 (simulation)")
    v3.save_stl(print_ready(fit_test(body)), OUT_TEST, header=b"Case body Pi5 fit test")
    bb = np.asarray(body.bounding_box())
    print(f"wrote {OUT.name} + print-ready copy, board simulation, fit test")
    print(f"outer size {bb[3]-bb[0]:.1f} x {bb[5]-bb[2]:.1f} x {bb[4]-bb[1]:.1f} mm (V4 70.0 tall, V3 30.6); "
          f"inner depth rim->floor {FLOOR_IN_Y - v3.RIM_Y:.1f} mm")
    print(f"volume {body.volume()/1000:.1f} cm3 (~{body.volume()/1000*1.27*0.6:.0f} g in PETG at typical infill)")
    print("floor screw holes (X, Z):", [(round(x, 1), round(z, 1)) for x, z in pm.hole_xz()])
    print(f"screws: plastic under the board {FLOOR_T - CBORE_DEPTH + pm.POST_H:.1f} mm + PCB {pm.PCB_T} "
          + ("-> M2.5 x 12 from below into the AI HAT's 16 mm spacers" if pm.WITH_AI_HAT
             else "+ nut 2.0 -> M2.5 x 10 (flush) or x 12"))
    check_fit(body, frame)
    check_frame(body, frame)
    check_insertion(body)
    check_prongs(body)
    print(f"fit test volume {fit_test(body).volume()/1000:.1f} cm3")
