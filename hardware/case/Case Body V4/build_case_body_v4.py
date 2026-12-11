"""
Ershad wearable - case BODY, version 4: Jetson Nano + Waveshare UPS Power Module (B).

The battery module under the Jetson makes the electronics ~57 mm tall, so the
30 mm V3 body no longer closes. V4 is a deeper body that keeps the V3 RIM
exactly as it is (same outline, same snap-clip windows, same tab notches), so
the middle frame and the top sensor plate fit unchanged.

What is different from V3
  1. Depth. The stack measures 65 mm from the underside of its acrylic plate to
     the top of the heatsink. All of it sits BELOW the rim (4 mm of air under
     the middle frame's deck, room for the sensor plug's wires), so the heatsink
     no longer has to line up with the frame window. Outer height 70 mm (V3: 30.6).
  2. The stack is SCREWED to the floor, with its acrylic plate left on: take the
     four M2.5 screws out of the acrylic, drop the stack in (the plate lies flat
     on the floor), and fit the screws from outside, through the case floor and
     the acrylic into the brass standoffs. The heads are recessed 2 mm, which
     leaves a 1 mm seat, so a screw reaches 1 mm less far into its standoff
     than before: if the originals no longer bite, use M2.5 x 8.
     (stack_model.ACRYLIC = False builds the version without the plate: 2 mm
     pads and a full 3 mm seat instead.)
     Nothing can slide when a plug is pushed in or pulled.
  2b. Harness mount: two GoPro-style prongs on the BACK wall (the wall opposite
     the ports, which is the bottom when the unit is worn), at floor level so
     they print flat on the bed. They mesh with the three prongs of the chest
     harness's J-buckle and its long thumbscrew goes through all five, exactly
     as it would hold an action camera. A solid block inside the case backs the
     wall there. (The kit's 1/4" adapter is not used: its screw sticks out only
     ~3.5 mm, too little for a printed thread. MOUNT_KIND = "thread" still
     builds that version.)
  2c. Tie-back tabs: two flat tabs with a strap slot on the port wall (the top
     when worn), also at floor level. The unit is heavy and its weight sits in
     front of the single joint at the bottom, so on its own it would lean
     forward. A velcro strap, zip tie or cord from each tab around the harness's
     shoulder strap behind it holds the top of the case against the chest.
  3. Orientation (fixed by the screw pattern, cannot be assembled wrong):
       ports (HDMI, USB, Ethernet)  -> port wall (+Z), one wide opening
       8.4V charger jack            -> port wall, lower corner on the switch side
       ON/OFF switch + BOOT button  -> -X short wall, recessed finger window
       camera ribbon                -> +X short wall (frame notch, as in V3)
  4. Vent slots beside the Jetson and beside the cells.
  5. V3's rib and back stop are gone (the screws locate the stack now).

Assembly (from the top): take the 4 screws out of the acrylic, hold the stack ~2 mm toward
the +X wall, lower it straight in (the switch lever travels down a groove in the
-X wall, the connectors come down through the port opening), slide it toward the
switch wall until the holes line up, and fit the four screws from underneath.
Then clip the middle frame onto the rim.

The fit test print (Nov 16) confirmed the switch, BOOT and charger-jack
positions and corrected the stack model; see stack_model.py.

Coordinates: see stack_model.py. Every stack dimension lives there; the ones
marked MEASURE should be confirmed on the real stack before printing.

Run:  python build_case_body_v4.py    (needs: pip install manifold3d numpy)
"""
import struct
import sys
from pathlib import Path

import numpy as np
import manifold3d as m3

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "Case Body V3"))
import build_case_body as v3          # noqa: E402  (rim geometry, clip windows, STL helpers)
import build_middle_frame as v3frame  # noqa: E402  (only to check the frame still fits)
import stack_model as st              # noqa: E402

OUT = HERE / "Case Body V4.stl"
OUT_PRINT = HERE / "Case Body V4 - print ready.stl"
OUT_STACK = HERE / "Stack simulation (Jetson + UPS).stl"
OUT_TEST = HERE / "Fit test V4 - print ready.stl"

# ----------------------------- PARAMETERS ------------------------------------
Y_CUT = 53.0                 # V3 geometry is kept above this (rim, clip windows, tab notches)
INNER_Z_BACK = v3.INNER_Z_BACK                      # 4.44
INNER_Z_PORT = st.PORT_WALL_IN_Z                    # 96.3: port wall thinned to its 4.3 mm outer layer
FLOOR_T = 3.0
FLOOR_IN_Y = st.Y_FLOOR                             # inner floor (the acrylic plate, or the pads, sit on it)
FLOOR_OUT_Y = FLOOR_IN_Y + FLOOR_T                  # outer floor (print bed side)
BOTTOM_CHAMFER = 1.2

# floor screws (the UPS module's own M2.5 screws, from outside)
PAD_D = 9.0
SCREW_D = 3.0                # M2.5 clearance
CBORE_D = 6.2                # pan head ~4.5..5 mm
SEAT_T = 1.0 if st.ACRYLIC else 3.0     # plastic left under each screw head
CBORE_DEPTH = FLOOR_T + st.PAD_H - SEAT_T

# harness mount on the back wall: "prongs" (GoPro-style, for the J-buckle), "thread" (1/4"-20) or None
MOUNT_KIND = "prongs"
MOUNT_THREAD = MOUNT_KIND is not None    # (kept name) a mount of either kind: solid block + no vents there
PRONG_T = 2.9                            # prong thickness (the J-buckle's slots are 3.2 mm)
PRONG_GAP = 3.3                          # between the two prongs (the J-buckle's middle prong is 3.0 mm)
PRONG_R = 7.5                            # rounded end; prongs are 15 mm tall
PRONG_HOLE_D = 5.3                       # M5 thumbscrew
PRONG_REACH = 20.0                       # hole centre below the wall face: the J-buckle's body, which rises toward
                                         # the chest plate behind the case, must clear the case's bottom corner
PRONG_PAD = 9.0                          # solid root joining the two prongs for this far out from the wall

# tie-back tabs on the port wall (top when worn), flat on the bed like the prongs
TIE_TABS = True
TAB_X = (v3.BODY_CX - 32.5, v3.BODY_CX + 32.5)   # tab centres, clear of the rounded corners
TAB_W, TAB_LEN, TAB_T = 30.0, 15.0, 5.0          # width, reach beyond the wall, thickness
TAB_SLOT_W, TAB_SLOT_H = 22.0, 5.0               # takes a 20 mm velcro strap, zip ties or cord
MOUNT_X = 3.0                            # under the middle of the stack (its centre of mass)
MOUNT_FROM_FLOOR = 11.0                  # thread axis above the OUTER face of the floor
MOUNT_Y = FLOOR_OUT_Y - MOUNT_FROM_FLOOR
MOUNT_BLOCK_W = 24.0                     # block width along X
MOUNT_BLOCK_H = 22.0                     # block height above the outer floor face
MOUNT_BLOCK_Z1 = st.Z_UPS_BACK - 1.2     # block ends 1.2 mm short of the boards
BACK_OUT_Z = 0.64                        # outer face of the back wall
THREAD_PITCH = 25.4 / 20
THREAD_MAJOR_D, THREAD_MINOR_D = 6.35, 4.98
THREAD_CLEAR = 0.25                      # radial clearance for a thread printed lying down
SCREW_LEN = 5.0                          # how far a tripod screw normally sticks out (4.5..5.5 mm)

# port wall: one opening for all Jetson connectors, from the rim down
OPEN_X1 = 55.5                                      # +X corner post as in V3; the -X edge follows the jack window
OPEN_BOTTOM_Y = st.Y_J_TOP + 5.0                    # 5 mm below the Jetson PCB top: room for plug bodies
                                                    # (V3, tuned on the real board, used 3.8 mm)
# 8.4V charger jack (under the UPS board, front edge): window below the opening
JACK_WIN_W = 11.0                                   # fit test: the jack is small (8.5 x 6 mm)
JACK_WIN_BOTTOM_Y = st.Y_UPS_BOT + 9.0              # jack axis is ~3 mm below the PCB; plug body ~8 mm
OPEN_X0 = st.X_JACK - JACK_WIN_W / 2                # opening starts flush with the jack window: no overhang above it

# -X wall: finger window for the ON/OFF switch and the BOOT button
SW_WIN_Z0 = st.Z_UPS_BACK + 6.1                     # exactly the window of the fit test print, which framed
SW_WIN_Z1 = st.Z_UPS_BACK + 33.9                    # the switch and BOOT with ~3 mm to spare at each end
SW_WIN_Y0 = st.Y_UPS_TOP - 1.5                      # fit test: switch and BOOT hang BELOW the UPS PCB
SW_WIN_Y1 = st.Y_UPS_BOT + 7.5                      # lever bottom is 5.1 mm below the PCB
SW_WIN_CORNER = 3.0                                 # chamfered top corners: shorter bridge (the test one sagged)
SW_FLARE = 2.5                                      # 45 deg flare on the outside so a fingertip gets in
# groove on the inside of the -X wall: the switch lever slides down it during assembly
GROOVE_DEPTH = 3.0
GROOVE_HALF_W = 7.0                                 # covers the lever in either position, +1.5 mm
INSERT_SHIFT_X = 2.0                                # how far toward +X the stack is held while it is lowered

# vents (vertical slots; their 3.5 mm tops bridge without supports)
VENT_W = 3.5
VENT_UP_Y = (56.0, st.Y_J_TOP - 2.0)                # beside the Jetson
VENT_LOW_Y = (st.Y_UPS_BOT + 3.5, st.Y_SEAT - 2.5)  # beside the cells
VENT_BACK_X = np.arange(-38.0, 48.1, 9.5)
VENT_SIDE_Z = np.arange(14.0, 86.1, 9.0)
VENT_PORT_X = np.arange(-24.0, 50.1, 9.5)           # port wall, lower row only (clear of the jack window)
EMBED = 0.5
# ------------------------------------------------------------------------------

box = v3.box
BACK = [[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]]      # (x, zb, -y) -> (x, y, zb)
FWD = [[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0]]       # (x, y, zb) -> (x, zb, -y)


def prism(cs, y0, y1):
    """Extrude a CrossSection given in (X, Zbody) from body Y = y0 down to y1."""
    return m3.Manifold.extrude(cs, y1 - y0).translate([0, 0, -y1]).transform(BACK)


def rect(x0, x1, z0, z1):
    return m3.CrossSection.square([x1 - x0, z1 - z0]).translate([x0, z0])


def cyl_y(d, y0, y1, x, z, seg=48):
    return st.cyl_y(d, y0, y1, x, z, seg)


def prong_axis():
    """(Y, Z) of the thumbscrew axis; it runs along X."""
    return FLOOR_OUT_Y - PRONG_R, BACK_OUT_Z - PRONG_REACH


def prongs():
    """Two GoPro-style prongs standing on the print bed, sticking out of the back wall, plus a pad."""
    yc, zc = prong_axis()
    y_bed, y_top, z_root = FLOOR_OUT_Y, FLOOR_OUT_Y - 2 * PRONG_R, BACK_OUT_Z + 2.0     # root sunk 2 mm into the wall
    k = PRONG_R * np.sin(np.pi / 4)
    pts = [(z_root, y_bed), (zc - (k - (PRONG_R - k)), y_bed)]                         # flat on the bed, then 45 deg up
    pts += [(zc - PRONG_R * np.cos(a), yc - PRONG_R * np.sin(a)) for a in np.linspace(-np.pi / 4, np.pi / 2, 28)]
    pts += [(z_root, y_top)]
    area = 0.5 * sum(p[0] * q[1] - q[0] * p[1] for p, q in zip(pts, pts[1:] + pts[:1]))
    if area < 0:
        pts = pts[::-1]
    side = m3.Manifold.extrude(m3.CrossSection([pts]), PRONG_T)        # profile in (Z, Y), thickness along local z
    side = side.transform([[0, 0, -1, 0], [0, 1, 0, 0], [1, 0, 0, 0]])                 # local z -> -X (a rotation)
    out = m3.Manifold()
    for x_hi in (MOUNT_X - PRONG_GAP / 2, MOUNT_X + PRONG_GAP / 2 + PRONG_T):
        out += side.translate([x_hi, 0, 0])
    half = PRONG_GAP / 2 + PRONG_T + 2.5
    out += box(MOUNT_X - half, MOUNT_X + half, y_top, y_bed, BACK_OUT_Z - PRONG_PAD, z_root)
    out -= m3.Manifold.cylinder(40, PRONG_HOLE_D / 2, PRONG_HOLE_D / 2, 40).rotate([0, 90, 0]).translate([MOUNT_X - 20, yc, zc])
    return out


def j_buckle_prongs(angle_deg):
    """Model of the J-buckle's three prongs (3.0 mm, 3.2 mm apart) on the thumbscrew axis, with their arm
    leaving the pivot at angle_deg: 0 = straight down (away from the case), 90 = toward the chest."""
    yc, zc = prong_axis()
    a = np.radians(angle_deg)
    d = np.array([np.sin(a), -np.cos(a)])                             # (dY, dZ) direction of the arm
    out = m3.Manifold()
    for x0 in (MOUNT_X - 7.7, MOUNT_X - 1.5, MOUNT_X + 4.7):
        disc = m3.Manifold.cylinder(3.0, PRONG_R, PRONG_R, 40).rotate([0, 90, 0]).translate([x0, yc, zc])
        far = m3.Manifold.cylinder(3.0, PRONG_R, PRONG_R, 40).rotate([0, 90, 0]).translate(
            [x0, yc + 14 * d[0], zc + 14 * d[1]])
        out += m3.Manifold.batch_hull([disc, far])
    return out


def check_prongs(body):
    yc, zc = prong_axis()
    clear = [a for a in range(0, 181, 5) if (j_buckle_prongs(a) ^ body).volume() < 0.01]
    worst = max((j_buckle_prongs(a) ^ body).volume() for a in range(0, 91, 10))
    knob = m3.Manifold.cylinder(14, 9.5, 9.5, 40).rotate([0, 90, 0]).translate([MOUNT_X - 26, yc, zc])
    print("--- harness prongs (GoPro style, on the back wall) ---")
    print(f"two prongs {PRONG_T} mm thick, {PRONG_GAP} mm apart, {2 * PRONG_R:.0f} mm tall, hole {PRONG_HOLE_D} mm; "
          f"thumbscrew axis {PRONG_R:.1f} mm above the outer floor face and {PRONG_REACH} mm below the back wall")
    print(f"model J-buckle prongs swung from straight down to toward the chest: worst overlap {worst:.2f} mm3 (must be 0); "
          f"thumbscrew knob vs case: overlap {(knob ^ body).volume():.2f} mm3, gap {knob.min_gap(body, 30):.1f} mm")
    print(f"the J-buckle can come in from any angle between {min(clear)} and {max(clear)} degrees "
          f"(0 = from straight below, 90 = from the chest side, 180 = from above)")
    return worst


def thread_solid(z0, z1, clear):
    """1/4"-20 UNC right-hand thread along Z at the mount point, as a solid: an off-centre circle
    swept in a helix. clear > 0 gives the (slightly larger) hole to cut; clear = 0 gives the screw."""
    r_hi = THREAD_MAJOR_D / 2 + clear                  # crests
    r_lo = THREAD_MINOR_D / 2 + 0.75 * clear           # roots
    r, e = (r_hi + r_lo) / 2, (r_hi - r_lo) / 2
    h = z1 - z0
    cs = m3.CrossSection.circle(r, 48).translate([e, 0.0])
    t = m3.Manifold.extrude(cs, h, int(h / 0.1), 360.0 * h / THREAD_PITCH)      # positive twist = right-hand
    return t.translate([MOUNT_X, MOUNT_Y, z0])


def check_thread(body):
    """A model tripod screw, SCREW_LEN long, screwed in from outside the back wall."""
    full = thread_solid(BACK_OUT_Z - 0.5, MOUNT_BLOCK_Z1 + 0.5, 0.0)
    screw = full ^ box(-200, 200, -200, 300, BACK_OUT_Z - 0.5, BACK_OUT_Z + SCREW_LEN)
    seated = (screw ^ body).volume()
    pulled = (screw.translate([0, 0, -THREAD_PITCH / 2]) ^ body).volume()
    depth = MOUNT_BLOCK_Z1 - BACK_OUT_Z
    print("--- harness thread (1/4\"-20, in the back wall) ---")
    print(f"thread depth {depth:.1f} mm = {depth / THREAD_PITCH:.1f} turns; axis {MOUNT_FROM_FLOOR:.0f} mm above the "
          f"outer floor face; a {SCREW_LEN:.0f} mm screw uses {SCREW_LEN / THREAD_PITCH:.1f} turns; "
          f"a screw up to {depth:.0f} mm long stays inside the block")
    print(f"model screw screwed in: overlap {seated:.2f} mm3 (must be 0); pulled straight out by half a turn's "
          f"pitch: overlap {pulled:.1f} mm3 (> 0 = the thread holds it)")
    return seated, pulled


def build():
    # ---- upper part: V3's rim zone, unchanged (no rib, no back stop) ----
    v3.RIB_ENABLED = False
    v3.BACK_STOP_ENABLED = False
    old = v3.build()
    upper = old ^ box(-200, 200, v3.RIM_Y - 5, Y_CUT, -200, 300)

    # ---- lower part: clean shell with the same outline ----
    outline = old.transform(FWD).slice(-56.0).hull()                 # outer rounded rectangle
    cavity = rect(v3.INNER_X_MIN, v3.INNER_X_MAX, INNER_Z_BACK, INNER_Z_PORT)
    shell = prism(outline - cavity, Y_CUT - 0.01, FLOOR_IN_Y + 0.01)
    floor = m3.Manifold.batch_hull([
        prism(outline, FLOOR_IN_Y, FLOOR_OUT_Y - BOTTOM_CHAMFER),
        prism(outline.offset(-BOTTOM_CHAMFER, m3.JoinType.Round), FLOOR_OUT_Y - 0.01, FLOOR_OUT_Y),
    ])
    body = upper + shell + floor

    # ---- port wall ----
    # thin it to the outer 4.3 mm layer over the whole inner width (V3 did this only in the opening)
    body -= box(v3.INNER_X_MIN, v3.INNER_X_MAX, v3.RIM_Y - 1, FLOOR_IN_Y, 94.0, INNER_Z_PORT)
    body -= box(OPEN_X0, OPEN_X1, v3.RIM_Y - 1, OPEN_BOTTOM_Y, 93.5, v3.PORT_WALL_OUT_Z + 1)
    body -= box(st.X_JACK - JACK_WIN_W / 2, st.X_JACK + JACK_WIN_W / 2, OPEN_BOTTOM_Y - 0.01, JACK_WIN_BOTTOM_Y,
                93.5, v3.PORT_WALL_OUT_Z + 1)

    # ---- switch / BOOT window in the -X wall, flared on the outside ----
    xo = -53.0                                                      # outer face of the -X wall
    def window(x0, x1, grow):
        """Window profile (top corners chamfered) between X = x0 and x1, enlarged by `grow` at the
        sides and the bottom. The top edge is not flared: with the lever groove just above it on the
        inside, a flare there would leave a paper-thin lip."""
        c = SW_WIN_CORNER
        return [box(x0, x1, SW_WIN_Y0 + c, SW_WIN_Y1 + grow, SW_WIN_Z0 - grow, SW_WIN_Z1 + grow),
                box(x0, x1, SW_WIN_Y0, SW_WIN_Y0 + c, SW_WIN_Z0 + c - grow, SW_WIN_Z1 - c + grow)]

    f = SW_FLARE
    body -= m3.Manifold.batch_hull(window(xo - 1, v3.INNER_X_MIN + 0.01, 0.0))
    body -= m3.Manifold.batch_hull(window(xo - 0.02, xo - 0.01, f) + window(xo + f, xo + f + 0.01, 0.0))
    body -= box(v3.INNER_X_MIN - GROOVE_DEPTH, v3.INNER_X_MIN + 0.01, v3.RIM_Y - 1, SW_WIN_Y0 + 0.01,
                st.Z_SWITCH - GROOVE_HALF_W, st.Z_SWITCH + GROOVE_HALF_W)

    # ---- vents ----
    hw = VENT_W / 2
    for y0, y1 in (VENT_UP_Y, VENT_LOW_Y):
        for x in VENT_BACK_X:
            if MOUNT_THREAD and abs(x - MOUNT_X) < 14.5 and y1 > FLOOR_OUT_Y - MOUNT_BLOCK_H - 3:
                continue                                            # the adapter seats here, on solid wall
            body -= box(x - hw, x + hw, y0, y1, -1, INNER_Z_BACK + EMBED)
        for z in VENT_SIDE_Z:
            ya = y0                                                 # -X wall: stay clear of the switch window
            if SW_WIN_Z0 - 5 < z < SW_WIN_Z1 + 5 and y1 > SW_WIN_Y0 - SW_FLARE:
                ya = max(y0, SW_WIN_Y1 + SW_FLARE + 1.5)
            if y1 - ya > 4.0:
                body -= box(-54, v3.INNER_X_MIN + EMBED, ya, y1, z - hw, z + hw)
            body -= box(v3.INNER_X_MAX - EMBED, 63, y0, y1, z - hw, z + hw)
    for x in VENT_PORT_X:
        body -= box(x - hw, x + hw, VENT_LOW_Y[0], VENT_LOW_Y[1], INNER_Z_PORT - EMBED, v3.PORT_WALL_OUT_Z + 1)

    # ---- floor: pads, screw holes, recessed heads ----
    if st.PAD_H > 0:
        for x, z in st.hole_xz():
            body += cyl_y(PAD_D, st.Y_STACK_BOT, FLOOR_IN_Y + EMBED, x, z)
    if MOUNT_THREAD:
        body += box(MOUNT_X - MOUNT_BLOCK_W / 2, MOUNT_X + MOUNT_BLOCK_W / 2, FLOOR_OUT_Y - MOUNT_BLOCK_H,
                    FLOOR_IN_Y + EMBED, INNER_Z_BACK - EMBED, MOUNT_BLOCK_Z1)
    if MOUNT_KIND == "thread":
        body -= thread_solid(BACK_OUT_Z - 0.5, MOUNT_BLOCK_Z1 + 0.5, THREAD_CLEAR)
        body -= m3.Manifold.cylinder(1.0, 4.3, THREAD_MAJOR_D / 2 + 0.1, 48).translate(
            [MOUNT_X, MOUNT_Y, BACK_OUT_Z - 0.01])                                       # lead-in
    if MOUNT_KIND == "prongs":
        body += prongs()
    if TIE_TABS:
        zw, y0, y1 = v3.PORT_WALL_OUT_Z, FLOOR_OUT_Y - TAB_T, FLOOR_OUT_Y
        for xc in TAB_X:
            x0, x1 = xc - TAB_W / 2, xc + TAB_W / 2
            tab = m3.Manifold.batch_hull([box(x0, x1, y0, y1, zw - 2.0, zw + 1.0),
                                          cyl_y(10.0, y0, y1, x0 + 5.0, zw + TAB_LEN - 5.0),
                                          cyl_y(10.0, y0, y1, x1 - 5.0, zw + TAB_LEN - 5.0)])
            tab -= box(xc - TAB_SLOT_W / 2, xc + TAB_SLOT_W / 2, y0 - 1, y1 + 1, zw + 4.5, zw + 4.5 + TAB_SLOT_H)
            body += tab
    for x, z in st.hole_xz():
        body -= cyl_y(SCREW_D, st.Y_SEAT - 1, FLOOR_OUT_Y + 1, x, z, seg=32)
        body -= cyl_y(CBORE_D, FLOOR_OUT_Y - CBORE_DEPTH, FLOOR_OUT_Y + 1, x, z)

    assert body.status() == m3.Error.NoError, body.status()
    assert len(body.decompose()) == 1, "body fell into several pieces"
    return body


def print_ready(solid):
    """Outer floor on the bed (Z = 0), open rim up."""
    r = solid.transform([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, FLOOR_OUT_Y]])
    lo = np.asarray(r.bounding_box())[:3]
    return r.translate([-lo[0], -lo[1], -lo[2]])


def fit_test(body, quick=True):
    """Test print, cut out of the real body so every feature is where the full print has it.
    quick=True : only the switch-side strip - two of the four screw pads, the switch/BOOT window
                 and the charger-jack corner (about a third of the plastic of the full test).
    quick=False: the whole floor border with all four pads and a low wall all round as well."""
    bottom = FLOOR_OUT_Y + 1
    low = box(-200, 200, VENT_LOW_Y[1], bottom, -200, 300)      # up to the bottom of the vent slots
    sw = box(-200, v3.INNER_X_MIN + 0.01, VENT_UP_Y[1] + 0.8, bottom, SW_WIN_Z0 - 6.0, SW_WIN_Z1 + 6.0)
    x_jack_end = st.X_JACK + JACK_WIN_W / 2 + 6.0
    jack = box(-200, x_jack_end, OPEN_BOTTOM_Y - 4.0, bottom, 81.0, 300)
    test = body ^ (low + sw + jack)
    if quick:
        test ^= box(-200, x_jack_end, -200, 300, -200, 300)
    else:
        xs = sorted({x for x, _ in st.hole_xz()})
        zs = sorted({z for _, z in st.hole_xz()})
        test -= box(xs[0] + 8, xs[1] - 8, FLOOR_IN_Y - 1, bottom, zs[0] + 8, zs[1] - 8)   # open floor
    assert test.status() == m3.Error.NoError and len(test.decompose()) == 1
    return test


def frame_in_place():
    return v3frame.to_body(v3frame.build())


def check_fit(body, verbose=True):
    """Simulate the assembled stack inside the body, with the middle frame on."""
    parts = st.build_stack()
    stack = st.union(parts)
    frame = frame_in_place()
    res = {
        "stack_vs_body_mm3": (stack ^ body).volume(),
        "stack_vs_frame_mm3": (stack ^ frame).volume(),
        "frame_vs_body_mm3": (frame ^ body).volume(),
        "gap_stack_body": stack.min_gap(body, 20.0),
        "gap_stack_frame": stack.min_gap(frame, 20.0),
    }
    by_name = {}
    for name, solid, _ in parts:
        by_name[name] = by_name[name] + solid if name in by_name else solid
    res["gaps"] = {n: s.min_gap(body, 20.0) for n, s in by_name.items()}
    if verbose:
        sb = np.asarray(stack.bounding_box())
        print("--- fit simulation (stack screwed in place, middle frame on) ---")
        print(f"stack envelope: X {sb[0]:.1f}..{sb[3]:.1f}  Y {sb[1]:.1f}..{sb[4]:.1f}  Z {sb[2]:.1f}..{sb[5]:.1f}")
        print(f"overlap stack/body  {res['stack_vs_body_mm3']:.2f} mm3   (must be 0)")
        print(f"overlap stack/frame {res['stack_vs_frame_mm3']:.2f} mm3   (must be 0)")
        print(f"overlap frame/body  {res['frame_vs_body_mm3']:.2f} mm3   (V3 had the same rim contact)")
        print(f"smallest gap stack-body  {res['gap_stack_body']:.2f} mm")
        print(f"smallest gap stack-frame {res['gap_stack_frame']:.2f} mm")
        for n in (("acrylic",) if st.ACRYLIC else ()) + ("ups_pcb", "jetson_pcb", "switch_lever", "boot_button", "jack_8v4", "battery_holder", "cell",
                  "heatsink_fin", "hdmi_dp", "usb_1", "ethernet", "micro_usb", "dc_jack", "sensor_plug"):
            print(f"   {n:15s} nearest case surface {res['gaps'][n]:.2f} mm")
    return res


def check_frame(body):
    """Does the middle frame (the file that was printed) sit on this body and lock?"""
    frame = frame_in_place()
    seated = (frame ^ body).volume()
    lifted = [p for p in (frame.translate([0, -1.0, 0]) ^ body).decompose() if p.volume() > 1e-3]
    pushed = [(frame.translate([dx, 0, dz]) ^ body).volume() for dx, dz in ((0.6, 0), (-0.6, 0), (0, 0.6), (0, -0.6))]
    print("--- middle frame on the rim ---")
    print(f"seated: overlap {seated:.2f} mm3 (flat rim contact only; V3 had the same)")
    print(f"lifted 1 mm: {len(lifted)} catch points hit the wall (5 snap clips + 2 side tabs = frame is locked on)")
    print(f"pushed 0.6 mm sideways in each direction: overlap {min(pushed):.1f}..{max(pushed):.1f} mm3 "
          f"(> 0 everywhere = the clips and tabs locate it)")
    return seated, len(lifted)


def check_insertion(body):
    """Top-down assembly: the stack is held INSERT_SHIFT_X toward the +X wall, lowered from above the rim
    to its seat, then slid toward the switch wall."""
    stack = st.union(st.build_stack())
    dx = INSERT_SHIFT_X
    worst = max((stack.translate([dx, -lift, 0]) ^ body).volume() for lift in np.arange(80.0, -0.01, -2.0))
    slide = max((stack.translate([dx * t, 0, 0]) ^ body).volume() for t in np.linspace(1, 0, 9))
    print(f"insertion from the top: stack held {dx:.1f} mm toward +X; worst overlap while lowering {worst:.2f} mm3, "
          f"while sliding to the switch wall {slide:.2f} mm3 (both must be 0)")
    return worst, slide


if __name__ == "__main__":
    body = build()
    v3.save_stl(body, OUT, header=b"Ershad case body V4")
    v3.save_stl(print_ready(body), OUT_PRINT, header=b"Ershad case body V4 print ready")
    v3.save_stl(st.union(st.build_stack()), OUT_STACK, header=b"Jetson + UPS stack (simulation)")
    v3.save_stl(print_ready(fit_test(body)), OUT_TEST, header=b"Ershad case body V4 fit test")
    bb = np.asarray(body.bounding_box())
    print(f"wrote {OUT.name} + print-ready copy")
    print(f"stack in the model: {st.STACK_H:.1f} mm from the underside of the acrylic to the top of the heatsink")
    print(f"outer size {bb[3]-bb[0]:.1f} x {bb[5]-bb[2]:.1f} x {bb[4]-bb[1]:.1f} mm (V3 was 30.6 mm tall); "
          f"inner depth rim->floor {FLOOR_IN_Y - v3.RIM_Y:.1f} mm")
    print(f"volume {body.volume()/1000:.1f} cm3 (~{body.volume()/1000*1.27*0.6:.0f} g in PETG at typical infill)")
    print("floor screw holes (X, Z):", [(round(x, 1), round(z, 1)) for x, z in st.hole_xz()])
    print(f"switch window Z {SW_WIN_Z0:.1f}..{SW_WIN_Z1:.1f}, Y {SW_WIN_Y0:.1f}..{SW_WIN_Y1:.1f}; "
          f"jack window X {st.X_JACK - JACK_WIN_W/2:.1f}..{st.X_JACK + JACK_WIN_W/2:.1f} down to Y {JACK_WIN_BOTTOM_Y:.1f}")
    check_fit(body)
    check_frame(body)
    check_insertion(body)
    if MOUNT_KIND == "thread":
        check_thread(body)
    if MOUNT_KIND == "prongs":
        check_prongs(body)
