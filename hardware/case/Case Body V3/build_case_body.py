"""
Ershad wearable - Jetson Nano case BODY, version 3.

Starts from the existing body mesh ("3D Model 4/3D Model/Case Top.stl", which
despite its name is the box the Jetson sits in) and only ADDS or CUTS features,
so the vents and port opening stay exactly as printed.

Goal: no super glue anywhere. Everything is held by screws and nuts.

Changes vs. the original:
  1. Port-side clearances: the original inner "fence" left only a 4.3 mm slot
     for the barrel jack (plug body ~10 mm), so the wall/ledge had to be cut by
     hand. A 15 mm channel is opened around the jack, the opening is lowered
     under the USB port that holds the TP-Link dongle, and a rib on the jack-side
     wall stops the board sliding into the corner.
  2. Four corner ears at the rim, matching the M3 holes of the middle frame and
     the top sensor plate. Each ear holds an M3 nut in a press-fit hex pocket,
     so ONE screw clamps all three layers: top plate -> middle frame -> body.
     (Stack = 5 mm plate + 8.3 mm frame + nut -> M3 x 16 screws.)
  3. Screw posts for the Jetson's own mounting holes (removable, no glue).
     DISABLED until the hole positions are measured on the real board.
  4. Two lanyard loops on the outside of the port-side wall, flush with the
     outer floor (print flat on the bed, no supports).

Coordinates are the original model's (mm):
  X = width  (115, -53 .. 62)
  Y = height (31,  open rim at 40.56, outer floor face at 71.19, inner floor 68.2)
  Z = depth  (100, wall with small round hole at Z 0.6..4.4,
                   port wall at Z 94.3..100.6)
  Plates (Circle V2) are centered on body X=4.5, Z=50.64.

Run:  python build_case_body.py     (needs: pip install manifold3d numpy)
Every value you may need to change after measuring is in PARAMETERS.
"""
import struct
from pathlib import Path

import numpy as np
import manifold3d as m3

HERE = Path(__file__).resolve().parent
SRC = Path.home() / "Desktop" / "3D Model 4" / "3D Model" / "Case Top.stl"
OUT = HERE / "Case Body V3.stl"
OUT_PRINT = HERE / "Case Body V3 - print ready.stl"

# ----------------------------- PARAMETERS ------------------------------------
# Measured from the original meshes (do not change unless the sources change)
INNER_X_MIN, INNER_X_MAX = -47.85, 57.10   # inner faces of the two short walls
FLOOR_IN_Y = 68.20                         # inner floor surface
FLOOR_OUT_Y = 71.19                        # outer floor surface (print bed side)
RIM_Y = 40.56                              # open rim, where the middle frame sits
PORT_WALL_IN_Z, PORT_WALL_OUT_Z = 94.25, 100.64
BODY_CX, BODY_CZ = 4.50, 50.64             # center of the 115 x 100 outline
FRAME_HOLE_DX, FRAME_HOLE_DZ = 55.75, 49.20  # plate corner holes, from center

# 1. Port-side clearances (derived from the original mesh + photos)
#    The inner "fence" of the port wall leaves only a 4.3 mm slot (X 47.7..52)
#    for the barrel jack, but the plug body is ~10 mm wide. Open a 15 mm wide
#    channel from the rim down to the existing opening bottom (Y 61.4) through
#    the whole wall, removing the fence post at X 44.5..47.7.
JACK_CH_X0, JACK_CH_X1 = 40.5, 55.5   # covers a jack center anywhere in 45.5..50.5
OPEN_BOTTOM_Y = 61.42                 # existing bottom of the port opening (PCB top level)
#    TP-Link dongle in the lower USB of the 2nd USB stack: lower the opening
#    bottom there so the dongle body has room below the port.
DONGLE_X0, DONGLE_X1 = -19.0, 2.5
DONGLE_BOTTOM_Y = 64.5                # leaves 3.7 mm of wall above the inner floor
#    Micro-USB at the -X end of the port side (next to Ethernet): it sits low
#    on the board and its plug body hit the bottom edge of the opening.
#    Board edge is held at X = INNER_X_MAX - RIB_T - 0.5 (~53.1); the micro-USB
#    is ~86..95 mm from that edge -> centre ~X -37.4. Lower the opening there.
MICROUSB_X0, MICROUSB_X1 = -44.2, -29.5    # plug body ~X -43.4..-31.4; X < -44.2 stays as a corner stop
MICROUSB_BOTTOM_Y = 64.5                   # same depth as the dongle notch
#    Lower HDMI and lower USB plugs hit the same edge, so instead of separate
#    notches: lower the WHOLE opening, from the -X corner up to the jack
#    channel. Only the power jack keeps the original (higher) edge.
LOW_OPENING = True
LOW_OPEN_X0, LOW_OPEN_X1 = -44.2, 40.5     # stops short of the -X corner and of the jack channel
#    Front-corner stops (keep the board from sliding out through the lowered
#    opening): the original-height wall is kept at X < -44.2 (micro-USB end,
#    beside the plug) and under the jack (X 40.5..55.5, edge at Y 61.42), where
#    the board's front edge rests against it.
LOW_OPEN_BOTTOM_Y = 65.2                   # 3 mm lip above the inner floor (plug bodies hang ~2-3 mm below ports)
PORT_WALL_CUT_Z0 = 93.5               # cut through the fence + outer wall
#    Remove the thin connector-separator posts ("fence") on the inner side of
#    the port wall, above the opening bottom, across the whole opening span.
#    (They were removed by hand on the printed case, and are the thin
#    unsupported features Bambu Studio warned about.)
FENCE_REMOVE = True
FENCE_X0, FENCE_X1 = -43.5, 55.5      # original opening starts at X -43.5
FENCE_Z1 = 96.3                       # inner fence layer; outer wall starts ~96.2

# 1b. Jack-side rib: fills the gap between the board and the short wall so the
#     board cannot slide toward the jack corner (gap estimated ~4 mm from photo)
RIB_ENABLED = True
RIB_T = 4.0                           # 104.95 inner width - 4.0 = 100.95 for the 100 mm board (~0.95 mm play)
RIB_Z0, RIB_Z1 = 12.0, 90.0           # below the rim notch (Y>55), clear of the jack (X<52) and port fence (Z>93.5)
RIB_TOP_Y = 55.0                      # ~6 mm above the PCB top: guides the board edge

# 1c. Back stop: fills the measured 10 mm gap between the board's back edge
#     and the back wall (opposite the ports), so the board stays pushed into
#     the port openings. Low (below the clip windows), and between the two
#     vent-slot groups (X -45..-29 and 37..54) so the vents stay open.
BACK_STOP_ENABLED = True
BACK_STOP_T = 9.5                     # measured gap 10 mm - 0.5 mm clearance
BACK_STOP_X0, BACK_STOP_X1 = -25.0, 33.0
BACK_STOP_H = 8.5                     # above the inner floor (board top ~6.8 mm)
#     The floor's centre opening (58.5 x 39.7 mm) started only 2.7 mm from the
#     back stop; shift it toward the ports so a solid floor strip remains.
FLOOR_OPEN = (-26.70, 31.80, 16.65, 56.36)   # original opening X0, X1, Z0, Z1 (measured)
FLOOR_OPEN_SHIFT_Z = 3.0                     # -> 5.7 mm of floor between stop and opening

# 2. Corner ears for M3 screw + nut (one screw through all three layers)
#    OFF: the frame clips onto the body; screws only join top plate -> frame,
#    and their heads sit under the frame corners, which must stay free.
EARS_ENABLED = False
EAR_D = 11.0           # same size as the plates' corner ears
EAR_H = 8.0            # ear height below the rim
SCREW_D = 3.4          # M3 clearance
NUT_AF = 5.75          # M3 nut is 5.5 mm across flats; 5.75 = snug press fit, no glue
NUT_DEPTH = 2.6        # M3 nut is 2.4 mm thick

# 2b. Extra snap clips (frame -> body), in addition to the 3 original thin tabs.
#     Each clip hangs from the frame skirt just inside a body wall; a small barb
#     at its tip clicks into a window through the wall. Sized for PETG:
#     11 mm long, 2 mm thick, 0.6 mm barb -> ~1.5 % bending strain on insertion.
#     (wall, position along wall): wall "back" = wall opposite the ports (Z=4.44),
#     "left" = -X short wall, "right" = +X (jack-side) short wall.
SNAPS = [
    ("back", -30.0), ("back", 38.0),   # clear of the original centre tab (X 1.5..8)
    ("left", 17.0),                    # clear of the GPIO header area (Z ~50..90)
    ("right", 25.0), ("right", 88.0),  # clear of the ribbon notch (Z 52..72) and rim notch (74..81)
]
SNAP_W = 10.0          # clip width along the wall
SNAP_T = 2.0           # clip thickness (flexes inward)
SNAP_L = 11.0          # length below the rim
SNAP_GAP = 0.2         # clearance between clip and wall
BARB = 0.8             # barb protrusion beyond the clip face (0.6 mm past the wall face)
BARB_CATCH_Y = 48.5    # Y of the barb's flat catch face (rim is 40.56)
WINDOW_PAD = 0.5       # window is this much bigger than the barb on each side
INNER_Z_BACK = 4.44

# 3. Jetson screw posts  (OFF until measured on the real board)
POSTS_ENABLED = False
POST_CENTERS_XZ = []   # fill with 4 (X, Z) hole centers measured in body coords
POST_TOP_Y = 57.0      # underside of the PCB (photos: board rests ~11 mm above the floor)
POST_D = 7.0
PILOT_D = 2.2          # M2.5 self-tapping (3.6 for M2.5 heat-set inserts)
PILOT_DEPTH = 6.0

# 4. Lanyard loops (on the port-side wall; assumed to be the TOP when worn)
LOOPS_ENABLED = False   # removed on request
LOOP_T = 5.0
LOOP_LEN = 14.0
LOOP_W_TIP, LOOP_W_BASE = 16.0, 22.0
LOOP_HOLE_D = 5.0
LOOP_X = (-41.5, 50.5)  # loop centers, near the two corners (floor level, clear of the rim ears)
EMBED = 0.5
# ------------------------------------------------------------------------------


def load_stl(path):
    b = path.read_bytes()
    n = struct.unpack("<I", b[80:84])[0]
    rec = np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")])
    tri = np.frombuffer(b[84:84 + n * 50], dtype=rec)["v"].reshape(-1, 3)
    verts, idx = np.unique(tri.round(4), axis=0, return_inverse=True)
    mesh = m3.Mesh(vert_properties=verts.astype(np.float32),
                   tri_verts=idx.reshape(-1, 3).astype(np.uint32))
    solid = m3.Manifold(mesh)
    assert solid.status() == m3.Error.NoError, solid.status()
    return solid


def save_stl(solid, path, header=b"Ershad case body V3"):
    mesh = solid.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    t = np.asarray(mesh.tri_verts)
    with open(path, "wb") as f:
        f.write(header.ljust(80, b" "))
        f.write(struct.pack("<I", len(t)))
        for a, b_, c in t:
            p = v[[a, b_, c]]
            nrm = np.cross(p[1] - p[0], p[2] - p[0])
            nrm = nrm / (np.linalg.norm(nrm) or 1)
            f.write(struct.pack("<12fH", *nrm, *p.ravel(), 0))


def box(x0, x1, y0, y1, z0, z1):
    return m3.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl_y(d, y0, y1, x, z, seg=64, d2=None):
    """Cylinder/cone along +Y from y0 (diameter d) to y1 (diameter d2)."""
    d2 = d if d2 is None else d2
    if y1 < y0:
        y0, y1, d, d2 = y1, y0, d2, d
    c = m3.Manifold.cylinder(y1 - y0, d / 2, d2 / 2, seg)       # along +Z
    return c.rotate([-90, 0, 0]).translate([x, y0, z])         # rotated onto +Y


def cyl_z(d, z0, z1, x, y, seg=64):
    return m3.Manifold.cylinder(z1 - z0, d / 2, d / 2, seg).translate([x, y, z0])


def hex_y(af, y0, y1, x, z):
    """Hex prism along Y, af = across-flats."""
    return cyl_y(af / np.cos(np.pi / 6), y0, y1, x, z, seg=6)


def _wall_box(wall, pos, u0, u1, s0, s1, y0, y1):
    """Box in wall-local coords: u = distance inward from the wall's inner face,
    s = position along the wall (relative to pos), y = body Y."""
    if wall == "back":      # inner face Z = INNER_Z_BACK, inward = +Z, along = X
        return box(pos + s0, pos + s1, y0, y1, INNER_Z_BACK + u0, INNER_Z_BACK + u1)
    if wall == "left":      # inner face X = INNER_X_MIN, inward = +X, along = Z
        return box(INNER_X_MIN + u0, INNER_X_MIN + u1, y0, y1, pos + s0, pos + s1)
    if wall == "right":     # inner face X = INNER_X_MAX, inward = -X, along = Z
        return box(INNER_X_MAX - u1, INNER_X_MAX - u0, y0, y1, pos + s0, pos + s1)
    raise ValueError(wall)


def snap_parts():
    """Returns [(clip, window)] in BODY coordinates for every extra snap.
    The clip belongs to the middle frame, the window is cut into the body."""
    out = []
    tip = RIM_Y + SNAP_L
    hw = SNAP_W / 2
    for wall, pos in SNAPS:
        g = SNAP_GAP
        clip = _wall_box(wall, pos, g, g + SNAP_T, -hw, hw, RIM_Y - 0.01, tip)
        # root: fuses the clip into the frame skirt (above the rim, no body there)
        clip += _wall_box(wall, pos, -2.0, g + SNAP_T, -hw, hw, RIM_Y - 3.0, RIM_Y)
        # barb: flat catch face at BARB_CATCH_Y, ramps to nothing at the tip
        catch = _wall_box(wall, pos, g - BARB, g + 0.01, -hw, hw, BARB_CATCH_Y, BARB_CATCH_Y + 0.01)
        edge = _wall_box(wall, pos, g - 0.01, g + 0.01, -hw, hw, tip - 0.01, tip)
        clip += m3.Manifold.batch_hull([catch, edge])
        window = _wall_box(wall, pos, -8.0, 0.01, -hw - WINDOW_PAD, hw + WINDOW_PAD,
                           BARB_CATCH_Y - WINDOW_PAD, tip + WINDOW_PAD)
        out.append((clip, window))
    return out


def ear_centers():
    return [(BODY_CX + sx * FRAME_HOLE_DX, BODY_CZ + sz * FRAME_HOLE_DZ)
            for sx in (-1, 1) for sz in (-1, 1)]


def build():
    body = load_stl(SRC)

    # 1. port-side clearances: jack channel and dongle notch
    body -= box(JACK_CH_X0, JACK_CH_X1, RIM_Y - 1, OPEN_BOTTOM_Y, PORT_WALL_CUT_Z0, PORT_WALL_OUT_Z + 1)
    body -= box(DONGLE_X0, DONGLE_X1, RIM_Y - 1, DONGLE_BOTTOM_Y, PORT_WALL_CUT_Z0, PORT_WALL_OUT_Z + 1)
    body -= box(MICROUSB_X0, MICROUSB_X1, RIM_Y - 1, MICROUSB_BOTTOM_Y, PORT_WALL_CUT_Z0, PORT_WALL_OUT_Z + 1)
    if LOW_OPENING:
        body -= box(LOW_OPEN_X0, LOW_OPEN_X1, RIM_Y - 1, LOW_OPEN_BOTTOM_Y, PORT_WALL_CUT_Z0, PORT_WALL_OUT_Z + 1)
    if FENCE_REMOVE:
        body -= box(FENCE_X0, FENCE_X1, RIM_Y - 1, OPEN_BOTTOM_Y, PORT_WALL_CUT_Z0, FENCE_Z1)

    # 1c. back stop (on the inner face of the back wall) + shifted floor opening
    if BACK_STOP_ENABLED and FLOOR_OPEN_SHIFT_Z:
        x0, x1, z0, z1 = FLOOR_OPEN
        body += box(x0 - 0.01, x1 + 0.01, FLOOR_IN_Y - 0.01, FLOOR_OUT_Y, z0 - 0.01, z1 + 0.01)   # close the old opening
        body -= box(x0, x1, FLOOR_IN_Y - 1, FLOOR_OUT_Y + 1, z0 + FLOOR_OPEN_SHIFT_Z, z1 + FLOOR_OPEN_SHIFT_Z)
    if BACK_STOP_ENABLED:
        body += box(BACK_STOP_X0, BACK_STOP_X1, FLOOR_IN_Y - BACK_STOP_H, FLOOR_IN_Y + EMBED,
                    INNER_Z_BACK - EMBED, INNER_Z_BACK + BACK_STOP_T)

    # 1b. jack-side rib (on the inner face of the +X short wall)
    if RIB_ENABLED:
        body += box(INNER_X_MAX - RIB_T, INNER_X_MAX + EMBED, RIB_TOP_Y, FLOOR_IN_Y + EMBED, RIB_Z0, RIB_Z1)

    # 2. corner ears: solid disc at the rim, then a 45-degree cone back into
    #    the wall so it prints without supports
    ear_bot = RIM_Y + EAR_H
    cone_len = (EAR_D - 3.0) / 2
    for x, z in (ear_centers() if EARS_ENABLED else []):
        ear = cyl_y(EAR_D, RIM_Y, ear_bot, x, z)
        ear += cyl_y(EAR_D, ear_bot, ear_bot + cone_len, x, z, d2=3.0)
        body += ear
    for x, z in (ear_centers() if EARS_ENABLED else []):
        body -= cyl_y(SCREW_D, RIM_Y - 1, ear_bot, x, z, seg=32)   # room for M3 x 16..20, stays inside the ear
        body -= hex_y(NUT_AF, RIM_Y - 1, RIM_Y + NUT_DEPTH, x, z)   # nut drops in from the top

    # 2b. windows for the extra snap clips
    for _clip, window in snap_parts():
        body -= window

    # 3. Jetson posts (only once measured)
    if POSTS_ENABLED:
        for x, z in POST_CENTERS_XZ:
            body += cyl_y(POST_D, POST_TOP_Y, FLOOR_IN_Y + EMBED, x, z)
            body -= cyl_y(PILOT_D, POST_TOP_Y - 1, POST_TOP_Y + PILOT_DEPTH, x, z, seg=32)

    # 4. lanyard loops
    if LOOPS_ENABLED:
        y0, y1 = FLOOR_OUT_Y - LOOP_T, FLOOR_OUT_Y
        for lx in LOOP_X:
            z_base = PORT_WALL_OUT_Z - 2.0
            hole_z = PORT_WALL_OUT_Z + LOOP_LEN - LOOP_W_TIP / 2
            base = box(lx - LOOP_W_BASE / 2, lx + LOOP_W_BASE / 2, y0, y1, z_base, z_base + 1)
            tip = cyl_y(LOOP_W_TIP, y0, y1, lx, hole_z)
            tab = m3.Manifold.batch_hull([base, tip])
            tab -= cyl_y(LOOP_HOLE_D, y0 - 1, y1 + 1, lx, hole_z, seg=48)
            body += tab

    assert body.status() == m3.Error.NoError, body.status()
    return body


def print_ready(solid):
    """Outer floor on the bed (Z=0), open rim up. (x, y, z) -> (x, z, FLOOR_OUT_Y - y)."""
    r = solid.transform([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, FLOOR_OUT_Y]])
    lo = np.asarray(r.bounding_box())[:3]
    return r.translate([-lo[0], -lo[1], -lo[2]])


if __name__ == "__main__":
    body = build()
    save_stl(body, OUT)
    save_stl(print_ready(body), OUT_PRINT)
    print(f"wrote {OUT.name} + print-ready copy: volume {body.volume()/1000:.1f} cm3, genus {body.genus()}")
    print("ear/screw centers (X, Z):", [(round(x, 2), round(z, 2)) for x, z in ear_centers()])
    print(f"posts: {'ON' if POSTS_ENABLED else 'OFF'}; jack channel X {JACK_CH_X0}..{JACK_CH_X1}; "
          f"dongle notch X {DONGLE_X0}..{DONGLE_X1} down to Y {DONGLE_BOTTOM_Y}; rib {RIB_T} mm")
