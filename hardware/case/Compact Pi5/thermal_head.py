"""
NOT USED: the head of the device is inside_head.py, which has room for the mux and the IMU since 2026-12-28. This file stays
because inside_head.py uses its helpers. The THERMAL STL files are older than this script: do not print them.

THERMAL sensor head for the compact Pi 5 case: event camera + RGB camera + 3 x MLX90640, mux inside.
Layout of 2026-12-26: the thermal dome is ON TOP, the two cameras below it.

  * EVENT and RGB cameras: exactly the mounts and positions of minimal_head.py (the head on the device today), lenses
    level. The event camera stands on its wall near the lower edge and is held from below by the GoPro-to-1/4"
    adapter the user has, by hand; the adapter hangs free below the case. The RGB camera's ribbon leaves DOWNWARD,
    as on the real device, and its four holes take M2 x 6 screws with a nut in a pocket at the back.
  * THERMAL dome above them: three Adafruit MLX90640 at -20 / 0 / +20 deg, so that together they see what the RGB
    camera sees (coverage() below; at 36 deg a gap opened between the views). It ends CAM_GAP above the cameras and
    reaches above the case's upper edge, in front of the harness hook (which is 25 mm further back).
  * MUX (SparkFun Qwiic Mux v1.1) flat inside the dome, parts toward the cameras, plugged edge down. Its cables stay
    inside; the cable to the Pi drops into the frame's opening. A COVER closes the part above the case.

(First version, 2026-12-24: dome below the cameras, 8 mm from the event camera's wall, for a hex bolt and a spanner.
The adapter is about 25 mm long and did not fit there.)

Design: docs/superpowers/specs/2026-12-24-thermal-head-design.md
Head coordinates as compact_head: plate underside on the frame at z = 0, cameras look along +z, +y = DOWN when worn.
Print the head as it is (flat back on the bed) WITH supports inside the dome; its back is open, so they come out.

Run: python thermal_head.py      (needs: pip install manifold3d numpy pillow)
"""
import importlib.util
import struct
import sys

import numpy as np
import manifold3d as m3

import compact_case as cc
import compact_head as ch
import minimal_head as mh

pm, box = cc.pm, cc.box
HALF_D, T = mh.HALF_D, mh.T
OUT = {"head": cc.HERE / "Compact Sensor Head THERMAL - print ready.stl",
       "cover": cc.HERE / "Compact Sensor Head THERMAL cover - print ready.stl",
       "test": cc.HERE / "Compact Sensor Head THERMAL fit test - print ready.stl"}

# ----------------------------- PARAMETERS ------------------------------------
SIDE_DEG = 20.0                 # side thermal cameras against the centre one
APOTHEM = 67.0                  # facet surface -> axis of the dome: 23.6 mm wide facets for the 17.8 mm boards
FACET_TOP = 24.0                # centre facet above the plate, as in compact_head
CAM_GAP = 2.5                   # dome -> top of the event camera
ADAPTER = (20.0, 6.0, 16.0, 25.0)   # MEASURE: GoPro-to-1/4" adapter: knob diameter, knob thickness, diameter of the
                                # two-finger part, length from the wall to the fingers' tip (it hangs free: any length fits)

RGB_HOLE_D = 2.4                # M2 through (the camera board's holes are 2.2)
RGB_NUT = (4.3, 2.6)            # pocket for an M2 nut: across flats, depth (6 mm screws; 8 mm ones reach the GPIO wires)
RGB_BOSS = (7.6, 3.1)           # plastic round the pocket: diameter, height

# SparkFun Qwiic Mux v1.1 (TCA9548A). Official board file: 54.61 x 35.56, holes 3.3 mm on 49.53 x 30.48,
# four sockets on each long edge 10.16 mm apart, one "Main" socket on each short edge
MUX = (54.61, 35.56, 1.6)
MUX_HOLES = (49.53, 30.48)
MUX_SOCKET_H = 3.0              # MEASURE: sockets above the board
MUX_Z = 2.2                     # board underside above the plate's underside: the upper screws' heads (2 mm) are
                                # now above the frame ring, not in its opening
PLUG_ROOM = 7.5                 # MEASURE: plug + wire bend beyond the board's edge
MUX_BOSS = (5.8, 2.5)           # width of the posts, pilot for M3 self-tapping
ROOF_Z = 7.6                    # ceiling over the part of the mux that lies under the event camera's screw
ROOF_T = 2.2
COVER_T = 1.6
# ------------------------------------------------------------------------------

# This file runs the two older heads' functions with its own positions: set here, on import, their files unchanged.
mh.AI_CONN_UP = False
WALL_BACK = mh.WALL_BACK_Y
CAM_TOP = mh.WALL_FACE_Y - 0.4 - mh.STACK_H                         # top of the event camera
DOME_END = CAM_TOP - CAM_GAP
MUX_Y = (DOME_END - ch.END_WALL - PLUG_ROOM - MUX[1], DOME_END - ch.END_WALL - PLUG_ROOM)
DOME_Y = (MUX_Y[0] + 4.8, DOME_END)
STEP_Y = MUX_Y[0] - 3.4         # the solid edge above the mux starts here: the head's upper end
ch.STEP_DEG, ch.APOTHEM, ch.AXIS_DROP = SIDE_DEG, APOTHEM, APOTHEM - FACET_TOP
ch.PLATE_T, ch.FAN_LEN, ch.FAN_Y = T, DOME_Y[1] - DOME_Y[0], DOME_Y
HALF_IN = max(abs(p[0]) for p in ch.fan_polygon(APOTHEM - ch.WALL))
HALF_OUT = max(abs(p[0]) for p in ch.fan_polygon(APOTHEM))
MUX_X = (-HALF_IN + 0.6, -HALF_IN + 0.6 + MUX[0])
MUX_C = (sum(MUX_X) / 2, sum(MUX_Y) / 2)
MUX_TOP = MUX_Z + MUX[2]
AI_TOP = T + mh.AI_STUD[1]


def cyl(r, h, x, y, z, seg=28):
    return m3.Manifold.cylinder(h, r, r, seg).translate([x, y, z])


def hexagon(af, h, x, y, z):
    return cyl(af / 2 / np.cos(np.pi / 6), h, x, y, z, 6)


def total(solids):
    return m3.Manifold.batch_boolean(list(solids), m3.OpType.Add)


def mux_holes():
    return [(MUX_C[0] + a * MUX_HOLES[0] / 2, MUX_C[1] + b * MUX_HOLES[1] / 2) for a in (-1, 1) for b in (-1, 1)]


def build():
    head = m3.Manifold.extrude(mh.skeleton_cs(), T) + mh.wall()
    d, h = mh.AI_STUD
    for x, y in mh.ai_holes():
        head += cyl(d / 2, T + h, x, y, 0) + cyl(RGB_BOSS[0] / 2, RGB_BOSS[1], x, y, 0, 40)
    rw, rh = mh.AI_RIB
    gw, gh = mh.GUIDE
    for s in (-1, 1):
        xe = mh.AI_X + s * (mh.AI_RAIL[0] + mh.AI_RAIL[1] / 2)
        head += box(min(xe, xe - s * rw), max(xe, xe - s * rw), DOME_Y[1] - 1.0, HALF_D - 1.0, T - 0.2, T + rh)
        xa = mh.GENX_X + s * (mh.BODY_W / 2 + mh.SIDE_GAP)
        head += box(min(xa, xa + s * gw), max(xa, xa + s * gw), DOME_Y[1] - 1.0, mh.WALL_FACE_Y + 0.2, T - 0.2, T + gh)
    head += box(-HALF_OUT, HALF_OUT, STEP_Y, DOME_Y[0] + 0.5, 0, ROOF_Z + ROOF_T)                   # step over the mux
    head += box(-HALF_OUT - 2.0, HALF_OUT + 2.0, DOME_Y[0], DOME_Y[1], 0, T)
    head -= ch.prism(ch.fan_polygon(APOTHEM - ch.WALL, inset=1.0), DOME_Y[0] + ch.END_WALL, DOME_Y[1] - ch.END_WALL)
    head += ch.thermal_fan()
    head -= box(-HALF_IN, HALF_IN, MUX_Y[0] - 0.4, DOME_Y[1] - ch.END_WALL, -1, ROOF_Z)             # room for the mux
    w, pilot = MUX_BOSS
    for x, y in mux_holes():                                                                       # posts, tied to the walls
        upper = y < MUX_C[1]
        ya, yb = (MUX_Y[0] - 1.0, y + w / 2) if upper else (y - w / 2, DOME_Y[1] - 1.0)
        head += box(x - w / 2, x + w / 2, ya, yb, MUX_TOP, ROOF_Z + (1.0 if upper else 1.4))
        head -= cyl(pilot / 2, 5.5, x, y, MUX_TOP - 0.1)
    for x, y in mh.ai_holes():
        head -= cyl(RGB_HOLE_D / 2, 20, x, y, -1) + hexagon(RGB_NUT[0], RGB_NUT[1] + 1.0, x, y, -1.0)
    for x, y in ch.screw_xy():
        head -= cyl(ch.SCREW_D / 2, T + 4, x, y, -1, 32)
    return head ^ box(-200, 200, -200, 200, 0, 200)


def build_cover():
    """Closes the dome's open back above the case; held by the mux's two upper screws."""
    cover = box(-HALF_IN - 1.5, HALF_IN + 1.5, STEP_Y + 0.5, -HALF_D - 0.5, -COVER_T, 0)
    for x, y in mux_holes():
        if y < MUX_C[1]:
            cover += cyl(2.8, MUX_Z + 0.1, x, y, -0.1)
            cover -= cyl(1.7, 10, x, y, -5)
    return cover


def fit_test():
    """Three small pieces to try on the real parts first: RGB mount, one thermal facet, the mux's seat."""
    head = build()
    ye, yc = mh.ai_board_y()
    rgb = head ^ box(mh.AI_X - 14.5, mh.AI_X + 14.5, DOME_Y[1] + 0.3, yc + 4.3, -1, 20)
    rgb += box(mh.AI_X - 13.0, mh.AI_X + 13.0, yc + 1.3, yc + 4.3, 0, T)
    facet = head ^ box(-11.2, 11.2, DOME_Y[0] + 0.1, DOME_Y[1] - 0.1, T + FACET_TOP - ch.WALL, 60)
    seat = head ^ box(-HALF_OUT - 2.0, HALF_OUT + 2.0, STEP_Y - 0.1, DOME_Y[1], -1, ROOF_Z + ROOF_T)
    pieces, x = [], 0.0
    for p in (rgb, facet, seat):                    # in a row on the bed, 6 mm apart
        b = p.bounding_box()
        pieces.append(p.translate([x - b[0], -b[1], -b[2]]))
        x += b[3] - b[0] + 6.0
    return pieces


# ----------------------------- STAND-INS --------------------------------------
def tube(pts, r=1.1):
    p, dense = np.array(pts, float), []
    for i in range(len(p) - 1):                     # smooth curve through the points (Catmull-Rom)
        a, b, c, d = p[max(i - 1, 0)], p[i], p[i + 1], p[min(i + 2, len(p) - 1)]
        dense += [0.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (3 * b - a - 3 * c + d) * t ** 3)
                  for t in np.linspace(0, 1, 9)[:-1]]
    balls = [m3.Manifold.sphere(r, 12).translate(list(q)) for q in dense + [p[-1]]]
    return total(m3.Manifold.batch_hull([a, b]) for a, b in zip(balls, balls[1:]))


def parts():
    """[(name, solid, rgb)]: everything that is mounted on the head."""
    grey, dark, teal, yellow = (0.62, 0.63, 0.67), (0.12, 0.12, 0.13), (0.10, 0.36, 0.40), (0.92, 0.80, 0.15)
    out = [(n, s, c) for n, s, c in mh.placeholders()]
    ai_holes = total(cyl(1.1, 30, x, y, -5) for x, y in mh.ai_holes())
    out = [(n, s - ai_holes if n == "RGB camera" else s, c) for n, s, c in out]
    out.append(("RGB screws", total(cyl(1.9, 1.6, x, y, AI_TOP + 1.1) + cyl(1.0, 6.0, x, y, AI_TOP - 4.9) for x, y in mh.ai_holes()), grey))
    out.append(("RGB nuts", total(hexagon(4.0, 1.6, x, y, RGB_NUT[1] - 1.6) - cyl(1.0, 9, x, y, -1) for x, y in mh.ai_holes()), grey))
    kd, kt, fd, length = ADAPTER
    for zs, name in zip((sum(mh.SLOT_Z) / 2,) + tuple(mh.SLOT_Z), ("adapter", "tool: adapter, slot's low end", "tool: adapter, slot's high end")):
        a = (cyl(kd / 2, kt, 0, 0, 0, 40) + cyl(fd / 2, length, 0, 0, 0, 40)).rotate([-90, 0, 0])
        out.append((name, a.translate([mh.GENX_X, WALL_BACK + 0.05, T + zs]), dark))
    sockets, x0 = [], MUX_C[0]
    xs = [x0 + (k - 1.5) * 10.16 for k in range(4)]
    for x in xs:
        sockets += [box(x - 3, x + 3, MUX_Y[1] - 5.1, MUX_Y[1] - 0.4, MUX_TOP, MUX_TOP + MUX_SOCKET_H),
                    box(x - 3, x + 3, MUX_Y[0] + 0.4, MUX_Y[0] + 5.1, MUX_TOP, MUX_TOP + MUX_SOCKET_H)]
    for a, b in ((MUX_X[0] + 0.4, MUX_X[0] + 5.1), (MUX_X[1] - 5.1, MUX_X[1] - 0.4)):
        sockets.append(box(a, b, MUX_C[1] - 3, MUX_C[1] + 3, MUX_TOP, MUX_TOP + MUX_SOCKET_H))
    board = box(*MUX_X, *MUX_Y, MUX_Z, MUX_TOP) - total(cyl(1.65, 6, x, y, -1) for x, y in mux_holes())
    out += [("mux", board, (0.85, 0.10, 0.13)), ("mux sockets", total(sockets), dark)]
    heads = []                                                                  # M3 x 6 (lower), M3 x 8 through the cover (upper)
    for x, y in mux_holes():
        top, L = (MUX_Z, 6.0) if y > MUX_C[1] else (-COVER_T, 8.0)
        heads.append(cyl(2.8, 2.0, x, y, top - 2.0) + cyl(1.24, L, x, y, top - 0.01))
    out.append(("mux screws", total(heads), grey))
    zp = (MUX_TOP + 0.2, MUX_TOP + 2.8)
    plugs = [box(x - 2.6, x + 2.6, MUX_Y[1], MUX_Y[1] + 4.3, *zp) for x in xs[:3]]
    plugs.append(box(MUX_X[1], MUX_X[1] + 4.3, MUX_C[1] - 2.6, MUX_C[1] + 2.6, *zp))
    out.append(("mux plugs", total(plugs), (0.30, 0.30, 0.32)))
    yl = DOME_Y[1] - ch.END_WALL - 1.9
    for k, (th, x) in enumerate(zip(ch.facet_angles(), xs)):
        f = ch.facet_frame(th)
        pcb = box(-8.89, 8.89, -12.7, 12.7, -1.7, -0.1)
        pcb -= total(cyl(1.25, 4, a * 6.35, b * 10.16, -3) for a in (-1, 1) for b in (-1, 1))
        can = cyl(4.65, 11.25, 0, 0, 0, 40) - cyl(3.2, 9, 0, 0, 6, 40)
        back = box(-3, 3, 7.9, 12.6, -4.7, -1.7) + box(-2.6, 2.6, 12.7, 17.0, -4.5, -1.9)
        m = f.tolist()
        out += [(f"thermal {k + 1} board", pcb.transform(m), teal), (f"thermal {k + 1} lens", can.transform(m), (0.20, 0.75, 0.80)),
                (f"thermal {k + 1} plug", back.transform(m), dark)]
        shanks = total(cyl(2.4, 1.6, a * 6.35, b * 10.16, -0.09) + cyl(0.84, 6.0, a * 6.35, b * 10.16, -6.0)
                       for a in (-1, 1) for b in (-1, 1))                       # M2.5 x 6
        out.append((f"thermal {k + 1} screws", shanks.transform(m), grey))
        e = f @ np.array([0, 16.6, -3.2, 1.0])
        out.append((f"cable {k + 1}", tube([tuple(e), (0.7 * e[0] + 0.3 * x, yl, 0.6 * e[2] + 2), (x, yl, MUX_TOP + 4),
                                            (x, MUX_Y[1] + 4, MUX_TOP + 1.5)]), yellow))
    xm, ym = MUX_X[1], MUX_C[1]
    y1 = MUX_Y[1]
    out.append(("cable to the Pi", tube([(xm + 4, ym, MUX_TOP + 1.5), (xm + 6.2, ym + 3, MUX_TOP + 2.2), (xm + 6, y1 - 2, MUX_TOP + 1.5),
                                        (xm + 5, y1 + 4.5, 1.3)]), (0.25, 0.60, 0.95)))    # ends at the Pi's sensor wires, which come up right below
    return out


# ----------------------------- CHECKS -----------------------------------------
RGB_VIEW = (66.0, 52.3)         # official, +-3 deg; wide side level when worn
THERMAL_VIEW = (35.0, 55.0)     # the boards stand upright: 32-pixel side up/down


def coverage(dist_m, n=161):
    """Share of the RGB picture, at one distance, that at least one thermal camera sees."""
    half = lambda deg: np.tan(np.radians(deg / 2))
    u, v = np.meshgrid(np.linspace(-1, 1, n) * half(RGB_VIEW[0]), np.linspace(-1, 1, n) * half(RGB_VIEW[1]))
    o = mh.lens_points()["AI Camera"]
    pts = o + np.stack([u, v, np.ones_like(u)], -1).reshape(-1, 3) * (dist_m * 1000 - o[2])
    seen = np.zeros(len(pts), bool)
    for th in ch.facet_angles():
        f = ch.facet_frame(th)
        d = (pts - f @ np.array([0, 0, 11.3, 1.0])) @ f[:, :3]
        seen |= (d[:, 2] > 0) & (abs(d[:, 0] / d[:, 2]) < half(THERMAL_VIEW[0])) & (abs(d[:, 1] / d[:, 2]) < half(THERMAL_VIEW[1]))
    return seen.mean()


def free_views(solids):
    """Camera -> (smallest angle off its axis at which anything of the device appears, what, needed)."""
    cloud = {n: np.asarray(s.refine_to_length(2.0).to_mesh().vert_properties)[:, :3] for n, s in solids}
    lens = mh.lens_points()
    views = {"event camera": (lens["GenX320"], np.array([0, 0, 1.0]), ch.HALF_VIEW["GenX320"]),
             "RGB": (lens["AI Camera"], np.array([0, 0, 1.0]), ch.HALF_VIEW["AI Camera"])}
    for k, th in enumerate(ch.facet_angles()):
        f = ch.facet_frame(th)
        views[f"thermal {k + 1}"] = (f @ np.array([0, 0, 11.3, 1.0]), f[:, 2], ch.HALF_VIEW["thermal 55"])
    out = {}
    for name, (p, axis, need) in views.items():
        best = (180.0, "nothing")
        for other, pts in cloud.items():
            if other.startswith(name):
                continue
            d = pts - p
            along = d @ axis
            k = along > 0.5
            if k.any():
                ang = np.degrees(np.arccos(np.clip(along[k] / np.linalg.norm(d[k], axis=1), -1, 1))).min()
                best = min(best, (float(ang), other))
        out[name] = (*best, need)
    return out


def current_head():
    """minimal_head.py loaded again with its own compact_head, so nothing set in this file reaches it."""
    mine = sys.modules.pop("compact_head")
    try:
        spec = importlib.util.spec_from_file_location("current_head", cc.HERE / "minimal_head.py")
        cur = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cur)
    finally:
        sys.modules["compact_head"] = mine
    assert cur.ch is not ch
    return cur


def check(head, cover):
    body, frame, stack = cc.build_body(), cc.build_frame(), pm.union(pm.build_board())
    mounted = parts()
    for name, s in (("head", head), ("cover", cover)):
        assert s.status() == m3.Error.NoError and len(s.decompose()) == 1, f"{name} is not one piece"
    solids = [("head", head), ("cover", cover)] + [(n, s) for n, s, _ in mounted]
    for name, s in solids:
        b = ch.in_body(s)
        for what, other in (("body", body), ("frame", frame), ("Pi + HAT", stack)):
            assert (b ^ other).volume() < 0.05, f"{name} hits the {what}: {(b ^ other).volume():.2f} mm3"
        if name != "head":
            assert (s ^ head).volume() < 0.05, f"{name} hits the head: {(s ^ head).volume():.2f} mm3"
        if name not in ("head", "cover"):
            assert (s ^ cover).volume() < 0.05, f"{name} hits the cover"
    print(f"no collisions: {len(solids)} parts against body, frame, Pi + HAT, head and cover")
    fixed = [(n, s) for n, s in solids[2:] if not n.startswith(("cable", "tool"))]
    for i, (n, s) in enumerate(fixed):
        for n2, s2 in fixed[i + 1:]:
            assert (s ^ s2).volume() < 0.05, f"{n} hits {n2}: {(s ^ s2).volume():.2f} mm3"

    cur = current_head()
    assert np.allclose(sorted(cur.ch.screw_xy()), sorted(ch.screw_xy())), "corner holes moved"
    hx, hy = zip(*mh.ai_holes())
    assert np.allclose((max(hx) - min(hx), max(hy) - min(hy)), (21.0, 12.5)), "RGB hole spacing changed"
    lens = mh.lens_points()
    print(f"RGB mount as on the current head; event lens {lens['AI Camera'][1] - lens['GenX320'][1]:.1f} mm above the RGB lens")

    # the event camera at both ends of its slot
    for zs in mh.SLOT_Z:
        for n, s, _ in mh.placeholders(thread_z=zs):
            if n.startswith("event"):
                assert (s ^ head).volume() < 0.05 and (ch.in_body(s) ^ frame).volume() < 0.05, f"{n} hits the head or frame at thread {zs}"
    print(f"adapter: hangs free, its tip {WALL_BACK + ADAPTER[3] - HALF_D:.1f} mm below the case's lower edge; "
          f"dome ends {mh.lens_points()['AI Camera'][1] - DOME_Y[1]:.1f} mm above the RGB lens")

    for d, need in ((1.0, 0.98), (2.0, 0.995), (5.0, 0.995)):
        c = coverage(d)
        print(f"thermal cameras see {100 * c:.1f} % of the RGB picture at {d:.0f} m")
        assert c >= need, "the thermal cameras miss part of the RGB picture"
    for name, (ang, what, need) in free_views([s for s in solids if not s[0].startswith("tool")]).items():
        print(f"  {name:13s} free to {ang:4.0f} deg ({what}), needs {need:.0f}")
        assert ang > need, f"{name} is blocked by {what}"

    bb = np.asarray(total([body, frame] + [ch.in_body(s) for n, s in solids if not n.startswith("tool")]).bounding_box())
    print(f"whole device: {bb[3] - bb[0]:.1f} wide x {bb[5] - bb[2]:.1f} tall (with prongs) x {bb[4] - bb[1]:.1f} mm deep; "
          f"dome {-HALF_D - STEP_Y:.1f} mm above the case's upper edge")


def report_supports(head):
    """Ceilings (flatter than 45 deg, facing the bed) inside and outside the dome."""
    mesh = head.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(float)[np.asarray(mesh.tri_verts)]
    n = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    area = np.linalg.norm(n, axis=1) / 2
    c = v.mean(1)
    down = (n[:, 2] < -0.708 * 2 * area) & (c[:, 2] > 0.05)
    dome = down & (c[:, 1] > MUX_Y[0] - 0.5) & (abs(c[:, 0]) < HALF_IN + 0.1)
    print(f"ceilings to support: {area[dome].sum() / 100:.1f} cm2 inside the dome, {area[down & ~dome].sum() / 100:.1f} cm2 elsewhere")


def save(solid, path, header):
    cc.v3.save_stl(solid, path, header=header)
    raw = path.read_bytes()
    n = struct.unpack("<I", raw[80:84])[0]
    t = np.frombuffer(raw, offset=84, count=n, dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))["v"].reshape(-1, 3, 3).astype(float)
    vol = abs(np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6)
    assert abs(vol / solid.volume() - 1) < 1e-3, f"{path.name}: the STL is not the solid"
    b = np.asarray(solid.bounding_box())
    assert abs(b[2]) < 1e-3, f"{path.name} does not stand on the bed"
    print(f"wrote {path.name}: {b[3] - b[0]:.1f} x {b[4] - b[1]:.1f} x {b[5] - b[2]:.1f} mm, {solid.volume() / 1000:.1f} cm3")


if __name__ == "__main__":
    head, cover, test = build(), build_cover(), fit_test()
    check(head, cover)
    report_supports(head)
    assert len(test) == 3 and all(len(p.decompose()) == 1 for p in test), "a test piece fell apart"
    assert all(abs(p.bounding_box()[2]) < 1e-3 for p in test), "a test piece floats"
    assert len(total(test).decompose()) == 3, "the test pieces touch each other"
    print("all checks passed")
    save(head, OUT["head"], b"Compact Pi5 thermal head print ready")
    save(cover.translate([0, 0, COVER_T]), OUT["cover"], b"Compact Pi5 thermal head cover print ready")
    save(total(test), OUT["test"], b"Compact Pi5 thermal head fit test print ready")
