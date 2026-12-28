"""
ALL-INSIDE sensor head for the compact Pi 5 case (2026-12-26): the event camera, the RGB camera and the
three thermal cameras all stand inside the case's outline (96.5 x 70.1 mm), so that a front cover could close it.

Layout, seen from the front as worn:
  * EVENT camera: top left, in its own column. Camera, wall and the GoPro-to-1/4" adapter below it take 66 of the
    70 mm. As in the 133 mm version the camera stands 5 mm further out, so the posts on its back pass over the plate.
  * THERMAL dome: top right, three MLX90640 at -20 / 0 / +20 deg, facets narrowed from 23.6 to 20.6 mm.
  * RGB camera: under the dome, connector edge UP (its ribbon drops into the case between dome and board).

NO MUX: it does not fit in the narrower dome, and under the plate the two ribbons are in its way. The three thermal
cameras go to three I2C buses on the Pi's header instead (i2c1-pi5, i2c2-pi5, i2c3-pi5 overlays). NOT TESTED on the Pi
yet, and mlxget still expects a mux.

Print as it is: flat back on the bed, WITH supports inside the dome (its back is open, so they come out).

Run: python inside_head.py      (needs: pip install manifold3d numpy pillow)
"""
import numpy as np
import manifold3d as m3

import thermal_head as th           # helpers only; its positions are replaced below

cc, ch, mh, pm = th.cc, th.ch, th.mh, th.pm
box, cyl, hexagon, total = cc.box, th.cyl, th.hexagon, th.total
T, HALF_W, HALF_D = mh.T, ch.HALF_W, ch.HALF_D

OUT_STL = cc.HERE / "Compact Sensor Head INSIDE - print ready.stl"

# ----------------------------- PARAMETERS ------------------------------------
APOTHEM = 58.5                  # 20.6 mm facets: 1.0 mm of plastic each side of the 18.6 mm board pockets
FACET_TOP = 24.0
DOME_LEN = 39.1                 # end wall 2.5 + 0.8 + board 25.4 + 0.4 + plugs 7.5 + end wall 2.5
EVENT_EDGE = 0.5                # event camera's top below the plate's upper edge
RIBBON_GAP = 3.5                # dome -> RGB board: its ribbon turns down here
SKIN = 1.2                      # closed back plate between the rails and beams (which stay 2.4): no see-through openings
SLOT_Z, NOTCH_H, GUSSET, GUIDE = (22.0, 26.0), 13.0, (3.0, 24.0), (1.6, 9.0)     # as in the 133 mm version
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
mh.AI_Y = DOME_Y[1] + RIBBON_GAP + ch.AI_BOARD[1] - ch.AI_LENS_FROM_TOP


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
    for x, y in ch.screw_xy():
        head -= cyl(ch.SCREW_D / 2, T + 2, x, y, -1, 32) + cyl(3.4, 60, x, y, T, 32)       # hole, and room for the screw's head and the driver
    return head ^ box(-200, 200, -200, 200, 0, 200)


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
    for k, ang in enumerate(ch.facet_angles()):
        m = ch.facet_frame(ang).tolist()
        pcb = box(-8.89, 8.89, -12.7, 12.7, -1.7, -0.1) - total(cyl(1.25, 4, a * 6.35, b * 10.16, -3) for a in (-1, 1) for b in (-1, 1))
        can = cyl(4.65, 11.25, 0, 0, 0, 40) - cyl(3.2, 9, 0, 0, 6, 40)
        back = box(-3, 3, 7.9, 12.6, -4.7, -1.7) + box(-2.6, 2.6, 12.7, 17.0, -4.5, -1.9)
        shanks = total(cyl(2.4, 1.6, a * 6.35, b * 10.16, -0.09) + cyl(0.84, 6.0, a * 6.35, b * 10.16, -6.0) for a in (-1, 1) for b in (-1, 1))
        out += [(f"thermal {k + 1} board", pcb.transform(m), teal), (f"thermal {k + 1} lens", can.transform(m), (0.20, 0.75, 0.80)),
                (f"thermal {k + 1} plug", back.transform(m), dark), (f"thermal {k + 1} screws", shanks.transform(m), grey)]
    return out


def check(head):
    body, frame, stack = cc.build_body(), cc.build_frame(), pm.union(pm.build_board())
    assert head.status() == m3.Error.NoError and len(head.decompose()) == 1, "the head is not one piece"
    mounted = parts()
    solids = [("head", head)] + [(n, s) for n, s, _ in mounted]
    for name, s in solids:
        b = ch.in_body(s)
        for what, other in (("body", body), ("frame", frame), ("Pi + HAT", stack)):
            assert (b ^ other).volume() < 0.05, f"{name} hits the {what}: {(b ^ other).volume():.2f} mm3"
        if name != "head":
            assert (s ^ head).volume() < 0.05, f"{name} hits the head: {(s ^ head).volume():.2f} mm3"
    fixed = [(n, s) for n, s in solids[1:] if not n.startswith("tool")]
    for i, (n, s) in enumerate(fixed):
        for n2, s2 in fixed[i + 1:]:
            assert (s ^ s2).volume() < 0.05, f"{n} hits {n2}: {(s ^ s2).volume():.2f} mm3"
    for zs in SLOT_Z:
        for n, s, _ in mh.placeholders(thread_z=zs):
            if n.startswith("event"):
                assert (s ^ head).volume() < 0.05 and (ch.in_body(s) ^ frame).volume() < 0.05, f"{n} hits the head or frame at thread {zs}"
    print(f"no collisions: {len(solids)} parts against body, frame, Pi + HAT and head")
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


if __name__ == "__main__":
    from render_compact import BODY_RGB, FRAME_RGB, OUT, WORN, hp, render, worn
    head = build()
    ok = check(head)
    print("all checks passed" if ok else "A VIEW IS BLOCKED")
    assert ok, "not saved: a view is blocked"
    mesh = head.to_mesh()                                           # ceilings flatter than 45 deg: they need supports
    v = np.asarray(mesh.vert_properties)[:, :3].astype(float)[np.asarray(mesh.tri_verts)]
    n = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    area = np.linalg.norm(n, axis=1) / 2
    down = (n[:, 2] < -0.708 * 2 * area) & (v.mean(1)[:, 2] > 0.05)
    in_dome = down & (v.mean(1)[:, 1] < DOME_Y[1]) & (v.mean(1)[:, 0] > DOME_X - HALF_OUT)
    print(f"ceilings to support: {area[in_dome].sum() / 100:.1f} cm2 inside the dome, {area[down & ~in_dome].sum() / 100:.1f} cm2 elsewhere")
    th.save(head, OUT_STL, b"Compact Pi5 all-inside head print ready")
    W = lambda s: ch.in_body(s).transform(WORN)
    case = [(cc.build_body().transform(WORN), BODY_RGB), (cc.build_frame().transform(WORN), FRAME_RGB)]
    front = [(W(head), (0.93, 0.52, 0.13))] + [(W(s), c) for n, s, c in parts() if not n.startswith("tool")]
    lens = {k: worn(hp(*v)) for k, v in mh.lens_points().items()}
    labels = [("RGB camera", lens["AI Camera"], (60, 90)), ("event camera", lens["GenX320"], (-260, -150)),
              ("3 thermal cameras, 20 degrees apart", worn(hp(DOME_X, sum(DOME_Y) / 2, T + FACET_TOP + 11)), (40, -190))]
    render(case + front, 62, 14, OUT / "i1_inside_as_worn.png", "All-inside head (preview), as worn: nothing reaches past the case's outline", labels=labels)
    render(case + front, 90, 0, OUT / "i2_inside_front.png", "All-inside head (preview), from the front", labels=labels)
