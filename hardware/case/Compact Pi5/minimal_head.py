"""
MINIMAL sensor head for the compact Pi 5 case: only what the user asked for on 2026-12-11:
  1. it holds the event camera (Prophesee GenX320 kit module, by the 1/4"-20 nut in its foot),
  2. it carries the RGB camera (Raspberry Pi AI Camera),
  3. it uses as little filament as possible.
No thermal sensors and no cover plate: a skeleton of two beams and four rails on the middle frame's four ears.

  * two BEAMS lie on the frame ring along the upper and lower edge, ear to ear;
  * four RAILS run between them across the frame's opening: two beside the event camera (its back sits
    down between them), two under the RGB camera;
  * the event camera stands upright on a low WALL near the lower edge: 1/4"-20 screw from below through a
    slot, its ribbon drops through a notch under the foot, straight down to the Pi's camera connectors;
  * the RGB camera sits beside it on four studs, lens level with the event camera's lens.

Head coordinates as compact_head: plate underside on the frame at z = 0, cameras look along +z,
x = body X - CX, y = body Z - CZ (+y = port wall = DOWN when worn). Print as is, flat on the bed, NO supports.

Run: python minimal_head.py      (needs: pip install manifold3d numpy pillow)
"""
import numpy as np
import manifold3d as m3

import compact_case as cc
import compact_head as ch

bp, pm = cc.bp, cc.pm
box = bp.box
HALF_W, HALF_D = ch.HALF_W, ch.HALF_D
OUT_STL = cc.HERE / "Compact Sensor Head MINIMAL - print ready.stl"

# ----------------------------- PARAMETERS ------------------------------------
T = 2.4                         # skeleton thickness
BEAM_W = 6.0                    # the two beams (the frame ring under them is 6.1 / 7.8 mm wide)

# event camera (official sizes, see compact_head)
GENX_X = ch.GENX_X
STACK_H, BODY_W, FOOT_W, DEPTH = ch.GENX_STACK_H, ch.GENX_BODY_W, ch.GENX_FOOT_W, ch.GENX_DEPTH
THREAD_BACK, LENS_TIP = ch.GENX_THREAD_BACK, ch.GENX_LENS_TIP
WALL_T = 4.0                    # a 1/4"-20 x 3/8" (9.5 mm) screw then reaches 5.5 mm into the nut
SIDE_GAP = 0.6                  # each side of the 30 mm camera body, between the two rails
RAIL_W = 5.5
WALL_W = BODY_W + 2 * (SIDE_GAP + RAIL_W)   # the wall's two ends stand on the two rails
REAR_POST = (4.5, 4.5, 25.0)    # the four screw posts on the camera's back: diameter, length, spacing
                                # (seen in the user's photos of the first print; length is an estimate)
GUIDE = (1.6, 5.0)              # rib on each rail's inner edge, beside the camera body: width, height
CABLE_GAP = 4.0                 # behind the wall, inside the frame's opening: the ribbon turns down here
WALL_BACK_Y = ch.frame_window()[3] - CABLE_GAP
WALL_FACE_Y = WALL_BACK_Y - WALL_T          # the foot stands on this face
NOTCH = (20.0, 9.0)             # ribbon notch under the foot: width, height above the skeleton
SLOT_W = 6.8                    # 1/4" = 6.35 mm + clearance
SLOT_Z = (17.0, 23.0)           # thread above the skeleton's top: the module's rear is then 1..7 mm above the rails
WALL_H = SLOT_Z[1] + 7.0        # above the skeleton's top
WALL_CORNER = 5.0
GUSSET = (3.0, 18.0)            # behind the wall, down to the lower beam: thickness, height
GENX_RAIL = (BODY_W / 2 + SIDE_GAP + RAIL_W / 2, RAIL_W)   # OUTSIDE the camera's width, so its back sits
                                # down between them (first print: 23 mm apart, the 30 mm camera rode on top)

# RGB camera (official sizes, see compact_head)
AI_X = ch.AI_X
AI_Y = WALL_FACE_Y - 0.4 - (STACK_H - BODY_W) - BODY_W / 2      # lens centre, level with the event camera's lens
AI_CONN_UP = True               # the board's connector edge points to the back wall (up when worn), as the user
                                # holds it on the first print; the lens stays where it was (board turned about it)
AI_STUD = (4.8, 3.5)            # diameter, height above the skeleton (the connector on the rear face is 2.75 mm)
AI_RAIL = (11.0, 4.0)           # distance from the camera centre, width (18 mm between them for the 16 mm ribbon)
AI_RIB = (1.6, 2.5)             # stiffening rib on each RGB rail's outer edge: width, height
# ------------------------------------------------------------------------------


def rect(x0, x1, y0, y1):
    return m3.CrossSection([[(x0, y0), (x1, y0), (x1, y1), (x0, y1)]])


def rails():
    out = []
    for cx, (d, w) in ((GENX_X, GENX_RAIL), (AI_X, AI_RAIL)):
        out += [(cx - d - w / 2, cx - d + w / 2), (cx + d - w / 2, cx + d + w / 2)]
    return out


def skeleton_cs():
    outline = cc.outline_cs().translate([-cc.CX, -cc.CZ])
    ears = cc.ears_cs().translate([-cc.CX, -cc.CZ])
    beams = rect(-HALF_W, HALF_W, -HALF_D, -HALF_D + BEAM_W) + rect(-HALF_W, HALF_W, HALF_D - BEAM_W, HALF_D)
    cs = (outline ^ beams) + ears
    for x0, x1 in rails():
        cs += rect(x0, x1, -HALF_D + 1.0, HALF_D - 1.0)
    return cs


def wall():
    x0, x1 = GENX_X - WALL_W / 2, GENX_X + WALL_W / 2
    yf, yb, c, top = WALL_FACE_Y, WALL_BACK_Y, WALL_CORNER, T + WALL_H
    w = m3.Manifold.batch_hull([box(x0, x1, yf, yb, 0, top - c), box(x0 + c, x1 - c, yf, yb, top - c, top)])
    gt, gh = GUSSET
    gl = HALF_D - yb
    tri = m3.CrossSection([[(0, 0), (gl, 0), (0, gh)]]).extrude(gt)              # (along +y, up, thickness)
    for x_lo in (x0, x1 - gt):
        w += tri.transform([[0, 0, 1, x_lo], [1, 0, 0, yb - 0.2], [0, 1, 0, T - 0.2]])
    nw, nh = NOTCH
    cut = box(GENX_X - nw / 2, GENX_X + nw / 2, yf - 1, yb + 1, -1, T + nh)
    r = SLOT_W / 2
    cut += box(GENX_X - r, GENX_X + r, yf - 1, yb + 1, T + SLOT_Z[0], T + SLOT_Z[1])
    for z in SLOT_Z:
        cut += m3.Manifold.cylinder(WALL_T + 2, r, r, 32).rotate([90, 0, 0]).translate([GENX_X, yb + 1, T + z])
    return w - cut


def ai_board_y():
    """(y of the board edge opposite the connector, y of the connector edge)."""
    s = -1 if AI_CONN_UP else 1
    ye = AI_Y - s * ch.AI_LENS_FROM_TOP
    return ye, ye + s * ch.AI_BOARD[1]


def ai_holes():
    ye, yc = ai_board_y()
    s = 1 if yc > ye else -1
    return [(AI_X + sx * ch.AI_HOLE_DX / 2, ye + s * r) for sx in (-1, 1) for r in ch.AI_HOLE_ROWS]


def build():
    head = m3.Manifold.extrude(skeleton_cs(), T) + wall()
    d, h = AI_STUD
    for x, y in ai_holes():
        head += m3.Manifold.cylinder(T + h, d / 2, d / 2, 32).translate([x, y, 0])
    rw, rh = AI_RIB
    dist, w = AI_RAIL
    for s in (-1, 1):
        xe = AI_X + s * (dist + w / 2)
        head += box(min(xe, xe - s * rw), max(xe, xe - s * rw), -HALF_D + 1.0, HALF_D - 1.0, T - 0.2, T + rh)
    gw, gh = GUIDE
    for s in (-1, 1):
        xa = GENX_X + s * (BODY_W / 2 + SIDE_GAP)
        head += box(min(xa, xa + s * gw), max(xa, xa + s * gw), WALL_FACE_Y - STACK_H - 2.4, WALL_FACE_Y + 0.2, T - 0.2, T + gh)
    for x, y in ai_holes():
        head -= m3.Manifold.cylinder(T + h + 2, ch.AI_PILOT_D / 2, ch.AI_PILOT_D / 2, 20).translate([x, y, -1])
    for x, y in ch.screw_xy():
        head -= m3.Manifold.cylinder(T + 2, ch.SCREW_D / 2, ch.SCREW_D / 2, 32).translate([x, y, -1])
    head = head ^ box(-200, 200, -200, 200, 0.0, 200)
    assert head.status() == m3.Error.NoError and len(head.decompose()) == 1
    return head


def placeholders(thread_z=None):
    """Stand-ins for the two cameras and their ribbons (official outlines; the lens tip is an estimate)."""
    zc = T + (sum(SLOT_Z) / 2 if thread_z is None else thread_z)
    yf, hw, zr = WALL_FACE_Y - 0.4, BODY_W / 2, zc - THREAD_BACK
    foot_h = STACK_H - BODY_W
    genx = box(GENX_X - FOOT_W / 2, GENX_X + FOOT_W / 2, yf - foot_h, yf, zr + 5, zr + DEPTH)
    genx += box(GENX_X - hw, GENX_X + hw, yf - STACK_H, yf, zr, zr + 3)
    pd, pl, ps = REAR_POST
    for sx in (-1, 1):
        for sy in (-1, 1):
            genx += m3.Manifold.cylinder(pl + 0.2, pd / 2, pd / 2, 20).translate(
                [GENX_X + sx * ps / 2, yf - foot_h - hw + sy * ps / 2, zr - pl])
    genx += box(GENX_X - hw, GENX_X + hw, yf - STACK_H, yf - foot_h, zr + 3, zr + 14)
    genx += m3.Manifold.cylinder(zc + LENS_TIP - zr - 14, 9, 9, 40).translate([GENX_X, yf - foot_h - hw, zr + 14])
    ribbon = box(GENX_X - 8, GENX_X + 8, yf, WALL_BACK_Y + 2.0, zr - 1.5, zr)             # leaves downward, through the notch
    ribbon += box(GENX_X - 8, GENX_X + 8, WALL_BACK_Y + 0.5, WALL_BACK_Y + 2.0, -6.0, zr)  # ...and turns down into the case
    top = T + AI_STUD[1]
    ye, yc = ai_board_y()
    s = 1 if yc > ye else -1

    def ybox(hw, a, b, z0, z1):
        return box(AI_X - hw, AI_X + hw, min(a, b), max(a, b), z0, z1)
    ai = ybox(12.5, ye, yc, top, top + 1.1)
    ai += ybox(6.4, ye + s * 4.2, yc, top + 1.1, top + 6.0)
    ai += m3.Manifold.cylinder(ch.AI_LENS_UP - 6.0, 2.9, 2.9, 30).translate([AI_X, AI_Y, top + 6.0])
    ai += ybox(9.8, yc - s * 5.71, yc, top - 2.75, top)
    ai_ribbon = ybox(8, yc, yc + s * 2.0, -6.0, top - 0.3)
    return [("event camera", genx, (0.75, 0.20, 0.18)), ("event camera ribbon", ribbon, (0.95, 0.60, 0.15)),
            ("RGB camera", ai, (0.15, 0.50, 0.25)), ("RGB camera ribbon", ai_ribbon, (0.95, 0.60, 0.15))]


def lens_points():
    zc = T + sum(SLOT_Z) / 2
    return {"GenX320": np.array([GENX_X, WALL_FACE_Y - 0.4 - (STACK_H - BODY_W) - BODY_W / 2, zc + LENS_TIP]),
            "AI Camera": np.array([AI_X, AI_Y, T + AI_STUD[1] + ch.AI_LENS_UP])}


def view_clearance(head):
    """Smallest angle off each camera's view axis at which any part of the device appears."""
    ph = placeholders()
    cloud = {"head": head, **{n: s for n, s, _ in ph}}
    cloud = {n: np.asarray(s.refine_to_length(2.0).to_mesh().vert_properties)[:, :3] for n, s in cloud.items()}
    own = {"GenX320": ("event camera", "event camera ribbon"), "AI Camera": ("RGB camera", "RGB camera ribbon")}
    out = {}
    for name, p in lens_points().items():
        best = (180.0, "")
        for other, pts in cloud.items():
            if other in own[name]:
                continue
            d = pts - p
            keep = d[:, 2] > 0.5
            if keep.any():
                ang = np.degrees(np.arccos(np.clip(d[keep, 2] / np.linalg.norm(d[keep], axis=1), -1, 1))).min()
                if ang < best[0]:
                    best = (float(ang), other)
        out[name] = best
    return out


if __name__ == "__main__":
    head = build()
    cc.v3.save_stl(head, OUT_STL, header=b"Compact Pi5 minimal sensor head print ready")
    b = np.asarray(head.bounding_box())
    full = ch.build()
    print(f"wrote {OUT_STL.name}: {b[3] - b[0]:.1f} x {b[4] - b[1]:.1f} x {b[5] - b[2]:.1f} mm on the bed, "
          f"{head.volume() / 1000:.1f} cm3 (full head with thermal fan: {full.volume() / 1000:.1f} cm3)")
    body, frame = cc.build_body(), cc.build_frame()
    board = pm.union(pm.build_board())
    zones = pm.union(pm.camera_cables())
    head_b = ch.in_body(head)
    print(f"head vs body {(head_b ^ body).volume():.2f}, vs frame {(head_b ^ frame).volume():.2f}, vs Pi + HAT "
          f"{(head_b ^ board).volume():.2f}, vs camera-cable zones {(head_b ^ zones).volume():.2f} mm3 (all must be 0)")
    fx = sorted((x - cc.CX, z - cc.CZ) for x, z in cc.ear_xz())
    print(f"ear holes: head and frame at the same 4 points: {np.allclose(sorted(ch.screw_xy()), fx)}")
    for tz in SLOT_Z:
        ph = {n: s for n, s, _ in placeholders(tz)}
        rear = T + tz - THREAD_BACK
        cam_b = ch.in_body(ph['event camera'])
        print(f"event camera, thread {tz:.0f} mm above the skeleton: module/head {(ph['event camera'] ^ head).volume():.2f}, "
              f"ribbon/head {(ph['event camera ribbon'] ^ head).volume():.2f}, ribbon/frame "
              f"{(ch.in_body(ph['event camera ribbon']) ^ frame).volume():.2f}, module/frame {(cam_b ^ frame).volume():.2f}, "
              f"module/Pi + HAT {(cam_b ^ board).volume():.2f}, module/camera-cable zones {(cam_b ^ zones).volume():.2f} mm3 (all must be 0); "
              f"its back board is {rear:.1f} mm and its screw posts {rear - REAR_POST[1]:.1f} mm above the frame's top")
    ph = {n: s for n, s, _ in placeholders()}
    print(f"RGB camera: board/head {(ph['RGB camera'] ^ head).volume():.2f}, ribbon/head {(ph['RGB camera ribbon'] ^ head).volume():.2f}, "
          f"ribbon/frame {(ch.in_body(ph['RGB camera ribbon']) ^ frame).volume():.2f} mm3 (all must be 0); "
          f"{ph['RGB camera'].min_gap(ph['event camera'], 40.0):.1f} mm from the event camera")
    hy = sorted({round(y, 2) for _, y in ai_holes()})
    fw = ch.frame_window()
    print(f"RGB camera studs at y {hy} (0 = middle of the head, rails run {-HALF_D + 1:.1f}..{HALF_D - 1:.1f}); board y "
          f"{min(ai_board_y()):.2f}..{max(ai_board_y()):.2f}, connector edge at {ai_board_y()[1]:.2f}; frame opening y {fw[2]:.1f}..{fw[3]:.1f}; "
          f"RGB ribbon vs Pi + HAT {(ch.in_body(ph['RGB camera ribbon']) ^ board).volume():.2f} mm3, "
          f"{ch.in_body(ph['RGB camera ribbon']).min_gap(frame, 20.0):.1f} mm from the frame")
    cams = ch.in_body(ph["event camera"] + ph["RGB camera"])
    print(f"cameras vs body / frame / Pi + HAT: {(cams ^ body).volume():.2f} / {(cams ^ frame).volume():.2f} / {(cams ^ board).volume():.2f} mm3")
    zone_b = np.asarray(zones.bounding_box())
    print(f"the Pi's camera cables come up at x {zone_b[0] - cc.CX:.1f}..{zone_b[3] - cc.CX:.1f}, y {zone_b[2] - cc.CZ:.1f}..{zone_b[5] - cc.CZ:.1f}; "
          f"notch x {GENX_X - NOTCH[0] / 2:.1f}..{GENX_X + NOTCH[0] / 2:.1f}, wall y {WALL_FACE_Y:.1f}..{WALL_BACK_Y:.1f}")
    rl = rails()
    print(f"event camera seat: {rl[1][0] - rl[0][1]:.1f} mm between the two rails for the {BODY_W:.0f} mm body, wall {WALL_W:.1f} mm wide "
          f"(x {GENX_X - WALL_W / 2:.1f}..{GENX_X + WALL_W / 2:.1f}), {rl[2][0] - rl[1][1]:.1f} mm to the RGB camera's rail, "
          f"{HALF_W + GENX_X - WALL_W / 2:.1f} mm inside the head's side edge")
    pts = lens_points()
    for name, (ang, what) in view_clearance(head).items():
        need = ch.HALF_VIEW[name]
        print(f"  {name:10s} lens at x {pts[name][0]:6.1f} y {pts[name][1]:6.1f} z {pts[name][2]:5.1f}: free to {ang:5.1f} deg ({what}), "
              f"needs {need:.0f}: {'ok' if ang > need else 'BLOCKED'}")
    whole = body + frame + head_b + cams
    wb = np.asarray(whole.bounding_box())
    print(f"whole device with cameras: {wb[3] - wb[0]:.1f} wide x {wb[5] - wb[2]:.1f} (incl. prongs) x {wb[4] - wb[1]:.1f} mm thick")

    from render_compact import render, up, hp, worn, OUT, BODY_RGB, FRAME_RGB, HEAD_RGB, WORN
    cam_objs = [(ch.in_body(s), rgb) for _, s, rgb in placeholders()]
    stack = [(s, rgb) for _, s, rgb in pm.build_board()]
    gx, ai = pts["GenX320"], pts["AI Camera"]
    HEAD2 = (0.85, 0.45, 0.10)
    render([(body, BODY_RGB), (frame, FRAME_RGB), (head_b, HEAD2)] + cam_objs + stack, 238, 30, OUT / "m1_minimal_camera_side.png",
           "Minimal head (orange) on the device: event camera on its wall, RGB camera on four studs, nothing else",
           labels=[("event camera", hp(gx[0], gx[1], gx[2]), (120, -110)), ("RGB camera", hp(ai[0], ai[1], ai[2]), (90, -70))])
    render([(head, HEAD2)], 215, 38, OUT / "m2_minimal_as_printed.png",
           "Minimal head as it prints: two beams, four rails, the wall with screw slot and ribbon notch, four studs",
           labels=[("1/4\" screw slot", (GENX_X, WALL_BACK_Y, T + sum(SLOT_Z) / 2), (-60, -110)),
                   ("ribbon notch", (GENX_X, WALL_BACK_Y, T + 4), (-190, 60)),
                   ("RGB camera studs", (AI_X + 10.5, max(y for _, y in ai_holes()), T + AI_STUD[1]), (60, -60))])
    objs = [(s.transform(WORN), rgb) for s, rgb in [(body, BODY_RGB), (frame, FRAME_RGB), (head_b, HEAD2)] + cam_objs + stack]
    render(objs, 62, 14, OUT / "m3_minimal_as_worn.png",
           ("As worn on the chest, hanging from the harness prongs (USB-C wall down): the two cameras side by side, lenses level"
            if cc.PRONG_WALL == "back" else
            "As worn on the chest (ports and harness prongs down): the two cameras side by side, lenses level"))
    render([(body, BODY_RGB), (frame, FRAME_RGB), (head_b, HEAD2)] + cam_objs + stack, 58, 24, OUT / "m4_minimal_port_side.png",
           "From below when worn: the event camera's screw is reached behind the wall, between the two gussets",
           labels=[("1/4\" screw goes in here", hp(GENX_X, WALL_BACK_Y, T + sum(SLOT_Z) / 2), (60, -90))])
    # straight from above, turned like the user's photo of the first print (event camera wall at the top left)
    turn = lambda solid: solid.rotate([0, 0, 180])
    tp = lambda x, y, z: (-x, -y, z)
    hs = sorted(ai_holes(), key=lambda q: (q[1], q[0]))
    yc = ai_board_y()[1]
    render([(turn(head), HEAD2)], 90, 0, OUT / "m5_minimal_top_studs.png",
           "Minimal head from above, held as in your photo: the four RGB camera studs after the move",
           labels=[("lower pair: the camera's holes beside the lens", tp(hs[1][0], hs[1][1], T + AI_STUD[1]), (-420, 130)),
                   ("upper pair", tp(hs[3][0], hs[3][1], T + AI_STUD[1]), (60, -90)),
                   ("event camera wall", tp(GENX_X, WALL_FACE_Y, T + WALL_H), (-40, -90))])
    render([(turn(head), HEAD2)] + [(turn(s_), rgb) for n, s_, rgb in placeholders() if n.startswith("RGB")], 90, 0,
           OUT / "m6_minimal_top_camera.png",
           "Same view with the RGB camera on its studs: ribbon leaves toward the bottom of the picture",
           labels=[("ribbon leaves here", tp(AI_X, yc, T), (60, 110)),
                   ("lens, level with the event camera's lens", tp(AI_X, AI_Y, T + 12), (-380, 60))])
