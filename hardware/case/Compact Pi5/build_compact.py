"""
Builds the compact Pi 5 case (body, middle frame, sensor head, fit test), runs the fit
simulation and writes the print-ready STL files.

Run: python build_compact.py      (needs: pip install manifold3d numpy)
"""
import numpy as np

import compact_case as cc
import compact_head as ch

bp, pm, v3 = cc.bp, cc.pm, cc.v3
OUT = {
    "body": cc.HERE / "Compact Body - print ready.stl",
    "frame": cc.HERE / "Compact Middle Frame - print ready.stl",
    "head": cc.HERE / "Compact Sensor Head - print ready.stl",
    "test": cc.HERE / "Compact Fit Test - print ready.stl",
}


def size(solid):
    b = np.asarray(solid.bounding_box())
    return b[3] - b[0], b[4] - b[1], b[5] - b[2]


def centroid(solid):
    mesh = solid.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    t = np.asarray(mesh.tri_verts)
    a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
    vol = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6
    return ((a + b + c) / 4 * vol[:, None]).sum(0) / vol.sum()


PRINT_G_PER_CM3 = 0.88          # sliced weight / model volume (Bambu Studio, 0.20 mm Standard, 2 walls, 15 % infill)
# grams; only the AI Camera (6 g) and the thermal boards (3.5 g) are official, the rest are ESTIMATES
PART_G = {"Pi 5": 46, "Active Cooler": 20, "AI HAT+ 2 + heatsink": 40, "spacers, screws": 14,
          "event camera": 25, "RGB camera": 6, "3 thermal boards": 10.5, "mux + cables": 15}


def balance(body, frame, head_b, board):
    """Weight, centre of mass and the load on the thumbscrew joint when worn: port wall down, floor on the chest
    side; the prongs are above the case (back wall, it hangs) or below it (port wall, it stands on the hook)."""
    items = [("printed body", body.volume() / 1000 * PRINT_G_PER_CM3, centroid(body)),
             ("printed frame", frame.volume() / 1000 * PRINT_G_PER_CM3, centroid(frame)),
             ("printed head", head_b.volume() / 1000 * PRINT_G_PER_CM3, centroid(head_b))]
    stack = centroid(board)
    for name in ("Pi 5", "Active Cooler", "AI HAT+ 2 + heatsink", "spacers, screws", "mux + cables"):
        items.append((name, PART_G[name], stack))
    ph = {n: s for n, s, _ in ch.placeholders()}
    items.append(("event camera", PART_G["event camera"], centroid(ch.in_body(ph["event camera"]))))
    items.append(("RGB camera", PART_G["RGB camera"], centroid(ch.in_body(ph["RGB camera"]))))
    items.append(("3 thermal boards", PART_G["3 thermal boards"], centroid(ch.in_body(ch.thermal_fan()))))
    mass = sum(m for _, m, _ in items)
    com = sum(m * c for _, m, c in items) / mass
    pb = np.asarray(cc.prongs().bounding_box())
    axis_y, axis_z = cc.prong_axis()
    hanging = cc.PRONG_WALL == "back"
    forward = axis_y - com[1]
    apart = com[2] - axis_z if hanging else axis_z - com[2]       # centre of mass below (hanging) / above the axis
    moment = mass / 1000 * 9.81 * forward / 1000
    printed = sum(m for n, m, _ in items if n.startswith("printed"))
    print("--- weight and balance when worn (estimates) ---")
    print(f"printed parts {printed:.0f} g + electronics {mass - printed:.0f} g = {mass:.0f} g")
    print(f"centre of mass: {forward:.0f} mm in front of the thumbscrew axis, {apart:.0f} mm {'below' if hanging else 'above'} it, "
          f"{com[0] - (pb[0] + pb[3]) / 2:+.0f} mm sideways from the prongs (+ = toward the microSD side)")
    print(f"load on the thumbscrew joint: {moment:.2f} N m standing still, about {3 * moment:.2f} N m at a walking jolt (3 g)")
    if hanging:
        print(f"hanging: the weight swings the case's lower edge toward the chest, where the floor rests on the harness; "
              f"with nothing behind it the cameras would tip {np.degrees(np.arctan2(forward, apart)):.0f} deg down")
    return mass, forward, apart, moment


if __name__ == "__main__":
    body, frame, head = cc.build_body(), cc.build_frame(), ch.build()
    test = cc.fit_test(body)
    head_b = ch.in_body(head)
    v3.save_stl(cc.body_print_ready(body), OUT["body"], header=b"Compact Pi5 body print ready")
    v3.save_stl(cc.frame_print_ready(frame), OUT["frame"], header=b"Compact Pi5 middle frame print ready")
    v3.save_stl(head, OUT["head"], header=b"Compact Pi5 sensor head print ready")
    v3.save_stl(bp.print_ready(test), OUT["test"], header=b"Compact Pi5 fit test print ready")
    print("wrote:", ", ".join(p.name for p in OUT.values()))
    for name, s in (("body", cc.body_print_ready(body)), ("middle frame", cc.frame_print_ready(frame)),
                    ("sensor head", head), ("fit test", bp.print_ready(test))):
        w, d, h = size(s)
        print(f"  {name:13s} {w:6.1f} x {d:5.1f} x {h:5.1f} mm on the bed, {s.volume() / 1000:6.1f} cm3")
    print(f"outline {cc.XO1 - cc.XO0:.1f} x {cc.ZO1 - cc.ZO0:.1f} mm (was 115.0 x 100.0): "
          f"{100 * (1 - (cc.XO1 - cc.XO0) * (cc.ZO1 - cc.ZO0) / 11500):.0f} % less area")
    bp.check_fit(body, frame)
    cc.check_frame(body, frame)
    bp.check_insertion(body)
    cc.check_prongs(body, frame + head_b)
    cc.check_print(body)
    board = pm.union(pm.build_board())
    print("--- sensor head ---")
    print(f"head vs body {(head_b ^ body).volume():.2f}, vs frame {(head_b ^ frame).volume():.2f}, "
          f"vs Pi + HAT {(head_b ^ board).volume():.2f} mm3 (all must be 0); "
          f"nearest part of the stack {board.min_gap(head_b, 60.0):.1f} mm below the plate")
    print(f"cable openings covered by the frame ring: {ch.check_cable_openings():.2f} mm3 (must be 0)")
    for tz in ch.GENX_SLOT_Z:
        ph = ch.placeholders(tz)
        cam, ribbon = ph[0][1], ph[1][1]
        print(f"event camera, thread {tz:.0f} mm above the plate: overlap with the head {(cam ^ head).volume():.2f} mm3, "
              f"its ribbon {(ribbon ^ head).volume():.2f} mm3 (both must be 0); module {cam.min_gap(ch.ai_mount(), 30.0):.1f} mm "
              f"from the RGB pedestal")
    print(f"head reaches {np.asarray(head.bounding_box())[4] - ch.HALF_D:.1f} mm past the body's lower edge "
          + (f"(harness prongs there: {bp.PRONG_REACH + bp.PRONG_R:.1f} mm)" if cc.PRONG_WALL == "port"
             else "(the USB-C wall; the harness prongs are on the upper wall)"))
    print("lens positions (head coordinates) and free view: nearest part of the device, in degrees off the view axis")
    pts = ch.lens_points()
    for name, (ang, what) in ch.view_clearance(head).items():
        p = pts[name]
        if name.startswith("thermal"):
            need = f"needs {ch.HALF_VIEW['thermal 55']:.0f} (55-deg sensor) / {ch.HALF_VIEW['thermal 110']:.0f} (110-deg)"
            ok = "ok" if ang > ch.HALF_VIEW["thermal 110"] else ("ok for 55-deg only" if ang > ch.HALF_VIEW["thermal 55"] else "BLOCKED")
        else:
            need = f"needs {ch.HALF_VIEW[name]:.0f}"
            ok = "ok" if ang > ch.HALF_VIEW[name] else "BLOCKED"
        print(f"  {name:20s} x {p[0]:6.1f} y {p[1]:6.1f} z {p[2]:5.1f}   free to {ang:5.1f} deg ({what}); {need}: {ok}")
    balance(body, frame, head_b, board)
    whole = body + frame + head_b
    w, t, d = size(whole)
    print(f"whole device: {w:.1f} wide x {d:.1f} (incl. prongs) x {t:.1f} mm thick (old: 122.5 x 132.1 x 100.4)")
