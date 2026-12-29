"""Validate and export the Compact Pi 5 case with the current INSIDE head.

Run: python build_compact.py --output-dir /tmp/compact-pi5
"""
import numpy as np

import compact_case as cc
import inside_head as ih

bp, pm = cc.bp, cc.pm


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


def balance(body, frame, head_b, board, mounted):
    """Weight, centre of mass and the load on the thumbscrew joint when worn: port wall down, floor on the chest
    side; the prongs are above the case (back wall, it hangs) or below it (port wall, it stands on the hook)."""
    items = [("printed body", body.volume() / 1000 * PRINT_G_PER_CM3, centroid(body)),
             ("printed frame", frame.volume() / 1000 * PRINT_G_PER_CM3, centroid(frame)),
             ("printed head", head_b.volume() / 1000 * PRINT_G_PER_CM3, centroid(head_b))]
    stack = centroid(board)
    for name in ("Pi 5", "Active Cooler", "AI HAT+ 2 + heatsink", "spacers, screws", "mux + cables"):
        items.append((name, PART_G[name], stack))
    parts = {name: solid for name, solid, _ in mounted}
    for name in ("event camera", "RGB camera"):
        items.append((name, PART_G[name], centroid(ih.ch.in_body(parts[name]))))
    thermal = sum(centroid(ih.ch.in_body(parts[f"thermal {k} board"])) for k in (1, 2, 3)) / 3
    items.append(("3 thermal boards", PART_G["3 thermal boards"], thermal))
    mass = sum(m for _, m, _ in items)
    com = sum(m * c for _, m, c in items) / mass
    pb = np.asarray(cc.prongs().bounding_box())
    axis_y, axis_z = cc.prong_axis()
    hanging = cc.PRONG_WALL == "back"
    forward = axis_y - com[1]
    apart = com[2] - axis_z if hanging else axis_z - com[2]       # centre of mass below (hanging) / above the axis
    moment = mass / 1000 * 9.81 * forward / 1000
    printed = sum(m for n, m, _ in items if n.startswith("printed"))
    print("--- weight and balance when worn (estimates, excluding the IMU) ---")
    print(f"printed parts {printed:.0f} g + electronics {mass - printed:.0f} g = {mass:.0f} g")
    print(f"centre of mass: {forward:.0f} mm in front of the thumbscrew axis, {apart:.0f} mm {'below' if hanging else 'above'} it, "
          f"{com[0] - (pb[0] + pb[3]) / 2:+.0f} mm sideways from the prongs (+ = toward the microSD side)")
    print(f"load on the thumbscrew joint: {moment:.2f} N m standing still, about {3 * moment:.2f} N m at a walking jolt (3 g)")
    if hanging:
        print(f"hanging: the weight swings the case's lower edge toward the chest, where the floor rests on the harness; "
              f"with nothing behind it the cameras would tip {np.degrees(np.arctan2(forward, apart)):.0f} deg down")
    return mass, forward, apart, moment


if __name__ == "__main__":
    output = ih.output_directory("Rebuild the Compact Pi 5 case with the INSIDE head")
    body, frame, head = cc.build_body(), cc.build_frame(), ih.build()
    head_b = ih.ch.in_body(head)
    fit = bp.check_fit(body, frame)
    for name, overlap in fit.items():
        if "_vs_" in name:
            assert abs(overlap) < 0.05, f"{name}: {overlap:.2f} mm3 overlap"
    seated, catches, sideways = cc.check_frame(body, frame)
    assert abs(seated) < 0.05 and catches == len(cc.SNAPS) and sideways > 0, "the frame does not seat and lock"
    assert all(abs((screw ^ body).volume()) < 0.05 for _, screw in cc.lock_parts()), "a lock screw hits the body"
    assert abs(bp.check_insertion(body)) < 0.05, "the Pi hits the body during insertion"
    assert cc.check_prongs(body, frame + head_b) is not None, "the harness hook does not fit"
    cc.check_print(body)
    body_ready = cc.body_print_ready(body)
    assert cc.loose_until(body_ready) == 0, "the body has disconnected layers"
    head_test = ih.checked_fit_test(head, body, frame)
    body_test = bp.print_ready(cc.fit_test(body))

    board = pm.union(pm.build_board())
    balance(body, frame, head_b, board, ih.parts())
    w, t, d = size(body + frame + head_b)
    print(f"whole device: {w:.1f} wide x {d:.1f} (incl. prongs) x {t:.1f} mm thick")
    with ih.stage_exports(output) as stage:
        ih.th.save(body_ready, stage / "Compact Body - print ready.stl", b"Compact Pi5 body print ready")
        ih.th.save(cc.frame_print_ready(frame), stage / "Compact Middle Frame - print ready.stl",
                   b"Compact Pi5 middle frame print ready")
        ih.th.save(body_test, stage / "Compact Fit Test - print ready.stl", b"Compact Pi5 fit test print ready")
        ih.save_head(head, head_test, stage)
