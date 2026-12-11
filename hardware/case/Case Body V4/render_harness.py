"""
Illustration: the whole wearable (body V4 + middle frame + top sensor plate) on the chest harness.

The case has two GoPro-style prongs on its back wall, which is the bottom when worn. They mesh
with the three prongs of the harness's J-buckle and its thumbscrew goes through all of them. The
case stands above that joint with its floor facing the chest plate.

The harness parts (chest plate, J-buckle, 1/4" adapter) are ROUGH models with typical sizes for
this kind of kit - they were not measured. The picture shows the arrangement, not exact dimensions.

Run: python render_harness.py
"""
import numpy as np
import manifold3d as m3

import build_case_body_v4 as b4
import render_v4 as rv
import stack_model as st

v3, v3frame, box = b4.v3, b4.v3frame, st.box

# ---- rough harness sizes (mm) - ESTIMATES, measure the real parts ----
JBUCKLE_OUT = 22.0       # pivot -> front face of the chest plate
PIVOT_UP = 10.0          # pivot above the bottom edge of the chest plate (from the worn photo)
PLATE_W, PLATE_H, PLATE_T = 74.0, 84.0, 5.0

BODY_RGB, FRAME_RGB, TOP_RGB = (0.33, 0.34, 0.37), (0.27, 0.43, 0.66), (0.22, 0.22, 0.24)
PLASTIC, STRAP, CHEST, METAL = (0.12, 0.12, 0.13), (0.20, 0.20, 0.22), (0.86, 0.87, 0.89), (0.75, 0.75, 0.78)


def cyl_x(d, x0, x1, y, z, seg=40):
    return m3.Manifold.cylinder(x1 - x0, d / 2, d / 2, seg).rotate([0, 90, 0]).translate([x0, y, z])


def worn(solid):
    """Body coordinates -> as worn: port wall up, back wall down, floor toward the chest."""
    return solid.transform([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]])


def worn_pt(p):
    return (p[0], -p[2], p[1])


def harness():
    mx = b4.MOUNT_X
    my, z_piv = b4.prong_axis()                             # thumbscrew axis through the case's two prongs
    y_plate = my + JBUCKLE_OUT                              # front face of the chest plate
    zc = z_piv - PIVOT_UP + PLATE_H / 2                     # middle of the chest plate
    parts = []
    parts.append((b4.j_buckle_prongs(125), PLASTIC))                                         # J-buckle's 3 prongs
    parts.append((cyl_x(5.0, mx - 22, mx + 14, my, z_piv, seg=20), METAL))                   # thumbscrew
    parts.append((cyl_x(17.0, mx - 36, mx - 22, my, z_piv), PLASTIC))                        # thumbscrew knob
    parts.append((m3.Manifold.batch_hull([box(mx - 9, mx + 9, my + 8, my + 12, z_piv + 4, z_piv + 10),
                                          box(mx - 9, mx + 9, y_plate - 8, y_plate - 6, z_piv + 8, z_piv + 22)]), PLASTIC))
    parts.append((box(mx - 15, mx + 15, y_plate - 7, y_plate, z_piv + 6, z_piv + 50), PLASTIC))   # buckle tongue
    plate = m3.Manifold.batch_hull([st.cyl_y(16, y_plate, y_plate + PLATE_T, mx + sx * (PLATE_W / 2 - 8),
                                             zc + sz * (PLATE_H / 2 - 8)) for sx in (-1, 1) for sz in (-1, 1)])
    parts.append((plate, PLASTIC))
    yb = y_plate + PLATE_T
    parts.append((box(mx - 118, mx + 118, yb - 2.5, yb, zc - 34, zc + 4), STRAP))            # chest belt
    for s in (-1, 1):                                                                        # shoulder straps
        strap = box(-19, 19, yb - 2.5, yb, 0, 85).rotate([0, s * 22, 0])
        parts.append((strap.translate([mx + s * 22, 0, zc + PLATE_H / 2 - 12]), STRAP))
    parts.append((box(mx - 120, mx + 120, yb, yb + 10, zc - 80, zc + 150), CHEST))           # the wearer's chest
    return parts, y_plate, z_piv, zc


if __name__ == "__main__":
    body = b4.build()
    frame = b4.frame_in_place()
    top = [p for p in v3frame.load_parts(v3frame.SRC) if np.asarray(p.bounding_box())[2] <= 20][0]
    top = v3frame.to_body(top)
    # in Circle V2.stl the top plate floats above the frame (exploded view): set it down on the frame
    top = top.translate([0, np.asarray(frame.bounding_box())[1] - np.asarray(top.bounding_box())[4], 0])
    tb = np.asarray(top.bounding_box())
    parts, y_plate, z_piv, zc = harness()
    stack = [(s, rgb) for _, s, rgb in st.build_stack()]
    objs = [(worn(body), BODY_RGB), (worn(frame), FRAME_RGB), (worn(top), TOP_RGB)] + \
           [(worn(s), rgb) for s, rgb in stack + parts]
    fy, mx, my = b4.FLOOR_OUT_Y, b4.MOUNT_X, b4.prong_axis()[0]
    gap = y_plate - fy
    print(f"case floor is {gap:.0f} mm in front of the chest plate; the front of the sensors is {y_plate - tb[1]:.0f} mm "
          f"from it (the unit alone, floor to sensor front: {fy - tb[1]:.0f} mm)")
    L = lambda text, p, off: (text, worn_pt(p), off)
    rv.render(objs, 0, 3, rv.OUT / "8_on_harness_side.png",
              "Worn on the chest harness, side view (harness parts are rough estimates)", width=1500, margin=260,
              labels=[L("chest", (mx, y_plate + 12, zc + 120), (20, -70)),
                      L("top tab: tie it back to the shoulder strap", (mx, fy - 2.5, 100.64 + 10), (-330, -190)),
                      L("harness chest plate", (mx, y_plate + 2.5, zc - 38), (70, 200)),
                      L("J-buckle", (mx, y_plate - 9, z_piv + 4), (-250, 210)),
                      L("the case's two prongs + the J-buckle's thumbscrew", (mx, b4.prong_axis()[0], z_piv), (-470, 110)),
                      L("case body (Jetson + batteries)", (mx, 78, 100.6), (30, -120)),
                      L("middle frame", (mx, v3.RIM_Y - 2.5, 104), (-40, -200)),
                      L("top plate with the sensors", (mx, tb[1] + 20, 78), (-130, -250)),
                      L("gap of about %d cm (estimate)" % round(gap / 10), (mx, (fy + y_plate) / 2, 70), (70, -330))])
    rv.render(objs, -52, 14, rv.OUT / "9_on_harness_front.png",
              "Worn on the chest harness, front view (ports and charger on top, switch on the side)",
              width=1500, margin=170,
              labels=[L("ports + charger jack on top", (10, 60, 100.6), (60, -110)),
                      L("sensors face forward", (0, tb[1], 50), (-60, 330)),
                      L("tie each top tab to the shoulder strap behind it", (b4.TAB_X[1], fy - 2, 100.64 + 10), (120, -150)),
                      L("thumbscrew through the case's prongs", (mx - 30, b4.prong_axis()[0], z_piv), (-250, 150)),
                      L("harness chest plate", (mx + 34, y_plate, zc - 36), (110, 120))])
