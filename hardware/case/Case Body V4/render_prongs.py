"""
Close-up illustration: the case's two prongs meshed with the J-buckle's three prongs (worn orientation).
The J-buckle is a rough model with standard GoPro sizes (3.0 mm prongs, 3.2 mm slots) - not measured.

Run: python render_prongs.py
"""
import numpy as np
import manifold3d as m3
import build_case_body_v4 as b4
import render_v4 as rv
import stack_model as st
from render_harness import worn, worn_pt, cyl_x

box = st.box
mx = b4.MOUNT_X
yc, zc = b4.prong_axis()
fy = b4.FLOOR_OUT_Y
body = b4.build() ^ box(mx - 42, mx + 42, fy - 42, fy + 1, zc - 12, b4.BACK_OUT_Z + 22)

JB = (0.90, 0.50, 0.12)
jb = m3.Manifold()
for x0 in (mx - 7.7, mx - 1.5, mx + 4.7):
    jb += m3.Manifold.batch_hull([cyl_x(15.0, x0, x0 + 3.0, yc, zc), box(x0, x0 + 3.0, yc - 7.5, yc + 7.5, zc - 12, zc - 11)])
jb += box(mx - 11, mx + 11, yc - 7.5, yc + 7.5, zc - 34, zc - 9.5)
overlap = (jb ^ body).volume()
print(f"model J-buckle vs case overlap: {overlap:.3f} mm3; side clearance per face: {(3.2 - b4.PRONG_T) / 2:.2f} mm")

screw = cyl_x(5.0, mx - 9, mx + 9, yc, zc, seg=24)
nut = cyl_x(9.0, mx - 12.5, mx - 7.7, yc, zc, seg=6)
knob = cyl_x(12.0, mx + 7.7, mx + 24, yc, zc) + cyl_x(20.0, mx + 24, mx + 36, yc, zc, seg=8)
objs = [(worn(body), rv.BODY_RGB), (worn(jb), JB), (worn(screw), (0.78, 0.78, 0.8)), (worn(nut), (0.78, 0.78, 0.8)),
        (worn(knob), (0.13, 0.13, 0.14))]
L = lambda text, p, off: (text, worn_pt(p), off)
rv.render(objs, -78, -6, rv.OUT / "10_prongs_meshed.png",
          "How the mount goes together: the J-buckle's 3 prongs (orange) around the case's 2 prongs (grey)",
          width=1400, margin=230,
          labels=[L("case's 2 prongs sit INSIDE the J-buckle's 2 slots", (mx - 3.1, yc - 7.5, zc + 4), (-210, -150)),
                  L("J-buckle's middle prong goes BETWEEN the case's prongs", (mx, yc - 7.5, zc - 6), (-150, 130)),
                  L("thumbscrew goes through all five", (mx + 16, yc - 6, zc), (80, -130)),
                  L("nut side of the J-buckle", (mx - 10, yc - 4, zc), (-250, -50)),
                  L("J-buckle (clips into the chest plate)", (mx + 6, yc - 7.5, zc - 26), (120, 60)),
                  L("case body (back wall, the bottom when worn)", (mx + 28, fy - 30, b4.BACK_OUT_Z + 8), (-40, -90))])
