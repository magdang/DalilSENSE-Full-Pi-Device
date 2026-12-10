"""
Slide-in back spacer for a case body that has NO back stop (e.g. the body
already printed). Drop it in against the back wall (opposite the ports),
behind the Jetson board: it fills the measured 10 mm gap so the board stays
pushed into the port openings. Same size as the built-in back stop.

Print flat, ~10 min. Run: python build_back_spacer.py
"""
import numpy as np
import manifold3d as m3

import build_case_body as b

L = b.BACK_STOP_X1 - b.BACK_STOP_X0    # 58 mm long (fits between the vent-slot groups)
T = b.BACK_STOP_T                      # 9.5 mm (fills the gap)
H = b.BACK_STOP_H                      # 8.5 mm tall
CHAMFER = 1.0                          # softened top edges so it slides in easily


def build():
    # extrude a chamfered profile (T x H) along L
    prof = m3.CrossSection([[(0, 0), (T, 0), (T, H - CHAMFER), (T - CHAMFER, H),
                             (CHAMFER, H), (0, H - CHAMFER)]])
    bar = m3.Manifold.extrude(prof, L)              # profile in XY, length along Z
    bar = bar.rotate([0, 90, 0])                    # length along X, height along Y
    bar = bar.rotate([90, 0, 0])                    # lay it flat: height along Z
    lo = np.asarray(bar.bounding_box())[:3]
    return bar.translate([-lo[0], -lo[1], -lo[2]])


if __name__ == "__main__":
    s = build()
    lo, hi = np.asarray(s.bounding_box()).reshape(2, 3)
    out = b.HERE / "Back spacer - print ready.stl"
    b.save_stl(s, out, header=b"Ershad back spacer")
    print(f"wrote {out.name}: {hi[0]-lo[0]:.1f} x {hi[1]-lo[1]:.1f} x {hi[2]-lo[2]:.1f} mm, "
          f"volume {s.volume()/1000:.2f} cm3")
