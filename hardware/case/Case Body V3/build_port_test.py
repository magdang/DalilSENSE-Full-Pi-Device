"""
Port-wall test strip: the port-side ~21 mm of Case Body V3 (full width, full
height), printed floor-down. Push it against the Jetson's ports to check:
  - the barrel plug goes fully into the jack (15 mm channel)
  - the TP-Link dongle fits (lowered notch)
  - HDMI/DP/USB/Ethernet line up with the openings
  - the jack-side rib holds the board edge where the jack lines up

Run: python build_port_test.py   (needs: pip install manifold3d numpy)
"""
import numpy as np

import build_case_body as b

STRIP_Z0 = 80.0   # keep body Z 80 .. 100.64 (port wall at Z 94.3..100.6)


def build():
    body = b.build()
    strip = body ^ b.box(-70, 70, 30, 80, STRIP_Z0, 120)
    return strip


if __name__ == "__main__":
    strip = build()
    out = b.HERE / "Port wall test - print ready.stl"
    b.save_stl(b.print_ready(strip), out, header=b"Ershad port wall test")
    lo, hi = np.asarray(b.print_ready(strip).bounding_box()).reshape(2, 3)
    print(f"wrote {out.name}: {hi[0]-lo[0]:.1f} x {hi[1]-lo[1]:.1f} x {hi[2]-lo[2]:.1f} mm, "
          f"volume {strip.volume()/1000:.1f} cm3, pieces: {len(strip.decompose())}")
