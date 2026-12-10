"""
Quick fit test (~5 min print) for the Case Body V3 design.

One flat coupon with the exact features used in the case body:
  - left:  M3 nut pocket (same NUT_AF / NUT_DEPTH as the corner ears) + M3 screw hole
  - right: power-plug clearance hole (same JACK_D as the port-side cutout)

Print it flat, pocket side up. Then:
  1. press an M3 nut into the hex pocket: it should need a firm push and not fall out
  2. pass the M3 screw through from below into the nut
  3. push the barrel plug through the round hole: it should pass without force
If the nut is loose or won't go in, adjust NUT_AF in build_case_body.py (+/- 0.1 mm).

Run: python build_fit_test.py   (needs: pip install manifold3d numpy)
"""
import numpy as np
import manifold3d as m3

from build_case_body import NUT_AF, NUT_DEPTH, SCREW_D, save_stl, HERE

JACK_D = 12.0                # plug-clearance test hole (the body now uses a 15 mm channel)

T = 4.0                      # plate thickness (same as nut pocket + 1.4 mm floor)
W, D = 32.0, 16.0            # plate size
NUT_X, JACK_X = 8.0, 22.0    # feature centers along the plate


def cyl(d, h, x, y, z0=-1, seg=64):
    return m3.Manifold.cylinder(h, d / 2, d / 2, seg).translate([x, y, z0])


plate = m3.Manifold.cube([W, D, T])
plate -= cyl(SCREW_D, T + 2, NUT_X, D / 2, seg=32)
plate -= cyl(NUT_AF / np.cos(np.pi / 6), NUT_DEPTH + 1, NUT_X, D / 2, z0=T - NUT_DEPTH, seg=6)
plate -= cyl(JACK_D, T + 2, JACK_X, D / 2)
assert plate.status() == m3.Error.NoError

out = HERE / "Fit test - nut + plug.stl"
save_stl(plate, out, header=b"Ershad fit test")
print(f"wrote {out.name}: {W} x {D} x {T} mm, volume {plate.volume()/1000:.2f} cm3")
