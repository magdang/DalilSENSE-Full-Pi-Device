"""
Second prototype - MIDDLE FRAME for the Raspberry Pi 5 case.

The V3 thin middle frame (Case Body V3/build_middle_frame.py: 5 mm deck, snap
clips, countersunk M3 corner holes for the top plate) with ONE change: a second
ribbon slot for the GenX320 event-camera cable, next to the existing RGB-camera
slot on the +X short wall.

  RGB camera cable  -> slot at body Z 52..72 (unchanged from V3)
  GenX320 cable     -> new slot at body Z 32..50: 18 mm wide for the 16 mm
                       "Standard" end of the Raspberry Pi Standard-Mini cable,
                       kept 2 mm from the RGB slot and 2 mm from the snap clip at Z 20..30

Both slots are 1.5 mm deep grooves in the underside of the deck: the flat cable
lies in the groove between the frame and the body rim. Inside the case the
cables rise straight up from the Pi's two camera connectors (kept clear in
build_case_body_pi5.py) and run under the deck to the slots. The Pi end of each
cable is the narrow 22-pin "Mini" end.

2026-12-11: the body was corrected (the Pi had been modelled mirrored) and made 10 mm deeper for the
AI HAT+ 2. The frame did NOT change: the body's rim, clip windows and tab notches are the same, and the
frame never depended on which way round the Pi sits. With the sensor head, both camera cables go up
through the deck window; the two side slots are now on the microSD side and are optional.

Run: python build_middle_frame_pi5.py   (needs: pip install manifold3d numpy)
"""
import sys
from pathlib import Path

import numpy as np
import manifold3d as m3

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "Case Body V3"))
import build_middle_frame as v3frame   # noqa: E402
from build_case_body import box, save_stl   # noqa: E402

OUT_PRINT = HERE / "Middle Frame Pi5 - print ready.stl"
OUT_ASSEMBLY = HERE / "Middle Frame Pi5 - assembly position.stl"

GENX_NOTCH_Z_BODY = (32.0, 50.0)       # body Z, along the +X short wall
GENX_NOTCH_H = v3frame.RIBBON_NOTCH_H  # 1.5 mm, same as the RGB slot

to_body = v3frame.to_body


def build():
    frame = v3frame.build()
    y0, y1 = 50.64 - GENX_NOTCH_Z_BODY[1], 50.64 - GENX_NOTCH_Z_BODY[0]     # body Z -> frame y
    frame -= box(50.0, 62.0, y0, y1, v3frame.RIM_Z - GENX_NOTCH_H, v3frame.RIM_Z + 1)
    assert frame.status() == m3.Error.NoError
    assert len(frame.decompose()) == 1
    return frame


if __name__ == "__main__":
    frame = build()
    lo = np.asarray(frame.bounding_box())[:3]
    save_stl(frame.translate([-lo[0], -lo[1], -lo[2]]), OUT_PRINT, header=b"Middle frame Pi5")
    save_stl(to_body(frame), OUT_ASSEMBLY, header=b"Middle frame Pi5 assembly")
    removed = v3frame.build().volume() - frame.volume()
    print(f"wrote {OUT_PRINT.name}: volume {frame.volume()/1000:.1f} cm3, one piece")
    print(f"GenX320 slot: body Z {GENX_NOTCH_Z_BODY[0]}..{GENX_NOTCH_Z_BODY[1]}, {GENX_NOTCH_H} mm deep "
          f"({removed:.0f} mm3 removed); RGB slot unchanged at Z {v3frame.RIBBON_Z_BODY}")
