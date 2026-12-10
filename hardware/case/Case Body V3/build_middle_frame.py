"""
Ershad wearable - MIDDLE FRAME, version 3 (thin).

Takes the original middle frame out of "3D Model 4/3D Model/Circle V2.stl"
(the file holds two separate solids: top plate + sensor half-cylinder, and this
frame) and:
  1. THIN: removes the 4.28 mm skirt between the deck and the body rim. Only the
     4 mm deck (with its window and the 4 corner M3 holes) stays, so the frame
     rises 4 mm above the body instead of 8.3 mm (~48 %). Stack for the corner
     screws: top plate 5 + frame 4 + nut 2.4 = 11.4 mm -> M3 x 12..16 fits.
  2. Everything that hung below the skirt (the 3 original snap tabs) moves up
     by the same 4.28 mm, so it still lands in the body's notches.
  3. Adds the 5 extra snap clips (defined once in build_case_body.py, so clip and
     body window always match).
  4. Recreates the countersinks under the 4 corner holes (90 deg, for the
     flat-head M3 screws), now at the underside of the 4 mm deck.
  5. Ribbon-cable notch on the jack-side short wall, now cut into the underside
     of the deck (the skirt it used to be in is gone).

Frame coordinates are the original Circle V2 ones (deck top at z=30, top plate
sits on it). Mapping to body (build_case_body.py) coordinates:
    X_body = x + 4.5,   Y_body = z + 2.28 + SKIRT_REMOVED,   Z_body = 50.64 - y

Run: python build_middle_frame.py   (needs: pip install manifold3d numpy)
"""
import struct
from pathlib import Path

import numpy as np
import manifold3d as m3

from build_case_body import save_stl, box, build as build_body, snap_parts

HERE = Path(__file__).resolve().parent
SRC = Path.home() / "Desktop" / "3D Model 4" / "3D Model" / "Circle V2.stl"
OUT_PRINT = HERE / "Middle Frame V3 - print ready.stl"
OUT_ASSEMBLY = HERE / "Middle Frame V3 - assembly position.stl"

# ----------------------------- PARAMETERS ------------------------------------
DECK_TOP_Z = 30.0               # top face (the top plate sits here)
DECK_BOTTOM_Z = 35.0            # underside: 4 mm deck + 1 mm of the old skirt ring = 5.0 mm, same as the top plate
SKIRT_BOTTOM_Z = 38.28          # original face that sat on the body rim
THIN = True                     # remove the skirt
SKIRT_REMOVED = (SKIRT_BOTTOM_Z - DECK_BOTTOM_Z) if THIN else 0.0   # 4.28 mm
RIM_Z = SKIRT_BOTTOM_Z - SKIRT_REMOVED                              # face on the body rim

# corner M3 holes (centres from the plates' model) + countersink for flat heads
CORNER_HOLES = [(-55.82, 49.31), (55.69, 49.21), (-55.82, -49.09), (55.71, -49.19)]
HOLE_D = 3.6                    # M3 clearance
CSK_D = 6.6                     # flat-head M3 head is ~5.5-6 mm; 90 deg cone
CSK_DEPTH = (CSK_D - HOLE_D) / 2

# original tabs to remove (frame x, y centre; everything below the deck there is cut)
REMOVE_TABS = [(0.0, 47.0)]     # the old centre tab on the back-wall side ("middle thing")

RIBBON_NOTCH_W = 20.0           # 16 mm ribbon + 2 mm play each side
RIBBON_NOTCH_H = 1.5            # ribbon is ~0.3 mm thick; deck keeps 2.5 mm above it
RIBBON_Z_BODY = (52.0, 72.0)    # along the jack-side short wall, body Z
# ------------------------------------------------------------------------------


def load_parts(path):
    b = path.read_bytes()
    n = struct.unpack("<I", b[80:84])[0]
    rec = np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")])
    tri = np.frombuffer(b[84:84 + n * 50], dtype=rec)["v"].reshape(-1, 3)
    v, i = np.unique(tri.round(4), axis=0, return_inverse=True)
    m = m3.Manifold(m3.Mesh(vert_properties=v.astype(np.float32),
                            tri_verts=i.reshape(-1, 3).astype(np.uint32)))
    assert m.status() == m3.Error.NoError
    return m.decompose()


def to_body(frame):
    """Frame coords -> body coords (proper rotation, no mirroring)."""
    return frame.transform([[1, 0, 0, 4.5], [0, 0, 1, 2.28 + SKIRT_REMOVED], [0, -1, 0, 50.64]])


def from_body(solid):
    """Body coords -> frame coords (inverse of to_body)."""
    return solid.transform([[1, 0, 0, -4.5], [0, 0, -1, 50.64], [0, 1, 0, -2.28 - SKIRT_REMOVED]])


def build():
    parts = load_parts(SRC)
    orig = [p for p in parts if np.asarray(p.bounding_box())[2] > 20][0]

    if THIN:
        deck = orig ^ box(-80, 80, -80, 80, DECK_TOP_Z - 1, DECK_BOTTOM_Z)
        below = orig ^ box(-80, 80, -80, 80, SKIRT_BOTTOM_Z, 60)          # original snap tabs
        frame = deck + below.translate([0, 0, -SKIRT_REMOVED])
        # countersinks under the corner holes (the old ones were in the removed skirt)
        for x, y in CORNER_HOLES:
            frame -= m3.Manifold.cylinder(DECK_BOTTOM_Z - DECK_TOP_Z + 2, HOLE_D / 2, HOLE_D / 2, 48) \
                .translate([x, y, DECK_TOP_Z - 1])
            frame -= m3.Manifold.cylinder(CSK_DEPTH + 0.01, HOLE_D / 2, CSK_D / 2, 48) \
                .translate([x, y, DECK_BOTTOM_Z - CSK_DEPTH])
    else:
        frame = orig

    # remove unwanted original tabs (only what hangs below the deck)
    for x, y in REMOVE_TABS:
        frame -= box(x - 7, x + 7, y - 6, y + 6, RIM_Z + 0.001, 60)

    # extra snap clips (defined once in build_case_body so clip and window match)
    for clip, _window in snap_parts():
        frame += from_body(clip)

    # ribbon notch on the jack-side short wall (frame +X side), into the underside
    y0, y1 = 50.64 - RIBBON_Z_BODY[1], 50.64 - RIBBON_Z_BODY[0]
    yc = (y0 + y1) / 2
    frame -= box(50.0, 62.0, yc - RIBBON_NOTCH_W / 2, yc + RIBBON_NOTCH_W / 2,
                 RIM_Z - RIBBON_NOTCH_H, RIM_Z + 1)

    assert frame.status() == m3.Error.NoError
    return frame


if __name__ == "__main__":
    frame = build()
    lo = np.asarray(frame.bounding_box())[:3]
    save_stl(frame.translate([-lo[0], -lo[1], -lo[2]]), OUT_PRINT, header=b"Ershad middle frame V3 thin")
    asm = to_body(frame)
    save_stl(asm, OUT_ASSEMBLY, header=b"Ershad middle frame V3 assembly")
    body = build_body()
    clash = (asm ^ body).volume()
    print(f"wrote {OUT_PRINT.name}: volume {frame.volume()/1000:.1f} cm3, pieces {len(frame.decompose())}")
    print(f"frame height above the body rim: {RIM_Z - DECK_TOP_Z:.2f} mm (was {SKIRT_BOTTOM_Z - DECK_TOP_Z:.2f})")
    print(f"overlap with Case Body V3 in assembly position: {clash:.2f} mm3 (should be ~0, rim contact only)")
