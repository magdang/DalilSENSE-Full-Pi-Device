"""
Second prototype - SENSOR HEAD (top layer) for the Raspberry Pi 5 case.

Holds all three sensor types on ONE plate, so they never move relative to each other
(needed for RGB <-> event calibration and label transfer):

  * THERMAL: 5 x Adafruit MLX90640 (STEMMA QT) on a 5-facet "fan" (half of a 10-gon,
    facets at -72, -36, 0, +36, +72 deg). Same idea as the Jetson drum (5 view
    directions spread left-right), with flat facets so each board sits flat.
    Each facet: an outer pocket for the board (25.6 x 17.8 mm PCB), a lens hole,
    4 pilot holes (Adafruit 0.8" x 0.5" pattern, M2.5 self-tapping or glue), and two
    slots at the board's short ends for the STEMMA QT connectors / cables, which run
    into the hollow fan and through the plate window to the mux in the case.
  * EVENT: Prophesee GenX320 on an upright wall. A 1/4"-20 screw goes through a
    vertical slot in the wall into the camera's tripod thread, so the camera looks
    straight out (along the plate normal) and is fixed rigidly; the slot lets you set
    the height. (Its kit GoPro adapter is not used: a screw is more rigid.)
  * RGB: Raspberry Pi AI Camera (25 x 24 mm board, M2 holes 21 x 12.5 mm) on a
    pedestal next to the GenX320, looking the same way, ~36 mm apart.

The plate is the ORIGINAL top plate of "Circle V2" (the Jetson drum plate): same
outline, thickness (5 mm) and 4 corner M3 holes, so it bolts onto the Pi 5 middle
frame (and the Jetson V3 frame) unchanged. Only the drum is replaced.

Head coordinates (this script): plate underside on the frame at z = 0, plate top
z = PLATE_T, sensors look along +z (away from the chest). x = long side of the case.
Print as is: plate on the bed, everything grows upward, no supports needed (the
fan's top facet is a 23 mm bridge; the +/-36 deg facets overhang 36 deg).

Run:  python build_sensor_head_pi5.py    (needs: pip install manifold3d numpy)
MEASURE before printing: GENX_*, AI_* and MLX_* values marked "MEASURE".
"""
import math
import sys
from pathlib import Path

import numpy as np
import manifold3d as m3

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "Case Body V3"))
import build_middle_frame as v3frame          # noqa: E402  (load_parts, to_body, frame constants)
from build_case_body import box, save_stl     # noqa: E402

SRC = HERE.parent / "Original Circle V2 (Jetson)" / "Circle V2.stl"
OUT_PRINT = HERE / "Sensor Head Pi5 - print ready.stl"
OUT_ASSEMBLY = HERE / "Sensor Head Pi5 - assembly position.stl"

# ----------------------------- PARAMETERS ------------------------------------
PLATE_T = 5.0

# thermal fan
N_THERMAL = 5
STEP_DEG = 36.0                 # facets at 0, +/-36, +/-72 deg from straight out
APOTHEM = 36.0                  # fan axis -> outer facet surface (facet width = 2*A*tan(18) = 23.4 mm)
WALL = 3.0
FAN_X = 0.0                     # fan axis position (x)
FAN_Y = (-38.0, -6.0)           # fan length along y (32 mm: board 25.6 + 2 x 3.2); its inside opens over the frame window
END_WALL = 2.5                  # closed ends of the fan

MLX_PCB = (17.8, 25.6, 1.6)     # MEASURE: across facet, along y, thickness (Adafruit 4407/4469)
MLX_CLEAR = 0.4
MLX_POCKET_D = 1.8              # pocket depth for the PCB
MLX_LENS_D = 12.0               # through-hole for the TO-39 sensor can (~9.2 mm) + margin
MLX_LENS_OFFSET = (0.0, 0.0)    # MEASURE: sensor-can centre vs board centre (across, along y)
MLX_HOLES = (12.7, 20.32)       # MEASURE: mounting-hole spacing (across, along y): Adafruit 0.5" x 0.8"
MLX_PILOT_D = 2.2               # M2.5 self-tapping pilot
MLX_CONN_SLOT = (9.0, 5.0)      # connector/cable slot at each short end (across, along y)

# event camera wall (GenX320, 1/4"-20 tripod thread)
GENX_X = -19.0                  # centre of the camera (x)
GENX_WALL_Y = 8.0               # wall's camera-side face (y); the camera sits at y > this
GENX_WALL = (34.0, 6.0, 40.0)   # width (x), thickness (y), height above the plate (z)
GENX_SLOT_W = 6.8               # 1/4" = 6.35 mm + clearance
GENX_SLOT_Z = (12.0, 30.0)      # MEASURE: range of the thread's height above the plate
GENX_RIB_T = 4.0                # two side ribs behind the wall
GENX_RIB_L = 7.0                # rib length toward the fan (stops 1 mm short of it)
GENX_RIBBON_SLOT = (20.0, 3.0, 5.0)    # plate slot for its ribbon: width (x), along y, centre y offset from wall face (inside the frame window)

# RGB camera pedestal (Raspberry Pi AI Camera)
AI_X = 19.0                     # centre of the camera board (x)
AI_Y = 23.0                     # MEASURE: put the AI lens on the same y as the GenX320 lens
AI_HEIGHT = 18.0                # pedestal top above the plate
AI_BOARD = (25.0, 24.0)         # MEASURE
AI_HOLES = (21.0, 12.5)         # MEASURE: M2 hole spacing (x, y)
AI_HOLES_OFFSET_Y = 0.0         # MEASURE: hole-pattern centre vs board centre (y)
AI_PILOT_D = 1.7                # M2 self-tapping pilot
AI_RIBBON_SLOT = (18.0, 3.0)    # plate slot next to the pedestal (width x, along y)

# plate window under the fan for the 5 thermal cables
FAN_WINDOW_MARGIN = 6.0
# the middle frame's deck window (head coords); all cable openings must lie inside it
FRAME_WINDOW = (-46.8, 47.2, -20.0, 20.0)
ORIG_PLATE_WINDOW = (-46.8, 47.2, -20.0, 20.0)   # filled: new parts stand on solid plate
# ------------------------------------------------------------------------------


def to_circle(s):
    """Head coords -> original Circle V2 top-plate coords (rotation 180 deg about x)."""
    return s.transform([[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, PLATE_T]])


def original_plate():
    """The Circle V2 top plate without its drum, turned into head coordinates."""
    parts = v3frame.load_parts(SRC)
    top = [p for p in parts if np.asarray(p.bounding_box())[2] < 0][0]      # plate + drum
    slab = top ^ box(-80, 80, -80, 80, 0.0, PLATE_T)                        # plate only (z 0..5 in Circle)
    plate = to_circle(slab)
    x0, x1, y0, y1 = ORIG_PLATE_WINDOW
    return plate + box(x0 - 1, x1 + 1, y0 - 1, y1 + 1, 0.0, PLATE_T)          # fill the old drum window   # Circle z 0..5 -> head z 5..0 ; the drum side (Circle z<0) becomes z>5


def fan_polygon(apothem):
    """Half 10-gon in the (u = x, v = height above the plate) plane."""
    rc = apothem / math.cos(math.radians(STEP_DEG / 2))
    pts = []
    for k in range(N_THERMAL + 1):
        a = math.radians(-90 + k * STEP_DEG)        # vertices at -90, -54, -18, 18, 54, 90 deg
        pts.append((rc * math.sin(a), rc * math.cos(a)))
    return pts[::-1]          # counter-clockwise, or the cross-section comes out empty


def prism(poly, y0, y1, x0=0.0, z0=PLATE_T):
    """Extrude a (u, v) polygon along y from y0 to y1 (proper rotation)."""
    cs = m3.CrossSection([poly])
    solid = cs.extrude(y1 - y0)                      # (u, v, w), w in [0, L]
    return solid.transform([[1, 0, 0, x0], [0, 0, -1, y1], [0, 1, 0, z0]])


def facet_frame(theta_deg):
    """Matrix taking facet-local (a across, b along y, c outward; c=0 on the outer face) to head coords."""
    th = math.radians(theta_deg)
    n = np.array([math.sin(th), 0.0, math.cos(th)])
    t = np.array([math.cos(th), 0.0, -math.sin(th)])
    y = np.array([0.0, 1.0, 0.0])
    yc = (FAN_Y[0] + FAN_Y[1]) / 2
    c = np.array([FAN_X, yc, PLATE_T]) + APOTHEM * n
    return np.column_stack([t, y, n, c])             # 3 x 4


def in_facet(solid, theta):
    return solid.transform(facet_frame(theta).tolist())


def lbox(a0, a1, b0, b1, c0, c1):
    return box(a0, a1, b0, b1, c0, c1)


def lcyl_c(d, c0, c1, a=0.0, b=0.0, seg=40):
    return m3.Manifold.cylinder(c1 - c0, d / 2, d / 2, seg).translate([a, b, c0])


def thermal_fan():
    outer = prism(fan_polygon(APOTHEM), FAN_Y[0], FAN_Y[1], FAN_X)
    inner = prism(fan_polygon(APOTHEM - WALL), FAN_Y[0] + END_WALL, FAN_Y[1] - END_WALL, FAN_X,
                  z0=PLATE_T - 1.0)
    fan = outer - inner
    pw, pl, _ = MLX_PCB
    for k in range(N_THERMAL):
        th = -STEP_DEG * (N_THERMAL - 1) / 2 + k * STEP_DEG
        cut = []
        # PCB pocket on the outer face
        cut.append(lbox(-pw / 2 - MLX_CLEAR, pw / 2 + MLX_CLEAR, -pl / 2 - MLX_CLEAR, pl / 2 + MLX_CLEAR,
                        -MLX_POCKET_D, 1.0))
        # lens hole
        oa, ob = MLX_LENS_OFFSET
        cut.append(lcyl_c(MLX_LENS_D, -WALL - 1.0, 1.0, oa, ob))
        # pilot holes
        ha, hb = MLX_HOLES
        for sa in (-1, 1):
            for sb in (-1, 1):
                cut.append(lcyl_c(MLX_PILOT_D, -WALL - 1.0, 1.0, sa * ha / 2, sb * hb / 2, 20))
        # connector / cable slots at both short ends
        ca, cb = MLX_CONN_SLOT
        for sb in (-1, 1):
            b_end = sb * (pl / 2 - 0.8)
            cut.append(lbox(-ca / 2, ca / 2, min(b_end, b_end - sb * cb), max(b_end, b_end - sb * cb),
                            -WALL - 1.0, 1.0))
        for c in cut:
            fan -= in_facet(c, th)
    return fan


def fan_window():
    rc = (APOTHEM - WALL) / math.cos(math.radians(STEP_DEG / 2))
    w = rc - FAN_WINDOW_MARGIN
    y0 = max(FAN_Y[0] + END_WALL + 1.0, FRAME_WINDOW[2] + 1.0)
    y1 = min(FAN_Y[1] - END_WALL - 1.0, FRAME_WINDOW[3] - 1.0)
    return box(FAN_X - w, FAN_X + w, y0, y1, -1.0, PLATE_T + 1.0)


def genx_mount():
    wx, wt, wh = GENX_WALL
    y_face = GENX_WALL_Y
    wall = box(GENX_X - wx / 2, GENX_X + wx / 2, y_face - wt, y_face, PLATE_T - 0.5, PLATE_T + wh)
    # ribs behind the wall (toward the fan), triangular in side view
    ribs = []
    for sx in (-1, 1):
        x0 = GENX_X + sx * (wx / 2 - GENX_RIB_T / 2)
        tri = m3.CrossSection([[(0, 0), (GENX_RIB_L, 0), (0, wh * 0.8)]])    # (along -y, up)
        r = tri.extrude(GENX_RIB_T)                                          # (p, q, w)
        # p -> -y from the wall back face, q -> +z, w -> x  (proper rotation)
        r = r.transform([[0, 0, 1, x0 - GENX_RIB_T / 2], [-1, 0, 0, y_face - wt], [0, 1, 0, PLATE_T - 0.5]])
        ribs.append(r)
    mount = wall
    for r in ribs:
        mount += r
    # vertical slot through the wall (along y) for the 1/4" screw
    z0, z1 = GENX_SLOT_Z
    slot = box(GENX_X - GENX_SLOT_W / 2, GENX_X + GENX_SLOT_W / 2, y_face - wt - 1, y_face + 1,
               PLATE_T + z0, PLATE_T + z1)
    for z in (z0, z1):
        slot += m3.Manifold.cylinder(wt + 2, GENX_SLOT_W / 2, GENX_SLOT_W / 2, 32) \
            .rotate([90, 0, 0]).translate([GENX_X, y_face + 1, PLATE_T + z])
    return mount - slot


def ai_mount():
    bw, bh = AI_BOARD
    ped = box(AI_X - bw / 2 + 1, AI_X + bw / 2 - 1, AI_Y - bh / 2 + 1, AI_Y + bh / 2 - 1,
              PLATE_T - 0.5, PLATE_T + AI_HEIGHT)
    # hollow it (lighter, prints faster), keep a 2.4 mm shell and a solid top for the screws
    core = box(AI_X - bw / 2 + 3.4, AI_X + bw / 2 - 3.4, AI_Y - bh / 2 + 3.4, AI_Y + bh / 2 - 3.4,
               PLATE_T, PLATE_T + AI_HEIGHT - 4.0)
    ped -= core
    hx, hy = AI_HOLES
    for sx in (-1, 1):
        for sy in (-1, 1):
            ped -= m3.Manifold.cylinder(8, AI_PILOT_D / 2, AI_PILOT_D / 2, 20) \
                .translate([AI_X + sx * hx / 2, AI_Y + AI_HOLES_OFFSET_Y + sy * hy / 2, PLATE_T + AI_HEIGHT - 6])
    # bosses under the holes so the screws bite plastic, not air
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = AI_X + sx * hx / 2, AI_Y + AI_HOLES_OFFSET_Y + sy * hy / 2
            boss = m3.Manifold.cylinder(6, 2.6, 2.6, 24).translate([x, y, PLATE_T + AI_HEIGHT - 10])
            boss -= m3.Manifold.cylinder(8, AI_PILOT_D / 2, AI_PILOT_D / 2, 20).translate([x, y, PLATE_T + AI_HEIGHT - 11])
            ped += boss
    return ped


def plate_cuts():
    cuts = fan_window()
    gw, gl, goff = GENX_RIBBON_SLOT
    cuts += box(GENX_X - gw / 2, GENX_X + gw / 2, GENX_WALL_Y + goff - gl / 2, GENX_WALL_Y + goff + gl / 2, -1, PLATE_T + 1)
    aw, al = AI_RIBBON_SLOT
    ay = AI_Y - AI_BOARD[1] / 2 - 4.0
    cuts += box(AI_X - aw / 2, AI_X + aw / 2, ay - al / 2, ay + al / 2, -1, PLATE_T + 1)
    return cuts


def check_cable_openings():
    """Every cable opening must sit over the frame's window, or the cables cannot reach the case."""
    fx0, fx1, fy0, fy1 = FRAME_WINDOW
    for name, cut in [("fan", fan_window()), ("cuts", plate_cuts())]:
        for piece in cut.decompose():
            b = piece.bounding_box()
            assert fx0 <= b[0] and b[3] <= fx1 and fy0 <= b[1] and b[4] <= fy1, f"{name} opening outside the frame window: {b}"


def build():
    check_cable_openings()
    plate = original_plate()
    head = plate + thermal_fan() + genx_mount() + ai_mount()
    head -= plate_cuts()
    # nothing may hang below the plate (it sits flat on the frame)
    head = head ^ box(-200, 200, -200, 200, 0.0, 200)
    assert head.status() == m3.Error.NoError
    return head


def lens_points():
    """Approximate optical centres (head coords) for documentation / renders."""
    out = {}
    for k in range(N_THERMAL):
        th = -STEP_DEG * (N_THERMAL - 1) / 2 + k * STEP_DEG
        p = facet_frame(th) @ np.array([MLX_LENS_OFFSET[0], MLX_LENS_OFFSET[1], 0.0, 1.0])
        out[f"thermal {k + 1} ({th:+.0f} deg)"] = p
    out["GenX320 (approx.)"] = np.array([GENX_X, GENX_WALL_Y + 15.0, PLATE_T + sum(GENX_SLOT_Z) / 2])
    out["AI Camera"] = np.array([AI_X, AI_Y, PLATE_T + AI_HEIGHT])
    return out


def in_body(head):
    """Head coords -> body coords, sitting on the Pi 5 middle frame (deck top = Circle z 30)."""
    circle = to_circle(head).translate([0, 0, v3frame.DECK_TOP_Z - PLATE_T])
    return v3frame.to_body(circle)


if __name__ == "__main__":
    head = build()
    save_stl(head, OUT_PRINT, header=b"Sensor head Pi5 print ready")
    save_stl(in_body(head), OUT_ASSEMBLY, header=b"Sensor head Pi5 assembly")
    bb = np.asarray(head.bounding_box())
    print(f"wrote {OUT_PRINT.name}: {bb[3]-bb[0]:.1f} x {bb[4]-bb[1]:.1f} x {bb[5]-bb[2]:.1f} mm, "
          f"volume {head.volume()/1000:.1f} cm3, pieces {len(head.decompose())}, genus {head.genus()}")
    for name, p in lens_points().items():
        print(f"  {name:22s} at x {p[0]:6.1f}  y {p[1]:6.1f}  z {p[2]:5.1f}")
