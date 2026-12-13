"""
Simulation of the middle frame's lock: four M3 screws from outside, through the body's windows, into nuts
that sit in the frame's blocks. Prints the checks and draws the pictures c13..c16.

Run: python render_lock.py      (needs: pip install manifold3d numpy pillow)
"""
import numpy as np
import manifold3d as m3

import compact_case as cc
from render_compact import render, up, OUT, BODY_RGB, FRAME_RGB

bp, pm = cc.bp, cc.pm
STEEL, NUT_RGB = (0.80, 0.81, 0.84), (0.85, 0.68, 0.25)
SCREW_LEN = {"back": 8.0, "port": 10.0}         # M3 x 8 on the back wall, M3 x 10 on the (thicker) port wall
HEAD = (5.6, 2.0)                               # pan head: diameter, height
WASHER = (7.0, 0.5)
NUT = (5.5, 2.4)                                # across flats, thickness


def wall_t(wall):
    return cc.ZI0 - cc.ZO0 if wall == "back" else cc.ZO1 - cc.ZI1


def cyl(wall, pos, d, u0, u1, seg=40):
    z_in, sgn = (cc.ZI0, 1) if wall == "back" else (cc.ZI1, -1)
    z0, z1 = sorted((z_in + sgn * u0, z_in + sgn * u1))
    return m3.Manifold.cylinder(z1 - z0, d / 2, d / 2, seg).translate([pos, cc.LOCK_Y, z0])


def hardware(out_shift=0.0, nut_shift=0.0):
    """[(wall, pos, screw with head and washer, nut)]. out_shift pulls the screw outward, nut_shift slides
    the nut out of its slot sideways (for the exploded picture)."""
    out = []
    for wall, pos in cc.SNAPS:
        t = wall_t(wall)
        u_w = -t - WASHER[1] - out_shift                    # outer face of the washer
        screw = cyl(wall, pos, WASHER[0], u_w, u_w + WASHER[1])
        screw += cyl(wall, pos, HEAD[0], u_w - HEAD[1], u_w)
        screw += cyl(wall, pos, 3.0, u_w, u_w + WASHER[1] + SCREW_LEN[wall])
        u_n = cc.LOCK_GAP + cc.LOCK_SKIN + (cc.LOCK_NUT[1] - NUT[1]) / 2
        nut = cyl(wall, pos, NUT[0] / np.cos(np.pi / 6), u_n, u_n + NUT[1], seg=6) - cyl(wall, pos, 2.5, u_n - 1, u_n + NUT[1] + 1)
        out.append((wall, pos, screw, nut.translate([-nut_shift, 0, 0])))
    return out


def union(solids):
    u = m3.Manifold()
    for s in solids:
        u += s
    return u


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    body, frame = cc.build_body(), cc.build_frame()
    board = union(s for _, s, _ in pm.build_board())
    hw = hardware()
    screws, nuts = union(s for _, _, s, _ in hw), union(n for _, _, _, n in hw)

    print("--- lock simulation: frame on the body, 4 nuts in their slots, 4 screws in ---")
    print(f"overlap screws/body {(screws ^ body).volume():.2f}, nuts/frame {(nuts ^ frame).volume():.2f}, "
          f"nuts/body {(nuts ^ body).volume():.2f}, screws+nuts/Pi+HAT {((screws + nuts) ^ board).volume():.2f} mm3 (all must be 0)")
    shank = union(cyl(w, p, 3.0, -wall_t(w), cc.LOCK_GAP + cc.LOCK_T + 2) for w, p in cc.SNAPS)
    print(f"screw shank/frame block overlap {(shank ^ frame).volume():.2f} mm3 (must be 0: the hole is 3.3 mm)")
    for wall, pos, screw, nut in hw:
        t = wall_t(wall)
        tip = SCREW_LEN[wall] - t                                   # screw tip, inward from the wall's inner face
        u_n = cc.LOCK_GAP + cc.LOCK_SKIN + (cc.LOCK_NUT[1] - NUT[1]) / 2        # where the nut starts
        in_nut = max(0.0, min(tip - u_n, NUT[1]))
        past = tip - (cc.LOCK_GAP + cc.LOCK_T)
        print(f"  {wall:4s} wall, X {pos:+5.1f}: wall {t:.1f} mm, M3 x {SCREW_LEN[wall]:.0f}: {in_nut:.1f} of the nut's 2.4 mm engaged"
              f", tip {past:+.1f} mm past the block, nearest part of the Pi + HAT {screw.min_gap(board, 30.0):.1f} mm away")
    moving = frame + screws + nuts
    stop = None
    for k in range(1, 31):
        if (moving.translate([0, -0.05 * k, 0]) ^ body).volume() > 1e-3:
            stop = 0.05 * k
            break
    print(f"lifting the frame straight up: it is stopped after {stop:.2f} mm (screw against the upper edge of the window)")
    for name, d in (("toward the back wall", (0, 0, -1)), ("toward the port wall", (0, 0, 1)), ("toward the USB side", (-1, 0, 0)),
                    ("toward the microSD side", (1, 0, 0))):
        s = next((0.05 * k for k in range(1, 41) if (moving.translate([0.05 * k * d[0], 0, 0.05 * k * d[2]]) ^ body).volume() > 1e-3), None)
        print(f"sliding the frame {name}: stopped after {s:.2f} mm")
    hits = [p for p in (moving.translate([0, -(stop + 0.2), 0]) ^ body).decompose() if p.volume() > 1e-4]
    print(f"holding points when lifted: {len(hits)} (one per screw)")
    bear = sum(3.0 * wall_t(w) for w, _ in cc.SNAPS)
    print(f"plastic the 4 screws bear on when the frame is pulled up: {bear:.0f} mm2 in all "
          f"(estimate: at 20 MPa, a cautious figure for printed PLA across its layers, about {bear * 20 / 9.81:.0f} kg)")

    parts = [(body, BODY_RGB), (frame, FRAME_RGB), (screws, STEEL), (nuts, NUT_RGB)]
    yl = cc.LOCK_Y
    render(parts, 205, 26, OUT / "c13_lock_back_wall.png",
           "Frame locked on the body: two M3 screws in the back wall's windows (the top when worn)",
           labels=[("M3 x 8 + washer", (-18.0, yl, cc.ZO0 - 3), (-170, 60)), ("M3 x 8 + washer", (38.0, yl, cc.ZO0 - 3), (60, 90))])
    render(parts, 58, 22, OUT / "c14_lock_port_wall.png",
           "Frame locked on the body: two M3 screws in the port wall's windows (the bottom when worn)",
           labels=[("M3 x 10 + washer", (38.0, yl, cc.ZO1 + 3), (-200, -60)), ("M3 x 10 + washer", (-18.0, yl, cc.ZO1 + 3), (40, -90))])

    # cut through the two screws at X = 38, looking along the wall
    keep = bp.box(-200, 38.0, -200, 300, -200, 300)
    stack = [(s ^ keep, rgb) for _, s, rgb in pm.build_board()]
    cut = [(s ^ keep, rgb) for s, rgb in parts] + [(s, rgb) for s, rgb in stack if s.volume() > 1]
    render(cut, 0, 4, OUT / "c15_lock_cut_through.png",
           "Cut through the two screws at X = 38 (Pi 5 + AI HAT+ 2 inside): wall, window, block, nut")
    for wall, z0, z1, name in (("back", cc.ZO0 - 7, cc.ZI0 + 16, "c16_lock_detail_back.png"), ("port", cc.ZI1 - 16, cc.ZO1 + 7, "c17_lock_detail_port.png")):
        zoom = bp.box(-200, 38.0, cc.RIM_Y - 5, cc.LOCK_TIP_Y + 8, z0, z1)
        det = [(s ^ zoom, rgb) for s, rgb in parts] + [(s ^ zoom, rgb) for _, s, rgb in pm.build_board()]
        det = [(s, rgb) for s, rgb in det if s.volume() > 0.5]
        render(det, 0, 4, OUT / name, f"Detail of the cut, {wall} wall: screw through the window into the nut in the frame's block")

    ex = hardware(out_shift=14.0, nut_shift=12.0)
    render([(body, BODY_RGB), (up(frame, 26), FRAME_RGB), (union(s for _, _, s, _ in ex), STEEL),
            (up(union(n for _, _, _, n in ex), 26), NUT_RGB)], 205, 26, OUT / "c18_lock_exploded.png",
           "Order: 1 push a nut into each block from the side, 2 lower the frame onto the body, 3 four screws from outside")
