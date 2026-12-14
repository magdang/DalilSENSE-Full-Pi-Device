"""
The simulated Raspberry Pi 5 placed in the body STL exactly as the file is on disk: how it will fit.

Reads "Compact Body - print ready.stl" (not a fresh build), puts it back into the case's coordinates, checks
that it is the shape the scripts build, places the Pi 5 model (pi5_model.py) on the four posts and reports
every gap between the board and the printed body. Then it renders:

  f1_pi_from_above.png     the Pi 5 in the body, straight from above
  f2_pi_look_in.png        looking in from the USB-C / microSD corner
  f3_port_window.png       USB-C / HDMI wall, face on
  f4_microsd_window.png    power button / microSD wall, face on
  f5_usb_window.png        USB / Ethernet wall, face on
  f6_cut_posts.png         cut through two posts: floor, post, board, screw, AI HAT+ 2 above
  f7_stack_from_above.png  the same from above with the AI HAT+ 2 fitted
  fsheet.png               f1 to f6 on one sheet

Run: python render_fit.py      (needs: pip install manifold3d numpy pillow)
"""
import numpy as np
from PIL import Image

import compact_case as cc
from render_stl import load_stl, render, HERE, OUT

bp, pm, box = cc.bp, cc.pm, cc.box
BODY_RGB = (0.33, 0.34, 0.37)
SCREW_RGB = (0.86, 0.86, 0.88)
STL = HERE / "Compact Body - print ready.stl"
SCREW_LEN, SCREW_SHANK, HEAD_D, HEAD_H = 12.0, 2.5, 4.5, 1.7      # M2.5 x 12, pan head


def stl_in_body_coordinates():
    """The print-ready file turned back into the case's coordinates (the inverse of bp.print_ready)."""
    built = cc.build_body() + cc.print_anchor()         # as printed: with the prongs' print anchor
    lo = np.asarray(built.transform([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, cc.FLOOR_OUT_Y]]).bounding_box())[:3]
    solid, tris = load_stl(STL)
    body = solid.transform([[1, 0, 0, lo[0]], [0, 0, -1, cc.FLOOR_OUT_Y - lo[2]], [0, 1, 0, lo[1]]])
    return body, built, tris


def screws():
    """Four M2.5 x 12 screws from outside the floor: head in its recess, thread up through post and board."""
    seat = cc.FLOOR_OUT_Y - bp.CBORE_DEPTH
    out = []
    for x, z in pm.hole_xz():
        out.append(bp.cyl_y(HEAD_D, seat, seat + HEAD_H, x, z) + bp.cyl_y(SCREW_SHANK, seat - SCREW_LEN, seat + 0.01, x, z))
    return out


def grouped(parts):
    by_name = {}
    for name, solid, _ in parts:
        by_name[name] = by_name[name] + solid if name in by_name else solid
    return by_name


if __name__ == "__main__":
    body, built, tris = stl_in_body_coordinates()
    differ = (body - built).volume() + (built - body).volume()
    bb = np.asarray(body.bounding_box())
    print(f"{STL.name}: {tris} triangles, closed solid: {body.status() == cc.m3.Error.NoError}")
    print(f"same shape as the scripts' body: material in only one of them {differ:.3f} mm3 of {body.volume():.0f} "
          f"({'PASS' if differ < 1.0 else 'FAIL'})")

    parts = pm.build_board()
    pi = [(n, s, rgb) for n, s, rgb in parts if not n.startswith(("hat_", "pcie_ribbon", "sensor_"))]
    hat = [(n, s, rgb) for n, s, rgb in parts if n.startswith(("hat_", "pcie_ribbon", "sensor_"))]
    pi_all, stack_all = pm.union(pi), pm.union(parts)

    print("--- Pi 5 in the body file ---")
    print(f"overlap Pi 5 / body {(pi_all ^ body).volume():.3f} mm3, Pi 5 + AI HAT+ 2 / body {(stack_all ^ body).volume():.3f} mm3 (both must be 0)")
    lowered = max((stack_all.translate([0, -lift, 0]) ^ body).volume() for lift in np.arange(60.0, -0.01, -1.0))
    print(f"lowering the stack in from the top: worst overlap {lowered:.3f} mm3 (must be 0)")
    sc = screws()
    print(f"4 screws M2.5 x {SCREW_LEN:.0f} vs body: overlap {sum((s ^ body).volume() for s in sc):.3f} mm3 (must be 0); "
          f"thread above the board {SCREW_LEN - (cc.FLOOR_OUT_Y - bp.CBORE_DEPTH - pm.Y_TOP):.1f} mm, into the HAT's spacers")
    g = grouped(parts)
    print("gap from each part to the nearest printed surface (mm):")
    for name in ("pcb", "usb_c", "hdmi_0", "hdmi_1", "power_button", "leds", "microsd_card", "ethernet", "usb_lower",
                 "usb_upper", "gpio_40pin", "heatsink_fin", "port_pins", "underside", "hat_pcb", "hat_heatsink", "pcie_ribbon"):
        print(f"   {name:14s} {g[name].min_gap(body, 30.0):5.2f}")
    pcb = np.asarray(g["pcb"].bounding_box())
    print(f"board edge to the inside of each wall: USB/Ethernet side {pcb[0] - cc.XI0:.2f}, microSD side {cc.XI1 - pcb[3]:.2f}, "
          f"GPIO side {pcb[2] - cc.ZI0:.2f}, USB-C side {cc.ZI1 - pcb[5]:.2f} mm")
    usb = np.asarray(g["usb_c"].bounding_box())
    eth, up = np.asarray(g["ethernet"].bounding_box()), np.asarray(g["usb_upper"].bounding_box())
    sd = np.asarray(g["microsd_card"].bounding_box())
    print(f"USB-C socket mouth {cc.ZO1 - usb[5]:.1f} mm behind the outside of its wall; Ethernet / USB sockets "
          f"{eth[0] - cc.XO0:.1f} / {up[0] - cc.XO0:.1f} mm behind theirs; microSD card edge {cc.XO1 - sd[3]:.1f} mm behind its wall")
    print(f"board top {pm.Y_TOP - cc.RIM_Y:.1f} mm below the rim, AI HAT+ 2 top {np.asarray(g['hat_heatsink'].bounding_box())[1] - cc.RIM_Y:.1f} mm below the rim")

    OUT.mkdir(exist_ok=True)
    B = [(body, BODY_RGB)]
    P = [(s, rgb) for _, s, rgb in pi]
    S = P + [(s, rgb) for _, s, rgb in hat]
    yt = pm.Y_TOP
    mx, (yc, zc) = cc.mount_x(), cc.prong_axis()
    hx, hz = pm.hole_xz()[0]
    shots = []

    def shot(name, objs, az, el, title, labels=(), **kw):
        path = OUT / name
        render(objs, az, el, path, title, labels=labels, width=1000, margin=150, **kw)
        shots.append(path)

    def mid(name):
        """Middle of a part's box, (x, y, z)."""
        q = np.asarray(g[name].bounding_box())
        return (q[:3] + q[3:]) / 2

    gap = lambda name: g[name].min_gap(body, 30.0)
    shot("f1_pi_from_above.png", B + P, 90, 89.5, "Pi 5 in the body file, from above",
         labels=[("USB-C", (mid("usb_c")[0], yt, cc.ZO1), (-40, 60)),
                 ("2 x micro-HDMI", ((mid("hdmi_0")[0] + mid("hdmi_1")[0]) / 2, yt, cc.ZO1), (40, 60)),
                 ("USB + Ethernet", (cc.XO0, yt, bp.by_z(30.0)), (22, -30)),
                 ("button, microSD", (cc.XO1, yt, bp.by_z(24.0)), (-10, -70)),
                 ("GPIO header", (bp.bx_x(32.0), yt, bp.by_z(52.6)), (-60, -70)),
                 ("harness mount", (mx, yc - cc.MOUNT_ROOT - 3, zc), (90, -20)),
                 ("print anchor: cut off", (mx - 11, cc.FLOOR_OUT_Y, zc - 12), (-150, 10)),
                 ("post + screw (4)", (hx, yt, hz), (-60, 70))])
    shot("f2_pi_look_in.png", B + P, 58, 52, "Looking in from the USB-C / microSD corner",
         labels=[("USB-C", (mid("usb_c")[0], yt - 2, cc.ZO1), (40, 70)),
                 ("microSD window", (cc.XO1, yt, bp.by_z(22.0)), (-115, 110)),
                 ("cooler", (bp.bx_x(32.0), yt - 12, bp.by_z(26.0)), (60, -110))])
    shot("f3_port_window.png", B + P, 90, 3,
         f"USB-C / HDMI wall: USB-C {gap('usb_c'):.1f} mm, HDMI {gap('hdmi_0'):.1f} mm to the window edge",
         labels=[("USB-C", (mid("usb_c")[0], mid("usb_c")[1], cc.ZO1), (-120, 100)),
                 ("micro-HDMI 0", (mid("hdmi_0")[0], mid("hdmi_0")[1], cc.ZO1), (-50, 140)),
                 ("micro-HDMI 1", (mid("hdmi_1")[0], mid("hdmi_1")[1], cc.ZO1), (60, 100))])
    shot("f4_microsd_window.png", B + P, 0, 3,
         f"Button / microSD wall: card {gap('microsd_card'):.1f} mm, button {gap('power_button'):.1f} mm to the edge",
         labels=[("microSD card", (cc.XO1, mid("microsd_card")[1], mid("microsd_card")[2]), (40, 100)),
                 ("power button", (cc.XO1, mid("power_button")[1], mid("power_button")[2]), (-40, -150)),
                 ("harness mount", (mx + 6, yc, zc), (-10, 110))])
    shot("f5_usb_window.png", B + P, 180, 3,
         f"USB / Ethernet wall: Ethernet {gap('ethernet'):.1f} mm, USB {gap('usb_upper'):.1f} mm to the edge",
         labels=[("Ethernet", (cc.XO0, mid("ethernet")[1], mid("ethernet")[2]), (-60, -150)),
                 ("2 x USB", (cc.XO0, mid("usb_lower")[1], mid("usb_lower")[2]), (0, -160)),
                 ("2 x USB", (cc.XO0, mid("usb_upper")[1], mid("usb_upper")[2]), (10, -160))])
    cut = box(-300, hx, -300, 300, -300, 300)                     # keep the half behind the posts' middle plane
    scene = [(s ^ cut, rgb) for s, rgb in B + S + [(s, SCREW_RGB) for s in sc]]
    scene = [(s, rgb) for s, rgb in scene if s.volume() > 1e-6]
    z_gpio, z_port = min(z for _, z in pm.hole_xz()), max(z for _, z in pm.hole_xz())
    shot("f6_cut_posts.png", scene, 0, 0, "Cut through two posts, seen from the microSD side",
         labels=[("harness mount", (hx, yc - cc.MOUNT_ROOT - 3, zc), (-60, -90)),
                 ("AI HAT+ 2", (hx, mid("hat_pcb")[1], bp.by_z(34.0)), (-40, -190)),
                 ("Pi 5 board", (hx, yt + 0.8, bp.by_z(24.0)), (-30, 120)),
                 ("post 5 mm", (hx - 2.5, pm.Y_BOT + 2.5, z_gpio), (-150, 80)),
                 ("floor 3 mm", (hx, cc.FLOOR_OUT_Y - 1.5, bp.by_z(40.0)), (-70, 70)),
                 (f"M2.5 x {SCREW_LEN:.0f} screw, head recessed", (hx, cc.FLOOR_OUT_Y - 1.2, z_port), (-90, 105))], cut_x=hx)
    shot("f7_stack_from_above.png", B + S, 90, 89.5, "The same with the AI HAT+ 2 fitted, from above")

    panels = [Image.open(p).convert("RGB") for p in shots[:6]]
    w = max(p.width for p in panels)
    rows = [max(p.height for p in panels[i:i + 3]) for i in (0, 3)]
    sheet = Image.new("RGB", (3 * w, sum(rows)), "white")
    for i, p in enumerate(panels):
        sheet.paste(p, ((i % 3) * w, 0 if i < 3 else rows[0]))
    sheet.save(OUT / "fsheet.png")
    print(f"wrote fsheet.png {sheet.size} and {len(shots)} single views in {OUT.name}/")
