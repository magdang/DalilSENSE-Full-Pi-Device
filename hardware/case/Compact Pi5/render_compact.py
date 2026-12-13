"""
Preview pictures of the compact Pi 5 case (body, middle frame, sensor head) with the simulated
Pi 5 + AI HAT+ 2 inside. Uses the small software renderer of Case Body V4 (render_v4.render).

Run: python render_compact.py      (needs: pip install manifold3d numpy pillow)
"""
import sys

import compact_case as cc
import compact_head as ch

sys.path.insert(0, str(cc.HERE.parent / "Case Body V4"))
from render_v4 import render          # noqa: E402

bp, pm = cc.bp, cc.pm
OUT = cc.HERE / "renders"
BODY_RGB = (0.33, 0.34, 0.37)
FRAME_RGB = (0.27, 0.43, 0.66)
HEAD_RGB = (0.20, 0.21, 0.23)
OLD_RGB = (0.62, 0.62, 0.64)
WORN = [[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0]]      # port wall down, head toward the viewer
HANGS = cc.PRONG_WALL == "back"                         # worn hanging from the hook: prongs on the upper wall


def up(solid, dy):
    return solid.translate([0, -dy, 0])


def hp(x, y, z):
    """Head point -> body coordinates."""
    return (cc.CX + x, cc.RIM_Y - cc.DECK_T - z, cc.CZ + y)


def worn(p):
    return (p[0], p[2], -p[1])


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    body, frame = cc.build_body(), cc.build_frame()
    head = ch.in_body(ch.build())
    cams = [(ch.in_body(s), rgb) for _, s, rgb in ch.placeholders()]
    board = [(s, rgb) for _, s, rgb in pm.build_board()]
    cables = [(s, rgb) for _, s, rgb in pm.camera_cables()]
    yt = pm.Y_TOP
    L = ch.lens_points()
    gx, ai = L["GenX320"], L["AI Camera"]
    wall_pt = hp(ch.GENX_X, ch.GENX_FACE_Y + ch.GENX_WALL_T, ch.PLATE_T + 34)

    render([(body, BODY_RGB)] + board + cables, 90, 89.5, OUT / "c1_top_view.png",
           "Compact body from above (frame off): the walls sit right around the Pi 5 + AI HAT+ 2",
           labels=[("USB-C", (bp.bx_x(11.2), cc.RIM_Y, cc.ZO1), (20, -40)),
                   ("USB + Ethernet", (cc.XO0, cc.RIM_Y, bp.by_z(30.0)), (-190, -30)),
                   ("microSD / button", (cc.XO1, cc.RIM_Y, bp.by_z(24.0)), (30, 50)),
                   ("camera cables come up here", (bp.bx_x(52.5), cc.RIM_Y, bp.by_z(8.0)), (40, -70)),
                   ("sensor plug (GPIO)", (bp.bx_x(12.0), cc.RIM_Y, bp.by_z(52.6)), (-40, 60))])

    old = bp.build().translate([cc.XO0 - 62.0 - 14.0, 0, cc.ZO1 - 100.64])
    render([(old, OLD_RGB), (body, BODY_RGB)] + board, 90, 89.5, OUT / "c2_old_vs_compact.png",
           "Same scale: the compact body with the Pi 5 + AI HAT+ 2 (97 x 70.5 mm, left) and the Jetson-size body (115 x 100 mm, right)")

    render([(body, BODY_RGB), (frame, FRAME_RGB), (head, HEAD_RGB)] + cams, 238, 26, OUT / "c3_device_camera_side.png",
           "Compact device: body, middle frame, sensor head (red / green = stand-ins for the two cameras)",
           labels=[("event camera, standing on its wall", hp(gx[0], gx[1], gx[2]), (150, -100)),
                   ("RGB (AI Camera)", hp(ai[0], ai[1], ai[2]), (60, -60)),
                   ("3 thermal sensors", hp(0, sum(ch.FAN_Y) / 2, ch.PLATE_T + 24), (120, 60))])

    render([(body, BODY_RGB), (frame, FRAME_RGB), (head, HEAD_RGB)] + cams, 58, 22, OUT / "c4_device_port_side.png",
           ("Port side (the bottom when worn): only the USB-C power socket; the harness prongs are on the opposite wall"
            if HANGS else "Port side (the bottom when worn): USB-C power, harness prongs, thermal sensors lowest"),
           labels=[("wall: 1/4\" screw + ribbon notch", wall_pt, (80, -80)),
                   ("USB-C (power bank)", (bp.bx_x(11.2), yt - 2, cc.ZO1), (60, 60)),
                   ("power button + microSD", (cc.XO1, yt - 2, bp.by_z(22.0)), (-40, 110))])

    render([(body, BODY_RGB), (up(frame, 22), FRAME_RGB), (up(head, 50), HEAD_RGB)]
           + [(up(s, 50), rgb) for s, rgb in cams], 238, 22, OUT / "c5_exploded.png",
           "Three layers: the frame is locked to the body by 4 screws through its windows, the head is screwed to the frame's 4 ears")

    render([(head, HEAD_RGB)], 20, 40, OUT / "c10_head_wall_side.png",
           "Sensor head alone, seen from the thermal side: the event camera's wall with screw slot and ribbon notch",
           labels=[("screw slot + seat for its head", wall_pt, (-40, -90)),
                   ("ribbon notch", hp(ch.GENX_X, ch.GENX_FACE_Y + ch.GENX_WALL_T, ch.PLATE_T + 6), (-200, 30))])
    render([(head, HEAD_RGB)], 238, 60, OUT / "c11_head_top.png",
           "Sensor head alone, camera side: RGB pedestal with four studs, openings in the plate")

    ex, ez = cc.ear_xz()[0]
    render([(body, BODY_RGB), (up(frame, 24), FRAME_RGB)], 205, 26, OUT / "c6_frame_clips.png",
           "How the middle frame holds: 4 blocks with a nut each, screwed from outside through the body's windows; 4 ears for the head",
           labels=[("block with nut slot", (-18.0, cc.LOCK_Y - 24, cc.ZI0 + 2.5), (-150, -40)),
                   ("window: M3 screw from outside", (-18.0, cc.LOCK_Y, cc.ZO0), (-150, 70)),
                   ("ear for the head's screw", (ex, cc.RIM_Y - 24, ez), (-60, -120))])
    render([(cc.frame_print_ready(frame), FRAME_RGB)], 215, 35, OUT / "c12_frame_as_printed.png",
           "Middle frame as it prints (upside down): four ears outside the corners, four lock blocks with nut slots")

    test = cc.fit_test(body)
    bare = [(s, rgb) for n, s, rgb in pm.build_board() if not n.startswith(("hat_", "pcie_", "sensor_"))]
    render([(test, BODY_RGB)] + bare, 90, 89.5, OUT / "c7_fit_test_top.png",
           f"Compact fit test ({test.volume() / 1000:.0f} cm3) from above with the Pi 5: what you should see on the desk",
           labels=[("USB-C", (bp.bx_x(11.2), yt, cc.ZO1), (20, -40)),
                   ("GPIO header", (bp.bx_x(32.0), yt, bp.by_z(52.6)), (0, 60)),
                   ("USB + Ethernet", (cc.XO0, yt, bp.by_z(30.0)), (-190, 0)),
                   ("microSD", (cc.XO1, yt, bp.by_z(28.0)), (30, 50))])
    render([(test, BODY_RGB)] + bare, 140, 30, OUT / "c8_fit_test.png",
           "Compact fit test: low walls, all three openings, four posts")

    objs = [(s.transform(WORN), rgb) for s, rgb in [(body, BODY_RGB), (frame, FRAME_RGB), (head, HEAD_RGB)] + cams]
    render(objs, 62, 14, OUT / "c9_as_worn.png",
           ("As worn on the chest, hanging from the harness prongs (USB-C wall down): the two cameras on top, thermal sensors below"
            if HANGS else "As worn on the chest (ports and harness prongs down): the two cameras on top, thermal sensors below"),
           labels=[("thermal: left, centre, right", worn(hp(0, sum(ch.FAN_Y) / 2, ch.PLATE_T + 24)), (60, 70)),
                   ("event camera", worn(hp(gx[0], gx[1], gx[2])), (-200, -60)),
                   ("RGB camera", worn(hp(ai[0], ai[1], ai[2])), (60, -70))])
