"""
Preview renders of the Pi 5 case body + middle frame with the simulated Raspberry Pi 5
(and the AI HAT+ 2, when pi5_model.WITH_AI_HAT is set) inside.
Uses the small software renderer of Case Body V4 (render_v4.render).

Run: python render_pi5.py      (needs: pip install manifold3d numpy pillow)
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "Case Body V4"))
import build_case_body_pi5 as bp      # noqa: E402  (puts Case Body V3 on the path)
import pi5_model as pm                # noqa: E402
from render_v4 import render          # noqa: E402

OUT = HERE / "renders"
BODY_RGB = (0.33, 0.34, 0.37)
FRAME_RGB = (0.27, 0.43, 0.66)
SD_X, USB_X = bp.SD_WALL_OUT_X, bp.USB_WALL_OUT_X


def up(solid, dy):
    return solid.translate([0, -dy, 0])


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    body = bp.build()
    frame = bp.frame_in_place()
    board = [(s, rgb) for _, s, rgb in pm.build_board()]
    cables = [(s, rgb) for _, s, rgb in pm.camera_cables()]
    v3 = bp.v3
    yt = pm.Y_TOP
    stack = "Pi 5 + AI HAT+ 2" if pm.WITH_AI_HAT else "Pi 5"

    render([(body, BODY_RGB), (frame, FRAME_RGB)] + board, 58, 20, OUT / "1_port_and_button_side.png",
           f"{stack} case - USB-C power / micro-HDMI window and power-button / microSD window (frame on)",
           labels=[("USB-C (power bank) + 2 micro-HDMI", (bp.bx_x(11.2), yt - 2, 100.6), (40, -170)),
                   ("power button + LEDs", (SD_X, yt - 2, bp.by_z(18.4)), (60, 120)),
                   ("microSD card", (SD_X, yt + 2.5, bp.by_z(28.0)), (40, 190))])
    render([(body, BODY_RGB)] + board, 8, 10, OUT / "2_button_window.png",
           "+X wall: flared finger window (button, LEDs, microSD) and the groove above it (card + PCIe ribbon)")
    render([(body, BODY_RGB), (frame, FRAME_RGB)] + board, 140, 22, OUT / "3_usb_side.png",
           "-X wall: USB / Ethernet window (the ports sit 16 mm in from the wall)",
           labels=[("2 x USB + Ethernet", (USB_X, yt - 8, 70.0), (-110, 90))])
    render([(body, BODY_RGB)] + board + cables, 90, 89.5, OUT / "4_top_view.png",
           f"Top view (frame off): {stack} on its posts; orange = kept free for the two camera cables",
           labels=[("camera cables come up here", (bp.bx_x(52.5), v3.RIM_Y, bp.by_z(8.0)), (60, -60)),
                   ("sensor plug on the GPIO pins", (bp.bx_x(12.0), v3.RIM_Y, bp.by_z(52.6)), (40, 120)),
                   ("USB-C", (bp.bx_x(11.2), v3.RIM_Y, 101.0), (20, -40)),
                   ("USB + Ethernet", (bp.bx_x(88.0), v3.RIM_Y, bp.by_z(30.0)), (-150, 0)),
                   ("microSD", (SD_X, v3.RIM_Y, bp.by_z(28.0)), (30, 40))])
    cut = 5.0
    sec = [(s ^ bp.box(-200, cut, -200, 300, -200, 300), rgb)
           for s, rgb in [(body, BODY_RGB), (frame, FRAME_RGB)] + board + cables]
    render(sec, 0, 4, OUT / "5_section.png", f"Section at X = {cut:.0f} mm through a camera connector, looking toward +X",
           labels=[("cable rises straight to the frame", (cut, v3.RIM_Y + 8, bp.by_z(8.0)), (-60, -120))], cut_x=cut)
    render([(body, BODY_RGB)], -55, -32, OUT / "6_underside.png",
           "Underside: four recessed M2.5 screw heads and the harness prongs")
    test = bp.fit_test(body)
    render([(test, BODY_RGB)] + board, 58, 32, OUT / "7_fit_test.png",
           f"Fit test v2 ({test.volume() / 1000:.0f} cm3): whole outline, all posts, all three openings; {stack} in place",
           labels=[("USB-C + HDMI window", (bp.bx_x(25.0), yt, 100.6), (60, 150)),
                   ("button / microSD window", (SD_X, yt, bp.by_z(23.0)), (70, 60)),
                   ("USB / Ethernet window", (USB_X, yt, bp.by_z(30.0)), (-150, 120)),
                   ("back of the case: floor outline only", (4.5, bp.FLOOR_IN_Y, 12.0), (-40, -160))])
    bare = [(s, rgb) for n, s, rgb in pm.build_board() if not n.startswith(("hat_", "pcie_", "sensor_"))]
    render([(test, BODY_RGB)] + bare, 90, 89.5, OUT / "7b_fit_test_top.png",
           "Fit test v2 from above, Pi 5 alone: this is what you should see on the desk",
           labels=[("USB-C", (bp.bx_x(11.2), yt, 101.0), (20, -40)),
                   ("GPIO header", (bp.bx_x(32.0), yt, bp.by_z(52.6)), (0, 70)),
                   ("USB + Ethernet", (bp.bx_x(88.0), yt, bp.by_z(30.0)), (-150, 0)),
                   ("microSD", (SD_X, yt, bp.by_z(28.0)), (30, 40))])
    render([(body, BODY_RGB), (up(frame, 110), FRAME_RGB)] + [(up(s, 60), rgb) for s, rgb in board + cables],
           58, 24, OUT / "8_assembly.png",
           f"Assembly: {stack} straight down onto the posts, 4 screws from below, cables up, frame clips on")
    tip = v3.RIM_Y + v3.SNAP_L - 2.0
    render([(body, BODY_RGB), (up(frame, 26), FRAME_RGB)], 205, 24, OUT / "9_frame_clips.png",
           "How the middle frame holds: 5 snap clips click into windows near the rim, plus 2 side tabs",
           labels=[("snap clip (on the frame)", (-30.0, tip - 26, 5.5), (-120, -60)),
                   ("its window (in the body)", (-30.0, v3.BARB_CATCH_Y + 1.5, 0.6), (-140, 90)),
                   ("snap clip", (38.0, tip - 26, 5.5), (60, -90)),
                   ("window", (38.0, v3.BARB_CATCH_Y + 1.5, 0.6), (80, 110)),
                   ("window for the side clip", (USB_X, v3.BARB_CATCH_Y + 1.5, 17.0), (-60, 150))])
