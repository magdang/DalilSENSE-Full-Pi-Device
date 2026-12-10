"""
Preview renders of the Pi 5 case body + middle frame with the simulated Raspberry Pi 5 inside.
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

    render([(body, BODY_RGB), (frame, FRAME_RGB)] + board, 122, 20, OUT / "1_port_and_button_side.png",
           "Pi 5 case - USB-C power / micro-HDMI window and power-button / microSD window (frame on)",
           labels=[("USB-C (power bank) + 2 micro-HDMI", (bp.bx_x(11.2), yt - 2, 100.6), (-40, -170)),
                   ("power button + LEDs", (-53.0, yt - 2, bp.by_z(18.4)), (-60, 120)),
                   ("microSD card", (-53.0, yt + 2.5, bp.by_z(28.0)), (-40, 190))])
    render([(body, BODY_RGB)] + board, 172, 10, OUT / "2_button_window.png",
           "-X wall: flared finger window (button, LEDs, microSD) and the card groove above it")
    render([(body, BODY_RGB), (frame, FRAME_RGB)] + board, 40, 22, OUT / "3_usb_side.png",
           "+X wall: USB / Ethernet window; frame slots for the RGB and GenX320 camera cables",
           labels=[("GenX320 cable slot", (62.0, v3.RIM_Y - 0.5, 41.0), (60, -120)),
                   ("RGB cable slot", (62.0, v3.RIM_Y - 0.5, 62.0), (90, -60)),
                   ("2 x USB + Ethernet", (57.1, yt - 8, 70.0), (110, 90))])
    render([(body, BODY_RGB)] + board + cables, 90, 89.5, OUT / "4_top_view.png",
           "Top view (frame off): Pi 5 on its posts; orange = kept free for the two camera cables",
           labels=[("camera connectors: GenX320 + RGB", (bp.bx_x(52.0), v3.RIM_Y, bp.by_z(8.0)), (60, -60)),
                   ("sensor plug on the GPIO header", (bp.bx_x(12.0), v3.RIM_Y, bp.by_z(52.6)), (-40, 120))])
    cut = 5.0
    sec = [(s ^ bp.box(-200, cut, -200, 300, -200, 300), rgb)
           for s, rgb in [(body, BODY_RGB), (frame, FRAME_RGB)] + board + cables]
    render(sec, 0, 4, OUT / "5_section.png", f"Section at X = {cut:.0f} mm through a camera connector, looking toward +X",
           labels=[("cable rises straight to the frame", (cut, v3.RIM_Y + 8, bp.by_z(8.0)), (-60, -120))], cut_x=cut)
    render([(body, BODY_RGB)], -55, -32, OUT / "6_underside.png",
           "Underside: four recessed M2.5 screw heads and the harness prongs")
    render([(bp.fit_test(body), BODY_RGB)] + board, 122, 24, OUT / "7_fit_test.png",
           "Fit test print (16 cm3): posts, button / microSD window, USB-C / HDMI window")
    render([(body, BODY_RGB), (up(frame, 110), FRAME_RGB)] + [(up(s, 60), rgb) for s, rgb in board + cables],
           122, 24, OUT / "8_assembly.png",
           "Assembly: Pi 5 straight down onto the posts, 4 screws from below, cables up, frame clips on")
