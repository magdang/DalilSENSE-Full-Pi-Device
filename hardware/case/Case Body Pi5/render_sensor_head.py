"""
Preview renders of the Pi 5 sensor head (thermal fan + GenX320 wall + AI Camera pedestal),
alone and on the Pi 5 case.

Run: python render_sensor_head.py     (needs: pip install manifold3d numpy pillow)
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "Case Body V4"))
import build_case_body_pi5 as bp          # noqa: E402  (puts Case Body V3 on the path)
import build_sensor_head_pi5 as sh        # noqa: E402
from render_v4 import render              # noqa: E402

OUT = HERE / "renders"
BODY_RGB = (0.33, 0.34, 0.37)
FRAME_RGB = (0.27, 0.43, 0.66)
HEAD_RGB = (0.20, 0.21, 0.23)


def up(solid, dy):
    return solid.translate([0, -dy, 0])


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    head = sh.in_body(sh.build())
    labels = []
    for name, p in sh.lens_points().items():
        b = sh.in_body(sh.m3.Manifold.sphere(0.5, 8).translate(list(p)))
        bb = b.bounding_box()
        labels.append((name, ((bb[0] + bb[3]) / 2, (bb[1] + bb[4]) / 2, (bb[2] + bb[5]) / 2)))
    pick = {k: v for k, v in labels}
    render([(head, HEAD_RGB)], 60, 35, OUT / "10_sensor_head.png",
           "Sensor head: 5 thermal facets (fan), GenX320 wall (1/4\" screw slot), AI Camera pedestal",
           labels=[("thermal 3 (straight out)", pick["thermal 3 (+0 deg)"], (40, -120)),
                   ("GenX320 wall + 1/4\" slot", pick["GenX320 (approx.)"], (-120, -110)),
                   ("AI Camera pedestal", pick["AI Camera"], (100, -90))])
    body = bp.build()
    frame = bp.frame_in_place()
    render([(body, BODY_RGB), (frame, FRAME_RGB), (head, HEAD_RGB)], 122, 24, OUT / "11_case_with_head.png",
           "Pi 5 case + middle frame + sensor head (assembled)")
    render([(body, BODY_RGB), (up(frame, 40), FRAME_RGB), (up(head, 90), HEAD_RGB)], 122, 24,
           OUT / "12_exploded_with_head.png", "Exploded: body, middle frame, sensor head (4 x M3 through the corners)")
