"""
Pictures of the thermal sensor head (thermal_head.py) on the compact Pi 5 case.

Run: python render_thermal.py      (needs: pip install manifold3d numpy pillow)
"""
from render_compact import BODY_RGB, FRAME_RGB, OUT, WORN, cc, hp, render, worn

import thermal_head as th

HEAD_RGB = (0.93, 0.52, 0.13)
COVER_RGB = (0.98, 0.72, 0.38)

if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    head, cover = th.build(), th.build_cover()
    mounted = [(n, s, c) for n, s, c in th.parts() if not n.startswith("tool")]
    W = lambda s: th.ch.in_body(s).transform(WORN)
    case = [(cc.build_body().transform(WORN), BODY_RGB), (cc.build_frame().transform(WORN), FRAME_RGB)]
    front = [(W(head), HEAD_RGB), (W(cover), COVER_RGB)] + [(W(s), c) for _, s, c in mounted]
    lens = {k: worn(hp(*v)) for k, v in th.mh.lens_points().items()}
    dome_y = sum(th.DOME_Y) / 2
    labels = [("RGB camera", lens["AI Camera"], (60, -80)), ("event camera", lens["GenX320"], (60, -190)),
              ("3 thermal cameras, 20 degrees apart", worn(hp(0, dome_y, th.T + th.FACET_TOP + 11)), (60, 130))]
    render(case + front, 62, 14, OUT / "t1_as_worn.png", "Thermal head on the compact case, as worn", labels=labels)
    render(case + front, 90, 0, OUT / "t2_front.png", "From the front, as worn: the thermal cameras cover the RGB camera's view", labels=labels)
    render([(W(head), HEAD_RGB)] + [(W(s), c) for _, s, c in mounted], 262, -8, OUT / "t3_mux_inside.png",
           "Head from behind, cover and case removed: the mux sits inside the dome",
           labels=[("mux", worn(hp(*th.MUX_C, th.MUX_Z)), (80, 150)),
                   ("M2 nut in its pocket", worn(hp(*th.mh.ai_holes()[0], 0)), (60, -110))])
    render([(p, HEAD_RGB) for p in th.fit_test()], 250, 45, OUT / "t4_fit_test.png",
           "Fit test: RGB mount, one thermal facet, the mux's seat")
