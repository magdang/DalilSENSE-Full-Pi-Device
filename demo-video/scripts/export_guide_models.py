"""
Export the compact device with the THERMAL head for the assembly guide video: public/guide/*.stl + manifest.json.
Every part is in its assembled position (case-body coordinates, mm, -Y up). One id per part that moves on its own.

Run (needs manifold3d, numpy):  python demo-video/scripts/export_guide_models.py
"""
import json

import numpy as np

import export_models as em          # also puts the case folder on the path

import thermal_head as th           # noqa: E402

cc, ch, mh, pm = th.cc, th.ch, th.mh, th.pm
OUT = em.OUT.parent / "guide"
STEEL, ORANGE = (0.70, 0.71, 0.74), (0.95, 0.60, 0.15)
T = np.asarray(ch.TO_BODY, float)
parts = {}


def add(pid, solid, rgb, in_head=False):
    parts.setdefault((pid, tuple(rgb)), []).append(em.mesh_of(ch.in_body(solid) if in_head else solid))


def case(p):
    return [float(v) for v in T[:, :3] @ np.asarray(p, float) + T[:, 3]]


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    for name, s, rgb in pm.build_board():
        if not name.startswith("sensor_"):          # the head's own cable is drawn in the video
            add("pi", s, rgb)
    add("body", cc.build_body(), (0.16, 0.165, 0.18))
    add("frame", cc.build_frame(), (0.40, 0.44, 0.50))
    add("head", th.build(), (0.66, 0.69, 0.74), True)
    add("cover", th.build_cover(), (0.56, 0.59, 0.64), True)
    rename = {"event camera": "event", "event camera ribbon": "event", "RGB camera": "rgb", "RGB camera ribbon": "rgb",
              "RGB screws": "rgbScrews", "RGB nuts": "rgbNuts", "mux": "mux", "mux sockets": "mux", "mux plugs": "muxPlugs",
              "cable to the Pi": "muxPlugs"}
    for name, s, rgb in th.parts():
        if name in rename:
            add(rename[name], s, (0.09, 0.09, 0.10) if name == "event camera" else rgb, True)
        elif name.startswith("thermal"):
            k = name.split()[1]
            add(("thermalScrews" if "screws" in name else "cables" if "plug" in name else "thermal") + k, s, rgb, True)
        elif name.startswith("cable "):
            add("cables" + name[-1], s, rgb, True)
    bolt = th.hexagon(11.1, 4.0, 0, 0, 0).rotate([-90, 0, 0]).translate([mh.GENX_X, th.WALL_BACK + 0.01, th.T + 20])
    add("eventBolt", bolt, STEEL, True)
    for x, y in th.mux_holes():
        low = y > th.MUX_C[1]
        top, n = (-th.COVER_T, 8.0) if low else (th.MUX_Z, 6.0)
        add("coverScrews" if low else "muxScrews", th.cyl(2.8, 2.0, x, y, top - 2.0) + th.cyl(1.24, n, x, y, top - 0.01), STEEL, True)
    for x, y in ch.screw_xy():
        add("earScrews", th.cyl(2.8, 2.4, x, y, th.T) + th.cyl(1.5, 10.0, x, y, th.T - 10.0), STEEL, True)
        add("earNuts", th.hexagon(5.5, 2.4, x, y, -cc.DECK_T - 2.4) - th.cyl(1.5, 9, x, y, -9), STEEL, True)
    g = cc.LOCK_GAP + cc.LOCK_SKIN
    for (wall, pos), (_, shank) in zip(cc.SNAPS, cc.lock_parts()):
        add("sideScrews", shank + cc._cyl_wall(wall, pos, 5.6, -6.0, -3.6), STEEL)
        add("sideNuts", cc.wall_box(wall, pos, g + 0.1, g + 2.5, -2.75, 2.75, cc.LOCK_Y - 2.75, cc.LOCK_Y + 2.75), STEEL)
    add("hook", cc.hook(0), (0.55, 0.57, 0.61))

    out = []
    for k, ((pid, rgb), tris) in enumerate(parts.items()):
        tris = np.concatenate(tris)
        em.save_stl(tris, OUT / f"{pid}_{k}.stl")
        out.append({"file": f"{pid}_{k}.stl", "id": pid, "color": "#%02x%02x%02x" % tuple(int(c * 255) for c in rgb)})
    normals = {f"thermal{k + 1}": [float(v) for v in T[:, :3] @ ch.facet_frame(a)[:3, 2]] for k, a in enumerate(ch.facet_angles())}
    zones = [np.array(s.bounding_box()) for _, s, _ in pm.camera_cables()]
    plug = next(np.array(s.bounding_box()) for n, s, _ in pm.build_board() if n == "sensor_plug")
    ye, yc = mh.ai_board_y()
    anchors = {
        "eventOut": case([mh.GENX_X, th.WALL_BACK + 1.25, -6.0]), "rgbOut": case([mh.AI_X, yc + (1 if yc > ye else -1), -6.0]),
        "muxOut": case([th.MUX_X[1] + 2, 14, -9]),
        "csi0": [float((zones[0][0] + zones[0][3]) / 2), float(zones[0][4]), float((zones[0][2] + zones[0][5]) / 2)],
        "csi1": [float((zones[1][0] + zones[1][3]) / 2), float(zones[1][4]), float((zones[1][2] + zones[1][5]) / 2)],
        "gpio": [float((plug[0] + plug[3]) / 2), float(plug[1]), float((plug[2] + plug[5]) / 2)]}
    centre = [cc.CX, (cc.RIM_Y + 60) / 2, cc.CZ]
    (OUT / "manifest.json").write_text(json.dumps({"parts": out, "normals": normals, "anchors": anchors, "centre": centre}, indent=1))
    print(len(out), "files", sum(len(np.concatenate(t)) for t in parts.values()), "triangles", json.dumps(anchors), "window", ch.frame_window())
