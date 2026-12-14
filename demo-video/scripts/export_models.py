"""
Export the compact Pi 5 device as 3D models for the video's assembly scene.

Every part is written in its ASSEMBLED position (case-body coordinates, mm), grouped the way the video
puts the device together:  pi (Raspberry Pi 5 + cooler), hat (AI HAT+ 2 on its spacers), body, frame,
head (minimal sensor head), evcam (GenX320 event camera + ribbon), aicam (AI Camera + ribbon).
Printed parts are black, as printed. One binary STL per (group, colour), plus models/manifest.json.

Run (needs manifold3d, numpy):  python demo-video/scripts/export_models.py
"""
import json
import struct
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "hardware/case/Compact Pi5"))
import compact_case as cc      # noqa: E402
import compact_head as ch      # noqa: E402
import minimal_head as mh      # noqa: E402

pm = cc.pm
OUT = Path(__file__).resolve().parents[1] / "public" / "models"
PRINT = (0.075, 0.078, 0.085)          # black PLA


def mesh_of(solid):
    m = solid.to_mesh()
    v = np.asarray(m.vert_properties)[:, :3].astype(np.float32)
    t = np.asarray(m.tri_verts).astype(np.int64)
    return v[t]                                     # (n, 3, 3)


def save_stl(tris, path):
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    n = np.cross(b - a, c - a)
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tris), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tris
    with open(path, "wb") as f:
        f.write(b"DalilSENSE demo".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        f.write(rec.tobytes())


def board_group(name):
    if name.startswith(("hat_", "pcie_")):
        return "hat"
    return "pi"


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    parts = {}                                      # (group, rgb) -> [tris]

    def add(group, solid, rgb):
        key = (group, tuple(round(c, 3) for c in rgb))
        parts.setdefault(key, []).append(mesh_of(solid))

    for name, s, rgb in pm.build_board():
        add(board_group(name), s, rgb)
    add("body", cc.build_body(), PRINT)
    add("frame", cc.build_frame(), PRINT)
    add("head", ch.in_body(mh.build()), PRINT)
    for name, s, rgb in mh.placeholders():
        group = "evcam" if name.startswith("event") else "aicam"
        if name in ("event camera",):
            rgb = (0.05, 0.05, 0.055)               # GenX320 kit: black housing
        add(group, ch.in_body(s), rgb)

    manifest = []
    for k, ((group, rgb), tris) in enumerate(sorted(parts.items())):
        tris = np.concatenate(tris)
        fname = "%s_%d.stl" % (group, k)
        save_stl(tris, OUT / fname)
        manifest.append({"file": fname, "group": group, "color": "#%02x%02x%02x" % tuple(int(c * 255) for c in rgb),
                         "triangles": int(len(tris))})
    lens = {}
    T = np.asarray(ch.TO_BODY, float)
    for n, p in mh.lens_points().items():
        lens[n] = [float(x) for x in T[:, :3] @ np.asarray(p, float) + T[:, 3]]
    info = {"parts": manifest, "lens": lens,
            "outline_mm": [cc.XO1 - cc.XO0, cc.ZO1 - cc.ZO0],
            "note": "case-body coordinates in mm; -Y is up (toward the head)"}
    (OUT / "manifest.json").write_text(json.dumps(info, indent=2))
    for m in manifest:
        print(m)
    print("lens", lens)
