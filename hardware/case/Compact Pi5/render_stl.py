"""
Pictures of an STL file exactly as it is on disk: what the slicer gets, not a fresh build from the scripts.
Reads the file, checks that it is one closed solid, prints its size and volume, and renders four views
in print orientation (Z up, as it lies on the bed) plus one sheet with all four.

  <prefix>1_mount_side.png   <prefix>2_port_side.png   <prefix>3_from_above.png   <prefix>4_from_below.png
  <prefix>sheet.png

Run: python render_stl.py ["file.stl"] [prefix]      default: the print-ready compact body, prefix "s"
     (needs: pip install manifold3d numpy pillow)
"""
import struct
import sys
from pathlib import Path

import manifold3d as m3
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "Case Body V4"))
from render_v4 import render          # noqa: E402

OUT = HERE / "renders"
RGB = (0.33, 0.34, 0.37)
TO_RENDER = [[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]]      # print (x, y, z up) -> the renderer's body frame
VIEWS = [("1_mount_side", -62, 24, "back wall with the harness mount"),
         ("2_port_side", 58, 24, "port wall (USB-C / HDMI window) and microSD wall"),
         ("3_from_above", -90, 89.5, "from above, into the open rim"),
         ("4_from_below", -62, -32, "from below: the face that lies on the bed")]


def load_stl(path):
    """A binary STL file as a manifold solid (vertices that share a position are merged)."""
    raw = Path(path).read_bytes()
    n = struct.unpack("<I", raw[80:84])[0]
    rec = np.frombuffer(raw, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)
    verts = rec["v"].reshape(-1, 3).astype(np.float64)
    uniq, inv = np.unique(np.round(verts, 4), axis=0, return_inverse=True)
    solid = m3.Manifold(m3.Mesh(vert_properties=uniq.astype(np.float32), tri_verts=inv.reshape(-1, 3).astype(np.uint32)))
    return solid, n


if __name__ == "__main__":
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / "Compact Body - print ready.stl"
    prefix = sys.argv[2] if len(sys.argv) > 2 else "s"
    solid, tris = load_stl(path)
    b = np.asarray(solid.bounding_box())
    print(f"{path.name}: {path.stat().st_size} bytes, {tris} triangles")
    print(f"  closed solid: {solid.status() == m3.Error.NoError} ({solid.status()}), pieces: {len(solid.decompose())}")
    print(f"  size {b[3] - b[0]:.1f} x {b[4] - b[1]:.1f} x {b[5] - b[2]:.1f} mm, lowest point Z = {b[2]:.2f}, "
          f"volume {solid.volume() / 1000:.1f} cm3")
    OUT.mkdir(exist_ok=True)
    shown, panels = solid.transform(TO_RENDER), []
    for name, az, el, title in VIEWS:
        out = OUT / f"{prefix}{name}.png"
        render([(shown, RGB)], az, el, out, f"{path.name}: {title}", width=1000)
        panels.append(Image.open(out).convert("RGB"))
    w = max(p.width for p in panels)
    rows = [max(panels[i].height, panels[i + 1].height) for i in (0, 2)]
    sheet = Image.new("RGB", (2 * w, sum(rows)), "white")
    for i, p in enumerate(panels):
        sheet.paste(p, ((i % 2) * w, 0 if i < 2 else rows[0]))
    sheet.save(OUT / f"{prefix}sheet.png")
    print(f"wrote {prefix}sheet.png {sheet.size} and the four single views in {OUT.name}/")
