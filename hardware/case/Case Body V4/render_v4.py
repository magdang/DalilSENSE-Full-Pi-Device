"""
Preview renders of Case Body V4 with the simulated Jetson + UPS stack inside.
Small software z-buffer renderer (numpy + Pillow), orthographic views.

Run: python render_v4.py      (needs: pip install manifold3d numpy pillow)
"""
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import build_case_body_v4 as b4
import stack_model as st

HERE = Path(__file__).resolve().parent
OUT = HERE / "renders"
BODY_RGB = (0.33, 0.34, 0.37)
FRAME_RGB = (0.27, 0.43, 0.66)
box = st.box


def font(size):
    for p in ("/System/Library/Fonts/Helvetica.ttc", "/Library/Fonts/Arial.ttf",
              "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(p, size)
        except OSError:
            pass
    return ImageFont.load_default()


def tris_up(solid):
    """Triangles in a Z-up frame: body (x, y, z) -> (x, z, -y)."""
    m = solid.to_mesh()
    v = np.asarray(m.vert_properties)[:, :3].astype(np.float64)
    t = v[np.asarray(m.tri_verts)]
    return np.stack([t[..., 0], t[..., 2], -t[..., 1]], axis=-1)


def render(objs, az, el, path, title, labels=(), width=1400, ss=2, margin=70, cut_x=None):
    """objs: [(solid, rgb)]. labels: [(text, (x, y, z) body point, (dx, dy) px offset)]."""
    a, e = np.radians(az), np.radians(el)
    c = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])   # toward the camera
    r = np.array([-np.sin(a), np.cos(a), 0.0])
    u = np.cross(c, r)
    light = c * 0.75 + u * 0.55 - r * 0.35
    light /= np.linalg.norm(light)

    meshes = [(tris_up(s), np.array(rgb)) for s, rgb in objs]
    pts = np.concatenate([t.reshape(-1, 3) for t, _ in meshes])
    px, py = pts @ r, pts @ u
    W = width * ss
    scale = (W - 2 * margin * ss) / (px.max() - px.min())
    H = int((py.max() - py.min()) * scale + 2 * margin * ss + 60 * ss)
    ox, oy = margin * ss - px.min() * scale, H - margin * ss + py.min() * scale

    zbuf = np.full((H, W), -np.inf)
    col = np.ones((H, W, 3))
    nrm = np.zeros((H, W, 3))
    ids = np.full((H, W), -1, dtype=np.int32)
    for oid, (t, rgb) in enumerate(meshes):
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        ln = np.linalg.norm(n, axis=1)
        keep = (ln > 1e-12) & ((n @ c) > 0)                      # drop degenerate and back faces
        t, n = t[keep], n[keep] / ln[keep, None]
        sx, sy, sz = (t @ r) * scale + ox, oy - (t @ u) * scale, t @ c
        shade = 0.38 + 0.62 * np.clip(n @ light, 0, 1)
        on_cut = np.zeros(len(t), bool) if cut_x is None else np.all(np.abs(t[:, :, 0] - cut_x) < 1e-3, axis=1)
        for i in range(len(t)):
            x, y, z = sx[i], sy[i], sz[i]
            x0, x1 = max(int(np.floor(x.min())), 0), min(int(np.ceil(x.max())), W - 1)
            y0, y1 = max(int(np.floor(y.min())), 0), min(int(np.ceil(y.max())), H - 1)
            if x1 < x0 or y1 < y0:
                continue
            den = (y[1] - y[2]) * (x[0] - x[2]) + (x[2] - x[1]) * (y[0] - y[2])
            if abs(den) < 1e-9:
                continue
            X, Y = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
            l0 = ((y[1] - y[2]) * (X - x[2]) + (x[2] - x[1]) * (Y - y[2])) / den
            l1 = ((y[2] - y[0]) * (X - x[2]) + (x[0] - x[2]) * (Y - y[2])) / den
            l2 = 1 - l0 - l1
            zz = l0 * z[0] + l1 * z[1] + l2 * z[2]
            sub = (slice(y0, y1 + 1), slice(x0, x1 + 1))
            m = (l0 >= -1e-6) & (l1 >= -1e-6) & (l2 >= -1e-6) & (zz > zbuf[sub])
            if not m.any():
                continue
            zbuf[sub][m] = zz[m]
            rgb_i = rgb * 0.55 + 0.45 if on_cut[i] else rgb * shade[i]   # cut faces: flat and lighter
            col[sub][m] = rgb_i
            nrm[sub][m] = n[i]
            ids[sub][m] = oid

    # outlines: object changes, depth steps, creases
    edge = np.zeros((H, W), bool)
    for ax in (0, 1):
        d_id = np.diff(ids, axis=ax) != 0
        zf = np.where(np.isfinite(zbuf), zbuf, -1e6)
        d_z = np.abs(np.diff(zf, axis=ax)) > 1.2
        d_n = np.sum(nrm * np.roll(nrm, -1, axis=ax), axis=2)
        d_n = (d_n[:-1] if ax == 0 else d_n[:, :-1]) < 0.75
        both = (ids[:-1] >= 0) if ax == 0 else (ids[:, :-1] >= 0)
        e_ = d_id | ((d_z | d_n) & both)
        if ax == 0:
            edge[:-1] |= e_
        else:
            edge[:, :-1] |= e_
    col[edge] *= 0.25

    img = Image.fromarray((np.clip(col, 0, 1) * 255).astype(np.uint8)).resize((W // ss, H // ss), Image.LANCZOS)
    d = ImageDraw.Draw(img)
    d.text((24, 16), title, fill=(20, 20, 20), font=font(26))
    f = font(17)
    for text, p, (dx, dy) in labels:
        q = np.array([p[0], p[2], -p[1]])
        x, y = ((q @ r) * scale + ox) / ss, (oy - (q @ u) * scale) / ss
        tx, ty = x + dx, y + dy
        d.line([(x, y), (tx, ty)], fill=(200, 30, 30), width=2)
        d.ellipse([x - 3, y - 3, x + 3, y + 3], fill=(200, 30, 30))
        bb = d.textbbox((0, 0), text, font=f)
        w, h = bb[2] - bb[0], bb[3] - bb[1]
        bx = tx - w - 8 if dx < 0 else tx
        d.rectangle([bx, ty - h / 2 - 5, bx + w + 8, ty + h / 2 + 7], fill=(255, 255, 255), outline=(200, 30, 30))
        d.text((bx + 4, ty - h / 2 - 3), text, fill=(20, 20, 20), font=f)
    img.save(path)
    print("wrote", path.name, img.size)


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    body = b4.build()
    frame = b4.frame_in_place()
    parts = st.build_stack()
    stack = [(s, rgb) for _, s, rgb in parts]
    v3 = b4.v3
    ymid_sw = (b4.SW_WIN_Y0 + b4.SW_WIN_Y1) / 2

    render([(body, BODY_RGB), (frame, FRAME_RGB)] + stack, 122, 20, OUT / "1_port_and_switch_side.png",
           "Case Body V4 - ports, charger jack and power switch (middle frame on)",
           labels=[("HDMI / USB / Ethernet", (10, st.Y_J_TOP - 9, 100.6), (-30, -150)),
                   ("8.4V charger jack", (st.X_JACK, st.Y_UPS_BOT + 6, 100.6), (60, 130)),
                   ("ON/OFF switch", (-53, ymid_sw, st.Z_SWITCH), (-40, 230)),
                   ("BOOT button", (-53, ymid_sw, st.Z_BOOT), (-130, 250))])

    render([(body, BODY_RGB)] + stack, 172, 10, OUT / "2_switch_window.png",
           "Switch side (-X wall): recessed finger window for ON/OFF and BOOT",
           labels=[("ON/OFF lever (red)", (-53, st.Y_UPS_TOP - 2, st.Z_SWITCH), (-60, -120)),
                   ("BOOT", (-53, st.Y_UPS_TOP - 1.2, st.Z_BOOT), (30, -90)),
                   ("vents beside the cells", (-53, sum(b4.VENT_LOW_Y) / 2 + 3, 68), (-40, 90))])

    cut = st.X_EDGE - st.CELL_U[2]                               # through a cell axis
    half = box(-200, cut, 0, 200, -50, 200)
    sec = [(body ^ half, BODY_RGB), (frame ^ half, FRAME_RGB)] + [(s ^ half, rgb) for s, rgb in stack]
    sec = [(s, rgb) for s, rgb in sec if s.volume() > 1e-6]
    render(sec, 0, 4, OUT / "3_section.png",
           "Section through the stack (ports on the right): everything sits below the rim", cut_x=cut,
           labels=[("middle frame (unchanged)", (cut, v3.RIM_Y - 2.5, 20), (40, -50)),
                   ("heatsink: %.0f mm of air under the frame" % (st.TOP_CLEAR + 2), (cut, st.Y_HEATSINK_TOP + 6, 40), (-150, -95)),
                   ("Jetson carrier", (cut, st.Y_J_TOP + 0.8, 28), (-170, 10)),
                   ("UPS board", (cut, st.Y_UPS_TOP + 0.8, 60), (150, 60)),
                   ("18650 cell", (cut, st.Y_UPS_BOT + 10, 50), (-250, 60)),
                   ("solid block behind the harness prongs", (cut, b4.MOUNT_Y, 9.0), (40, 150)),
                   ("port opening", (cut, st.Y_J_TOP - 8, 98.5), (20, -120))])

    render([(body, BODY_RGB)] + stack, 90, 89.5, OUT / "4_top_view.png",
           "Top view without the frame (ports at the bottom, switch on the right)",
           labels=[("lower the stack 2 mm toward this wall, then slide right", (57.0, v3.RIM_Y, 50), (30, -180)),
                   ("switch lever groove", (-49, v3.RIM_Y, st.Z_SWITCH), (-30, -110)),
                   ("port faces %.1f mm inside the outer wall face" % (v3.PORT_WALL_OUT_Z - st.Z_J_FRONT - 2.5),
                    (10, st.Y_J_TOP - 10, st.Z_J_FRONT + 2.5), (-60, 60)),
                   ("free space behind the boards (frame footprint is larger)", (5, v3.RIM_Y, 10.5), (-200, 40))])

    render([(body, BODY_RGB)], -55, -32, OUT / "5_underside.png",
           "Underside: four recessed M2.5 screws go through the floor" + (" and the acrylic" if st.ACRYLIC else "") + " into the standoffs",
           labels=[("screw head recess", (st.hole_xz()[0][0], b4.FLOOR_OUT_Y, st.hole_xz()[0][1]), (60, 110)),
                   ("two prongs for the harness J-buckle", (b4.MOUNT_X, b4.prong_axis()[0], b4.prong_axis()[1]), (-380, 120))])

    test = b4.fit_test(body)
    render([(test, BODY_RGB)] + stack, 122, 24, OUT / "6_fit_test.png",
           "Quick fit test (switch-side strip) with the stack on it",
           labels=[("switch + BOOT window", (-53, b4.SW_WIN_Y0 - 1, st.Z_SWITCH), (-330, -150)),
                   ("charger-jack window", (st.X_JACK, st.Y_UPS_BOT + 6, 100.6), (70, 150)),
                   ("this side is not printed: prop it up 5 mm", (40, st.Y_SEAT, 90), (30, 150))])

    up = lambda solid, d: solid.translate([0, -d, 0])
    render([(body, BODY_RGB), (up(frame, 150), FRAME_RGB)] + [(up(sld, 78), rgb) for sld, rgb in stack],
           122, 18, OUT / "7_assembly_from_top.png",
           "Assembly from the top: stack into the body, 4 screws from below, then the frame clips on",
           width=1500, margin=360,
           labels=[("1. Jetson + batteries, acrylic " + ("on, its 4 screws out" if st.ACRYLIC else "plate removed"), (10, st.Y_UPS_BOT - 78, 98), (-420, 40)),
                   ("2. middle frame (your printed one) clips on the rim", (30, v3.RIM_Y - 153, 100), (-380, -60)),
                   ("switch lever slides down this groove", (-49.5, v3.RIM_Y, st.Z_SWITCH), (60, 60))])
