"""
Pictures of the harness mount of the compact Pi 5 case (compact_case.PRONG_DIR = "chest"): the two prongs
point at the chest, so the hook of the chest harness comes straight into them when the case is square to
the chest plate.

  h1_mount_as_worn.png      the device hanging from the hook, seen from the front
  h2_mount_from_behind.png  the same from the chest side: hook, prongs, shelf
  h3_mount_tilt_range.png   cut through the middle of the mount, seen from the side: tilted up, square, tilted down
  h4_mount_as_printed.png   the body on the print bed: with the print anchor of the prongs, and after cutting it off

The hook and the chest plate are stand-ins with assumed sizes (compact_case.HOOK_*).

Run: python render_mount.py      (needs: pip install manifold3d numpy pillow)
"""
import manifold3d as m3
from PIL import Image

import compact_case as cc
import compact_head as ch
import minimal_head as mh
from render_compact import render, OUT, BODY_RGB, FRAME_RGB, WORN

bp, pm, box = cc.bp, cc.pm, cc.box
ANCHOR_RGB = (0.95, 0.55, 0.10)        # the print anchor: cut off after printing
HEAD_RGB = (0.85, 0.45, 0.10)
HOOK_RGB = (0.95, 0.76, 0.12)
PLATE_RGB = (0.80, 0.80, 0.83)
TILTS = (-30, 0, 20)            # shown in h3: degrees from square, negative = cameras up


def device():
    """[(solid, rgb)] of the whole device in body coordinates."""
    head = ch.in_body(mh.build())
    objs = [(cc.build_body(), BODY_RGB), (cc.build_frame(), FRAME_RGB), (head, HEAD_RGB)]
    objs += [(ch.in_body(s), rgb) for _, s, rgb in mh.placeholders()]
    return objs + [(s, rgb) for _, s, rgb in pm.build_board()]


def chest_plate():
    """A plain slab where the harness plate is when the case is square: HOOK_ARM behind the thumbscrew."""
    yc, zc = cc.prong_axis()
    mx = cc.mount_x()
    return box(mx - 32, mx + 32, yc + cc.HOOK_ARM, yc + cc.HOOK_ARM + 3, zc - 30, zc + 62)


def tilted(solid, tilt):
    """The case turned on the thumbscrew by tilt (see cc.hook) while hook and chest plate stay where they are."""
    yc, zc = cc.prong_axis()
    return solid.translate([0, -yc, -zc]).rotate([-tilt, 0, 0]).translate([0, yc, zc])


def worn(objs):
    return [(s.transform(WORN), rgb) for s, rgb in objs]


def worn_pt(p):
    return (p[0], p[2], -p[1])


def side_cut(objs, tilt, path, title):
    """Cut at the middle of the mount, seen from the +X side: the chest is on the left, the cameras look right."""
    yc, zc = cc.prong_axis()
    mx = cc.mount_x()
    scene = [(tilted(s, tilt), rgb) for s, rgb in objs] + [(cc.hook(0), HOOK_RGB), (chest_plate(), PLATE_RGB)]
    keep = box(-300, mx, cc.RIM_Y - 46, yc + cc.HOOK_ARM + 4, zc - 34, zc + 64)       # far half, around the mount
    scene = [(s ^ keep, rgb) for s, rgb in scene]
    scene = [(s, rgb) for s, rgb in scene if s.volume() > 1e-6]
    for y, z in ((cc.RIM_Y - 46, zc - 34), (yc + cc.HOOK_ARM + 4, zc + 64)):          # same frame for every tilt
        scene.append((m3.Manifold.cube([0.02, 0.02, 0.02]).translate([mx - 1, y, z]), PLATE_RGB))
    render(worn(scene), 0, 0, path, title, width=700, cut_x=mx)


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    objs = device()
    yc, zc = cc.prong_axis()
    mx = cc.mount_x()
    hook, plate = (cc.hook(0), HOOK_RGB), (chest_plate(), PLATE_RGB)

    render(worn(objs + [hook, plate]), 62, 14, OUT / "h1_mount_as_worn.png",
           "As worn, square to the chest plate: the hook comes straight from the chest into the two prongs",
           labels=[("hook of the harness (stand-in)", worn_pt((mx + 7.7, yc + 14, zc - 4)), (150, -150)),
                   ("chest plate (stand-in)", worn_pt((mx - 20, yc + cc.HOOK_ARM, zc - 22)), (60, -60)),
                   ("the case's two prongs, on a shelf", worn_pt((mx + 6, yc - cc.MOUNT_ROOT - 3, zc + 2)), (130, -20))])

    render(worn(objs + [hook]), -52, 24, OUT / "h2_mount_from_behind.png",
           "From the chest side (chest plate left out): the prongs hang from a shelf on the top wall and point at the chest",
           labels=[("shelf, 6 mm thick", worn_pt((mx + 6, yc - cc.MOUNT_ROOT - 3, zc + 4)), (60, -90)),
                   ("two prongs, thumbscrew through here", worn_pt((mx + 4.6, yc, zc)), (90, 30)),
                   ("hook", worn_pt((mx - 7.7, yc + 20, zc)), (-160, -40)),
                   ("floor (toward the chest)", worn_pt((mx + 20, cc.FLOOR_OUT_Y, zc + 55)), (80, 60))])

    panels = []
    for tilt in TILTS:
        name = "square to the chest plate" if tilt == 0 else f"tilted {abs(tilt)} deg {'up' if tilt < 0 else 'down'}"
        path = OUT / f"_h3_{tilt:+d}.png"
        side_cut(objs, tilt, path, name)
        panels.append(Image.open(path).convert("RGB"))
        path.unlink()
    height = max(p.height for p in panels)
    sheet = Image.new("RGB", (sum(p.width for p in panels), height), "white")
    x = 0
    for p in panels:
        sheet.paste(p, (x, 0))
        x += p.width
    sheet.save(OUT / "h3_mount_tilt_range.png")
    print("wrote h3_mount_tilt_range.png", sheet.size)

    body = cc.build_body()
    near = body ^ box(mx - 34, mx + 34, -300, 300, -300, cc.ZO0 + 14)             # the mount and the wall around it
    anchor = cc.print_anchor() - body
    z_far, y_bed = zc - bp.PRONG_R, cc.FLOOR_OUT_Y
    z_fin = z_far - cc.PRINT_FIN_GAP - cc.PRINT_FIN_T
    x_neck = mx + bp.PRONG_GAP / 2 + bp.PRONG_T / 2
    panels = []
    for name, objs, az, el, title, labels in (
        ("a", [(near, BODY_RGB), (anchor, ANCHOR_RGB)], -62, 52,
         "As it prints (floor on the bed): the orange print anchor holds the two prongs",
         [("pad, 0.4 mm on the bed", (mx + 12, y_bed, z_far - 4), (60, 60)),
          ("fin", (mx + 9, y_bed - 9, z_fin), (120, 40)),
          ("neck (2): cut here", (x_neck, y_bed - 15.9, z_far - 0.4), (150, 0)),
          ("prong (2)", (mx + bp.PRONG_GAP / 2 + bp.PRONG_T, y_bed - 14, zc + 3), (150, -40)),
          ("shelf", (mx + 4, yc - cc.MOUNT_ROOT - cc.MOUNT_SHELF_T, zc + 8), (140, -120))]),
        ("b", [(near, BODY_RGB)], -62, 34, "After cutting the anchor off: the mount as it is used",
         [("flat end", (mx + 4.6, y_bed, zc + 2), (90, 60)),
          ("thumbscrew hole", (mx + 4.6, yc, zc), (120, -10))])):
        path = OUT / f"h4_{name}.png"
        render(objs, az, el, path, title, labels=labels, width=1000, margin=130)
        panels.append(Image.open(path).convert("RGB"))
        path.unlink()
    sheet = Image.new("RGB", (sum(p.width for p in panels), max(p.height for p in panels)), "white")
    x = 0
    for p in panels:
        sheet.paste(p, (x, 0))
        x += p.width
    sheet.save(OUT / "h4_mount_as_printed.png")
    print("wrote h4_mount_as_printed.png", sheet.size)
