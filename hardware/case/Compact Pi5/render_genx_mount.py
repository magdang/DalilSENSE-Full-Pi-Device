"""
Pictures of how the event camera (Prophesee GenX320 kit module) is held on the minimal head:
its foot stands against the low wall and one 1/4"-20 screw goes through the wall's slot into the nut in the foot.

Run: python render_genx_mount.py      (writes renders/g1..g4)
"""
import manifold3d as m3

import minimal_head as mh
from render_compact import render, OUT

box = mh.box
T, GX = mh.T, mh.GENX_X
SCREW = (6.35, 9.5)             # 1/4"-20, 3/8" long under the head
SCREW_HEAD = (12.0, 4.0)
HEAD_RGB, SCREW_RGB = (0.85, 0.45, 0.10), (0.78, 0.78, 0.80)


def screw(thread_z=None, drop=0.0):
    zc = T + (sum(mh.SLOT_Z) / 2 if thread_z is None else thread_z)
    d, length = SCREW
    hd, hh = SCREW_HEAD
    s = m3.Manifold.cylinder(length, d / 2, d / 2, 40).rotate([90, 0, 0]).translate([GX, mh.WALL_BACK_Y, zc])
    s += m3.Manifold.cylinder(hh, hd / 2, hd / 2, 6).rotate([90, 0, 0]).translate([GX, mh.WALL_BACK_Y + hh, zc])
    return s.translate([0, drop, 0])


def parts(lift=0.0, drop=0.0, half=False):
    head = mh.build()
    sc = screw(drop=drop)
    out = [(head, HEAD_RGB)]
    for name, solid, rgb in mh.placeholders():
        if name == "event camera":
            solid = solid - screw()
        if name.startswith("event"):
            solid = solid.translate([0, -lift, 0])
        out.append((solid, rgb))
    out.append((sc, SCREW_RGB))
    if half:
        keep = box(-200, GX, -24.0, 200, -200, 200)      # the lower two thirds are enough
        out = [(s ^ keep, rgb) for s, rgb in out]
    return out


if __name__ == "__main__":
    head = mh.build()
    cam = {n: s for n, s, _ in mh.placeholders()}["event camera"]
    foot_in = SCREW[1] - mh.WALL_T - 0.4
    print(f"screw vs head {(screw() ^ head).volume():.2f} mm3 (must be 0); screw reaches {foot_in:.1f} mm into the "
          f"{mh.STACK_H - mh.BODY_W:.0f} mm foot; {mh.WALL_W - 2 * mh.GUSSET[0]:.0f} mm between the gussets for a "
          f"{SCREW_HEAD[0]:.0f} mm screw head; camera body {mh.WALL_FACE_Y - 0.4 - mh.STACK_H + mh.HALF_D:.1f} mm inside the head's upper edge")
    zc = T + sum(mh.SLOT_Z) / 2
    yf = mh.WALL_FACE_Y
    lens_y = yf - 0.4 - (mh.STACK_H - mh.BODY_W) - mh.BODY_W / 2
    render(parts(), 122, 16, OUT / "g1_event_camera_attached.png",
           "Event camera attached, seen from the front as worn: it stands on the wall like on a tripod plate",
           labels=[("event camera", (GX, lens_y, zc + 10), (140, -380)),
                   ("its foot rests on the wall", (GX - 8.9, yf - 3, zc + 6), (-330, 60)),
                   ("RGB camera", (mh.AI_X, mh.AI_Y, T + 8), (-200, -300))])
    render(parts(), 118, -38, OUT / "g2_event_camera_screw.png",
           "Same, seen from below: one 1/4\" screw goes up through the wall's slot into the nut in the camera's foot",
           labels=[("1/4\"-20 screw, 3/8\" (9.5 mm) long", (GX, mh.WALL_BACK_Y + 4, zc), (-420, 120)),
                   ("ribbon comes out under the foot, through the notch", (GX, mh.WALL_BACK_Y + 1.5, T + 2), (60, 150))])
    render(parts(half=True), 0, 0, OUT / "g3_event_camera_cut.png",
           "Cut through the middle of the camera, seen from the side (lens to the right, up = up when worn)", cut_x=GX,
           labels=[("1/4\" screw, from below", (GX, mh.WALL_BACK_Y + 2, zc), (-60, 150)),
                   ("wall, 4 mm thick", (GX, yf + 2, T + mh.WALL_H - 2), (-40, 130)),
                   ("camera foot with its 1/4\" nut", (GX, yf - 4, zc + 5), (60, -150)),
                   ("slot in the wall: the camera can slide 6 mm", (GX, yf + 2, T + mh.SLOT_Z[0] - 1), (300, 330)),
                   ("ribbon, down into the case", (GX, mh.WALL_BACK_Y + 1.2, T - 3), (20, 110)),
                   ("lens", (GX, lens_y, zc + mh.LENS_TIP), (-150, -110))])
    render(parts(lift=20.0, drop=18.0), 118, -30, OUT / "g4_event_camera_exploded.png",
           "How it goes together: camera down onto the wall, ribbon through the notch, screw from below",
           labels=[("1. feed the ribbon through the notch", (GX, yf + 2, T + 4), (-470, 40)),
                   ("2. stand the foot on the wall", (GX, yf - 20, zc + 4), (-420, -60)),
                   ("3. screw from below, then tighten", (GX, mh.WALL_BACK_Y + 22, zc), (60, 90))])
    render(parts(), -62, 18, OUT / "g5_event_camera_back.png",
           "Seen from behind (the case side): the camera's back sits between the two rails, not on top of them",
           labels=[("rail", (GX - mh.GENX_RAIL[0], lens_y - 12, 0), (-150, -200)),
                   ("rail", (GX + mh.GENX_RAIL[0], lens_y - 12, 0), (150, -200)),
                   ("guide rib beside the camera", (GX + mh.BODY_W / 2 + 1.4, lens_y + 8, T + 5), (160, 60)),
                   ("ribbon", (GX, mh.WALL_BACK_Y + 1.2, -4), (-220, 120))])
