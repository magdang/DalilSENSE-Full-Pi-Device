"""
"Compact Body - after printing.pdf": how to take the print anchor off the harness mount, step by step,
and what the mount looks like when it is done.

The body prints with a temporary anchor at the mount (compact_case.print_anchor(): pad, fin, two necks).
This script renders one picture per step from the same model that makes the print file and lays them out
in a two-page PDF:

  renders/p1_as_printed.png      the mount as it comes off the printer, anchor in orange
  renders/p2_cut_necks.png       side view: the neck between the fin and a prong, where to cut
  renders/p3_fin_off.png         fin gone: where the slicer's supports sit
  renders/p4_cut_pad.png         from below: the pad round the two prong ends
  renders/p5_final.png           the finished mount, from outside
  renders/p6_final_below.png     the finished mount, from below

Run: python after_printing_guide.py      (needs: pip install manifold3d numpy pillow reportlab)
"""
from PIL import Image, ImageChops
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import mm
from reportlab.platypus import Image as Picture, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle

import compact_case as cc
from render_compact import render, OUT, BODY_RGB

bp, box = cc.bp, cc.box
ANCHOR_RGB = (0.95, 0.55, 0.10)
PDF = cc.HERE / "Compact Body - after printing.pdf"


def trimmed(path, pad=14):
    """Cut the white border off a rendered picture, in place."""
    im = Image.open(path).convert("RGB")
    bbox = ImageChops.difference(im, Image.new("RGB", im.size, "white")).getbbox()
    if bbox:
        im = im.crop((max(bbox[0] - pad, 0), max(bbox[1] - pad, 0), min(bbox[2] + pad, im.width), min(bbox[3] + pad, im.height)))
    im.save(path)
    return path


def pictures():
    mx, (yc, zc) = cc.mount_x(), cc.prong_axis()
    y_bed, z_far = cc.FLOOR_OUT_Y, zc - bp.PRONG_R
    z_fin = z_far - cc.PRINT_FIN_GAP - cc.PRINT_FIN_T
    x_prong = mx + bp.PRONG_GAP / 2 + bp.PRONG_T / 2                # middle of the prong on the +X side
    y_shelf = yc - cc.MOUNT_ROOT
    body = cc.build_body()
    near = body ^ box(mx - 34, mx + 34, -300, 300, -300, cc.ZO0 + 14)
    anchor = cc.print_anchor() - body
    pad = anchor ^ box(-300, 300, y_bed - cc.PRINT_PAD_T - 0.001, y_bed + 1, -300, 300)
    B, A, P = [(near, BODY_RGB)], [(anchor, ANCHOR_RGB)], [(pad, ANCHOR_RGB)]
    side = mx + 34                                                  # any X: the side view looks along X
    shots = (
        ("p1_as_printed.png", B + A, -62, 52,
         [("pad", (mx + 12, y_bed, z_far - 4), (30, 45)),
          ("fin", (mx + 9, y_bed - 9, z_fin), (70, 30)),
          ("neck (2)", (x_prong, y_bed - 15.9, z_far - 0.4), (90, 0)),
          ("prong (2)", (mx + bp.PRONG_GAP / 2 + bp.PRONG_T, y_bed - 14, zc + 3), (95, -25)),
          ("shelf", (mx + 4, y_shelf - cc.MOUNT_SHELF_T, zc + 8), (80, -75))]),
        ("p2_cut_necks.png", B + A, 0, 3,
         [("neck: cut here", (side, y_bed - 2.2, z_far + 1.0), (45, 85)),
          ("fin", (side, y_bed - 12, z_fin + 0.6), (-30, -45)),
          ("pad", (side, y_bed - 0.2, z_far - 6), (-5, 55)),
          ("prong", (side, yc - 5, zc + 4.5), (60, 25)),
          ("shelf", (side, y_shelf - 3, zc), (25, -50)),
          ("body wall", (side, y_bed - 30, cc.ZO0 + 1.3), (25, -35))]),
        ("p3_fin_off.png", B + P, -62, 34,
         [("support strip in the slot", (mx, y_bed - 4, z_far + 1), (-10, 120)),
          ("support under the shelf", (mx + 6, y_shelf + 4, zc + 10), (70, 75)),
          ("pad: step 4", (mx + 12, y_bed, z_far - 4), (60, 35))]),
        ("p4_cut_pad.png", B + P, -62, -38,
         [("cut along the floor's edge", (mx - 9, y_bed, cc.ZO0 + 1.2), (20, 95)),
          ("prong ends: cut round them", (x_prong, y_bed, zc), (70, -55)),
          ("underside of the floor", (mx + 22, y_bed, cc.ZO0 + 9), (20, 60))]),
        ("p5_final.png", B, -62, 34,
         [("flat end", (mx + 4.6, y_bed, zc + 2), (75, 30)),
          ("thumbscrew hole", (mx + 4.6, yc, zc), (85, -10)),
          ("slot, 3.3 mm", (mx, y_bed - 3, z_far + 1), (-15, 75))]),
        ("p6_final_below.png", B, -62, -38,
         [("prong ends, clean", (mx, y_bed, zc), (60, -60)),
          ("underside of the floor", (mx + 22, y_bed, cc.ZO0 + 9), (20, 60))]),
    )
    out = {}
    for name, objs, az, el, labels in shots:
        render(objs, az, el, OUT / name, "", labels=labels, width=640, margin=105)     # small: the labels stay readable
        out[name[:2]] = trimmed(OUT / name)
    return out


def build_pdf(pic):
    base = getSampleStyleSheet()
    body = ParagraphStyle("body", parent=base["Normal"], fontName="Helvetica", fontSize=10.5, leading=14.5)
    small = ParagraphStyle("small", parent=body, fontSize=9, leading=12, textColor=colors.HexColor("#444444"))
    title = ParagraphStyle("title", parent=base["Title"], fontName="Helvetica-Bold", fontSize=20, leading=24, alignment=0, spaceAfter=2)
    sub = ParagraphStyle("sub", parent=body, fontSize=12, leading=16, textColor=colors.HexColor("#444444"), spaceAfter=8)
    step = ParagraphStyle("step", parent=body, fontName="Helvetica-Bold", fontSize=13, leading=17, spaceBefore=10, spaceAfter=3)
    note = ParagraphStyle("note", parent=body, backColor=colors.HexColor("#FFF3E0"), borderColor=colors.HexColor("#E08A1A"),
                          borderWidth=0.8, borderPadding=6, spaceBefore=8, spaceAfter=10)

    def picture(key, width_mm, max_height_mm=None):
        with Image.open(pic[key]) as im:
            w, h = im.size
        width = width_mm * mm
        height = width * h / w
        if max_height_mm and height > max_height_mm * mm:
            height = max_height_mm * mm
            width = height * w / h
        return Picture(str(pic[key]), width=width, height=height)

    def beside(left, right, caption_left, caption_right):
        t = Table([[left, right], [Paragraph(caption_left, small), Paragraph(caption_right, small)]], colWidths=[87 * mm, 87 * mm])
        t.setStyle(TableStyle([("VALIGN", (0, 0), (-1, 0), "MIDDLE"), ("VALIGN", (0, 1), (-1, 1), "TOP"),
                               ("ALIGN", (0, 0), (-1, -1), "CENTER"), ("TOPPADDING", (0, 0), (-1, -1), 3)]))
        return t

    gap, neck, pad_t = bp.PRONG_GAP, cc.PRINT_NECK_W, cc.PRINT_PAD_T
    top = cc.MOUNT_PIVOT_UP + cc.MOUNT_ROOT - cc.PRINT_FIN_BELOW_SHELF
    story = [
        Paragraph("Compact Pi 5 case body: after printing", title),
        Paragraph("Taking the print anchor off the harness mount", sub),
        Paragraph("The body prints with a temporary anchor at the harness mount, orange in the pictures: a pad on the bed, "
                  "an upright fin and two thin necks. It held the two prongs while they printed. It has to come off, "
                  "because the hook of the chest harness needs that space.", body),
        Spacer(1, 4),
        Paragraph("<b>Tools:</b> flush cutters (side cutters), a hobby knife, pointed pliers.", body),
        Paragraph("<b>Take care:</b> hold the body or the fin. Never bend a prong sideways: that is the direction "
                  "in which the prongs are weakest.", note),
        beside(picture("p1", 84, 80), picture("p2", 84, 80),
               "As it comes off the printer. Supports added by the slicer are not drawn.",
               "Seen from the side: the neck fills the corner between the fin and the round end of the prong."),
        Paragraph("1. Cut the two necks", step),
        Paragraph(f"Each neck is a web {neck:.1f} mm thick between the fin and one prong, from the bed up to {top:.0f} mm. "
                  "Cut each one close to the prong, with the flat side of the cutters against the prong. "
                  "The lower part follows the round end of the prong. Up to 1 mm of the neck may stay.", body),
        Paragraph("2. Take the fin off", step),
        Paragraph("The fin now holds only on the pad. Rock it away from the prongs until it tears off, "
                  "or cut along its foot with the knife.", body),
        Paragraph("3. Pull the supports out", step),
        Paragraph("If the slicer added supports, pull them out with the pointed pliers: from under the shelf, and the thin strip "
                  f"in the {gap:.1f} mm slot between the prongs. Push the thumbscrew through both prongs; "
                  "if something is in the hole, clear it.", body),
        Paragraph("4. Cut the pad off", step),
        Paragraph(f"The pad is {pad_t:.1f} mm thick. Cut it along the edge of the floor, then round the flat end of each prong, "
                  "flush with the prong. Nothing may stay in the slot or beside the prong ends: the hook turns there.", body),
        PageBreak(),
        beside(picture("p3", 84, 74), picture("p4", 84, 74),
               "Step 3: fin gone. The supports are not drawn; the labels show where they sit.",
               "Step 4: seen from below, the face that lay on the bed. The two dark rectangles in the pad are the prong ends."),
        Paragraph("The finished mount", step),
        Paragraph(f"Two prongs with flat ends, an open slot of {gap:.1f} mm between them and a clear thumbscrew hole. "
                  "Everything orange is gone.", body),
        Spacer(1, 4),
        beside(picture("p5", 84, 74), picture("p6", 84, 74), "From outside.", "From below."),
        Paragraph("Check before you assemble", step),
        Paragraph("1. The thumbscrew passes through both prongs.", body),
        Paragraph("2. The hook of the harness slides in: its middle prong into the slot, its outer prongs beside the case's prongs.", body),
        Paragraph("3. With the thumbscrew tight, the case sits square to the chest plate, floor toward the chest. "
                  "Loosen it a little: the case should tilt up and down.", body),
        Paragraph("4. The middle frame and the sensor head from the first print fit this body unchanged.", body),
        Paragraph("If the hook does not go in, look for what is left of a neck or of the pad at the prong ends and trim it.", note),
    ]
    doc = SimpleDocTemplate(str(PDF), pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm, topMargin=16 * mm, bottomMargin=16 * mm,
                            title="Compact Pi 5 case body: after printing", author="DalilSENSE")
    doc.build(story)
    print(f"wrote {PDF.name}")


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    build_pdf(pictures())
