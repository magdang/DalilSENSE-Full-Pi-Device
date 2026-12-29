"""Labelled RGB images for the video, from a recording made with object detection on (reads only).

    python scripts/prepare_labels.py <data/group> --sheet out.jpg          every labelled image, to choose from
    python scripts/prepare_labels.py <data/group> --pick IDX IDX ...       writes public/labels/

The labels are the AI Camera's own (detections.csv in rgb-<group>/: one row per object, the box in pixels
of the saved image). Nothing is detected here; the boxes are drawn later, in the video.
"""
import argparse
import csv
import json
import re
import shutil
from collections import Counter, defaultdict
from pathlib import Path
from tempfile import TemporaryDirectory

from PIL import Image, ImageDraw

OUT = Path(__file__).resolve().parent.parent / "public" / "labels"

ap = argparse.ArgumentParser()
ap.add_argument("group", type=Path)
ap.add_argument("--sheet", type=Path)
ap.add_argument("--pick", type=int, nargs="*")
a = ap.parse_args()

g = a.group.resolve()
rgb = g / ("rgb-" + g.name)
run = json.loads((g / "run.json").read_text())
rrun = json.loads((rgb / "run.json").read_text())
rows = list(csv.DictReader(open(rgb / "detections.csv")))
frames = list(csv.DictReader(open(rgb / "frames.csv")))
click = int(run["start_click_mono_ns"])
by_idx = defaultdict(list)
for r in rows:
    by_idx[int(r["idx"])].append(r)

if a.sheet:
    idxs = sorted(by_idx)
    cols, tw, th = 8, 253, 190
    sheet = Image.new("RGB", (cols * tw, ((len(idxs) + cols - 1) // cols) * (th + 16)), "white")
    for n, i in enumerate(idxs):
        objs = by_idx[i]
        im = Image.open(rgb / objs[0]["file"]).convert("RGB")
        d = ImageDraw.Draw(im)
        for o in objs:
            x, y, w, h = (float(o[k]) for k in "xywh")
            d.rectangle([x, y, x + w, y + h], outline=(55, 126, 34), width=5)
        im = im.resize((tw, th))
        ox, oy = (n % cols) * tw, (n // cols) * (th + 16)
        sheet.paste(im, (ox, oy))
        t = (int(objs[0]["mono_ns"]) - click) / 1e9
        ImageDraw.Draw(sheet).text((ox + 3, oy + th + 2), "%d  %.1fs  %s" % (i, t, ", ".join(
            "%s %.2f" % (o["label"], float(o["score"])) for o in objs)), fill=0)
    sheet.save(a.sheet)
    print("wrote", a.sheet, len(idxs), "labelled images")

if a.pick:
    missing = [i for i in a.pick if not by_idx.get(i)]
    if missing:
        raise SystemExit(f"No detections for frame indices: {missing}")
    shots = []
    for i in a.pick:
        objs = by_idx[i]
        name = "label_%03d.jpg" % i
        shots.append({
            "idx": i, "file": name, "source": objs[0]["file"],
            "t_s": round((int(objs[0]["mono_ns"]) - click) / 1e9, 2),
            "objects": [{"label": o["label"], "score": float(o["score"]),
                         "box": [float(o[k]) for k in "xywh"]} for o in objs],
        })
    kinds = Counter(r["label"] for r in rows)
    detection = rrun.get("detection") or rrun.get("object_detection") or {}
    info = {
        "group": g.name,
        "model": detection.get("model"),
        "min_score": detection.get("min_score"),
        "duration_s": round((int(run["stop_click_mono_ns"]) - click) / 1e9, 1),
        "rgb_images": len(frames),
        "objects": len(rows),
        "labelled_images": len(by_idx),
        "kinds": len(kinds),
        "per_label": dict(kinds.most_common()),
        "shots": shots,
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=OUT.parent, prefix=".labels-") as temp:
        staged = Path(temp)
        size = None
        for shot in shots:
            with Image.open(rgb / shot["source"]) as image:
                image.load()
                if size is not None and size != image.size:
                    raise SystemExit(f"Image size differs at frame {shot['idx']}: {image.size} versus {size}")
                size = image.size
                if image.format == "JPEG":
                    shutil.copyfile(rgb / shot["source"], staged / shot["file"])
                else:
                    image.convert("RGB").save(staged / shot["file"], quality=95)
        info["size"] = size
        (staged / "labels.json").write_text(json.dumps(info, indent=1))
        OUT.mkdir(exist_ok=True)
        names = {shot["file"] for shot in shots}
        for name in names:
            (staged / name).replace(OUT / name)
        (staged / "labels.json").replace(OUT / "labels.json")
        for image in OUT.glob("label_*.jpg"):
            if image.is_file() and re.fullmatch(r"label_\d{3,}\.jpg", image.name) and image.name not in names:
                image.unlink()
    print("wrote", OUT, len(shots), "images;", info["objects"], "objects in", info["labelled_images"], "images,",
          info["kinds"], "kinds")
