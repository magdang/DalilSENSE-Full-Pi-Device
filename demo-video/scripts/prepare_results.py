"""
Prepare a real recording for the video's results scene (read-only on data/: it only reads the recording).

  python scripts/prepare_results.py <data/group> --preview out.jpg          strip of candidate moments
  python scripts/prepare_results.py <data/group> --from 40 --seconds 8      write public/results/

Writes into public/results/:
  evt/evt_<n>.png     event frames for the excerpt, 30 per second (33 ms of events each)
  rgb/rgb_<n>.jpg     the RGB image shown with each event frame (latest image at that moment)
  results.json        the run's numbers, the event-rate timeline, and the excerpt's frame list

Event time is mapped to the Pi's monotonic clock with frames.csv (sensor time and kernel time of every
camera buffer), the same clock the RGB images carry, so each event frame is paired by plain arithmetic.
Decoding uses tools/evtget/check_raw.py's decoder, on the excerpt's bytes only.
"""
import argparse
import csv
import json
import re
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "evtget"))
import check_raw  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "public" / "results"
W = H = 320
WRAP = 1 << 24
FPS = 30
BG, ON, OFF = (255, 255, 255), (31, 122, 224), (224, 69, 43)


def load(gdir):
    g = gdir.name
    run = json.loads((gdir / "run.json").read_text())
    evrun = json.loads((gdir / f"evt-{g}" / "run.json").read_text())
    rgbrun = json.loads((gdir / f"rgb-{g}" / "run.json").read_text())
    f = np.genfromtxt(gdir / f"evt-{g}" / "frames.csv", delimiter=",", names=True, dtype=np.int64)
    with open(gdir / f"rgb-{g}" / "frames.csv", newline="") as fh:
        rgb = [(int(r["mono_ns"]), r["file"]) for r in csv.DictReader(fh)]
    return run, evrun, rgbrun, f, rgb


def sensor_to_mono(f):
    """Linear fit sensor_us -> mono_ns over the buffers that carry events."""
    ok = f["first_sensor_us"] >= 0
    a, b = np.polyfit(f["last_sensor_us"][ok].astype(float), f["mono_ns"][ok].astype(float), 1)
    resid = f["mono_ns"][ok] - (a * f["last_sensor_us"][ok] + b)
    return a, b, float(np.median(np.abs(resid)) / 1e6)


def decode_span(gdir, f, mono0, mono1):
    """Events (x, y, p, mono_ns) of the buffers from mono0 to mono1."""
    g = gdir.name
    sel = np.flatnonzero((f["mono_ns"] >= mono0 - 20_000_000) & (f["mono_ns"] <= mono1 + 20_000_000) & (f["length"] > 0))
    if not len(sel):
        raise SystemExit("No event buffers in the selected time range")
    lo, hi = int(f["offset"][sel[0]]), int(f["offset"][sel[-1]] + f["length"][sel[-1]])
    with open(gdir / f"evt-{g}" / "events.raw", "rb") as fh:
        fh.seek(lo)
        payload = fh.read(hi - lo)
        if len(payload) != hi - lo:
            raise SystemExit(f"Truncated event recording: {fh.name}")
    x, y, p, t = check_raw.decode_evt3(payload)
    ok = (t >= 0) & (x >= 0) & (x < W) & (y >= 0) & (y < H)
    x, y, p, t = x[ok], y[ok], p[ok], t[ok]
    if not len(t):
        raise SystemExit("No valid events in the selected buffers")
    # the slice's time starts inside a 2^24 us wrap: put it back next to frames.csv's unwrapped time
    ref = int(f["first_sensor_us"][sel[0]])
    t = t + int(round((ref - t[0]) / WRAP)) * WRAP
    return x, y, p, t


def event_image(x, y, p, size=640):
    img = np.empty((H, W, 3), np.uint8)
    img[:] = BG
    img[y[p == 1], x[p == 1]] = ON
    img[y[p == 0], x[p == 0]] = OFF
    img = img[::-1, ::-1]                                 # as check_raw.py shows it: the sensor sits turned 180 deg
    return Image.fromarray(img).resize((size, size), Image.NEAREST)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("group", type=Path)
    ap.add_argument("--preview", type=Path)
    ap.add_argument("--preview-from", type=float, default=6.0)
    ap.add_argument("--preview-step", type=float, default=6.0)
    ap.add_argument("--from", dest="t0", type=float, default=40.0, help="excerpt start, s after the Start click")
    ap.add_argument("--seconds", type=float, default=8.0)
    a = ap.parse_args()
    gdir = a.group.resolve()
    run, evrun, rgbrun, f, rgb = load(gdir)
    click = run["start_click_mono_ns"]
    ka, kb, fit_ms = sensor_to_mono(f)
    rgb_mono = np.array([m for m, _ in rgb])

    def frame_at(mono):
        x, y, p, t = decode_span(gdir, f, mono - 33_000_000, mono)
        m = ka * t + kb
        s = (m > mono - 33_000_000) & (m <= mono)
        return x[s], y[s], p[s]

    def rgb_at(mono):
        i = max(0, int(np.searchsorted(rgb_mono, mono, "right")) - 1)
        return i, rgb[i][1]

    if a.preview:
        times = np.arange(a.preview_from, (f["mono_ns"][-1] - click) / 1e9 - 0.5, a.preview_step)
        tiles = []
        for ts in times:
            mono = click + int(ts * 1e9)
            ev = event_image(*frame_at(mono), size=240)
            _, name = rgb_at(mono)
            im = Image.open(gdir / f"rgb-{gdir.name}" / name).resize((320, 240))
            tile = Image.new("RGB", (560, 262), "white")
            tile.paste(im, (0, 0))
            tile.paste(ev, (320, 0))
            ImageDraw.Draw(tile).text((4, 244), "t = %.0f s" % ts, fill=(0, 0, 0))
            tiles.append(tile)
        cols = 4
        sheet = Image.new("RGB", (560 * cols, 262 * ((len(tiles) + cols - 1) // cols)), "white")
        for i, tile in enumerate(tiles):
            sheet.paste(tile, ((i % cols) * 560, (i // cols) * 262))
        sheet.save(a.preview)
        print("wrote", a.preview, len(tiles), "moments; sensor->mono fit, median error %.2f ms" % fit_ms)
        return

    start = click + int(a.t0 * 1e9)
    n = int(a.seconds * FPS)
    if n <= 0:
        raise SystemExit("--seconds must produce at least one frame")
    x, y, p, t = decode_span(gdir, f, start - 40_000_000, start + n * 1_000_000_000 // FPS)
    m = ka * t + kb
    # event rate over the whole run, per 0.5 s
    tr = (f["mono_ns"] - click) / 1e9
    b = np.floor(tr / 0.5).astype(int)
    rate = np.bincount(b[b >= 0], weights=f["events"][b >= 0]) / 0.5
    sync = run.get("sync", {})
    info = {
        "group": gdir.name,
        "duration_s": evrun["duration_s"],
        "events": evrun["events"],
        "event_bytes": evrun["payload_bytes"],
        "buffers": evrun["buffers_received"],
        "dropped": evrun["buffers_dropped_by_driver"] + evrun["buffers_dropped_queue_full"],
        "format": evrun["format"],
        "erc": evrun.get("erc_requested"),
        "rgb_images": rgbrun.get("frames_saved"),
        "rgb_dropped": rgbrun.get("frames_dropped_queue_full"),
        "rgb_size": rgbrun.get("size"),
        "paired": sync.get("paired"),
        "rows": sync.get("rows"),
        "median_gap_ms": sync.get("median_gap_ms"),
        "sensor_fit_median_ms": round(fit_ms, 3),
        "rate_per_s": [int(r) for r in rate],
        "rate_bin_s": 0.5,
    }
    frames, used = [], {}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=OUT.parent, prefix=".results-") as temp:
        staged = Path(temp)
        (staged / "evt").mkdir()
        (staged / "rgb").mkdir()
        for k in range(n):
            mono = start + k * 1_000_000_000 // FPS
            s = (m > mono - 33_000_000) & (m <= mono)
            thumb = f"evt/evt_{k:03d}.png"
            event_image(x[s], y[s], p[s]).save(staged / thumb, optimize=True)
            i, name = rgb_at(mono)
            if i not in used:
                used[i] = f"rgb/rgb_{len(used):03d}.jpg"
                with Image.open(gdir / f"rgb-{gdir.name}" / name) as image:
                    image.save(staged / used[i], quality=88)
            frames.append({"evt": thumb, "rgb": used[i], "rgb_file": name, "t_s": round((mono - click) / 1e9, 3),
                           "events": int(s.sum()), "rgb_age_ms": round((mono - rgb_mono[i]) / 1e6, 1)})
        info["excerpt"] = {"from_s": a.t0, "seconds": a.seconds, "fps": FPS, "frames": frames}
        (staged / "results.json").write_text(json.dumps(info, indent=1))
        stale = []
        for child, ext in (("evt", "png"), ("rgb", "jpg")):
            dest = OUT / child
            dest.mkdir(parents=True, exist_ok=True)
            images = list((staged / child).iterdir())
            names = {image.name for image in images}
            stale.extend(image for image in dest.glob(f"{child}_*.{ext}")
                         if image.is_file() and re.fullmatch(rf"{child}_\d{{3,}}\.{ext}", image.name)
                         and image.name not in names)
            for image in images:
                image.replace(dest / image.name)
        (staged / "results.json").replace(OUT / "results.json")
        for image in stale:
            image.unlink()
    print("wrote", OUT, n, "event frames,", len(used), "RGB images; fit %.2f ms" % fit_ms)


if __name__ == "__main__":
    main()
