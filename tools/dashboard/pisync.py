#!/usr/bin/env python3
"""Pair the RGB images of one recording with the event and thermal cameras' data: sync.csv, as on the Jetson.

    python3 pisync.py ~/data/g20261212T143000            # writes sync-<group>/sync.csv in that folder

Same logic and file format as the Jetson dashboard (wearable/server/sync.py): one row per anchor
sample, and for every other stream its nearest sample in time, the gap in ms, and the file.
A pair further apart than --max-gap-ms (250) is written as ts = -1, gap = -1, file = ''.

On this device the streams are
  rgb   one sample per saved image; time = the <unix-ms> in the file name
  evt   one sample per event-camera buffer (a line of evtget's frames.csv, about every 4 ms);
        time = that buffer's wall_ms; file = events.raw
  thermal.port<p>   one stream per thermal camera (p = its mux port), one sample per saved image; time =
        the <unix-ms> in the file name minus 400 ms: a thermal image shows the scene earlier than its
        stamp says (measured on the Jetson on 2026-11-19: 0.4 s for the image as a whole). File names
        keep the original stamp. Not measured again on the Pi, which reads the cameras the same way.
The anchor is always `rgb`: every image gets the event buffer nearest to it. (The Jetson picks the
slowest stream; here that is the RGB camera too, except when the scene is so still that the event
camera sends almost nothing, and the images are what the analysis is built around.)

Columns: the Jetson's (anchor_index, anchor_stream, anchor_ts_ms, anchor_files, evt_ts_ms,
evt_gap_ms, evt_files) followed by what the event converter needs to cut events.raw at that image:
anchor_mono_ns, evt_mono_ns, evt_seq, evt_offset, evt_length, evt_first_sensor_us, evt_last_sensor_us.
Then, only if there are thermal images, the Jetson's three columns per thermal camera:
thermal.port<p>_ts_ms, thermal.port<p>_gap_ms, thermal.port<p>_files.
"""
import bisect
import csv
import json
import re
import sys
from pathlib import Path

RGB_RE = re.compile(r"^rgb_capture_(\d+)_(\d+)_(\d+)\.(?:jpg|png)$")
THERMAL_RE = re.compile(r"^(?:data_capture|color_capture)_(\d+)_\d+_(\d+)\.(?:json|tif)$")
THERMAL_DELAY_MS = 400           # keep equal to THERMAL_DELAY_MS in the Jetson's server/sync.py
EXTRA = ["anchor_mono_ns", "evt_mono_ns", "evt_seq", "evt_offset", "evt_length", "evt_first_sensor_us",
         "evt_last_sensor_us"]


def sensor_dir(gdir, sensor):
    """<group>/<sensor>-<group>/ (as on the Jetson), or <group>/<sensor>/ in older recordings."""
    for d in (gdir / ("%s-%s" % (sensor, gdir.name)), gdir / sensor):
        if d.is_dir():
            return d
    return None


def rgb_samples(d):
    """[(ts_ms, file name, mono_ns or '')] sorted by time."""
    mono = {}
    try:
        with open(d / "frames.csv", newline="") as f:
            for row in csv.DictReader(f):
                mono[row.get("file", "")] = row.get("mono_ns", "")
    except OSError:
        pass
    out = []
    for p in d.iterdir():
        m = RGB_RE.match(p.name)
        if m:
            out.append((int(m.group(3)), p.name, mono.get(p.name, "")))
    return sorted(out)


def evt_samples(d):
    """[(wall_ms, row)] per event buffer, sorted by time."""
    out = []
    try:
        with open(d / "frames.csv", newline="") as f:
            for row in csv.DictReader(f):
                try:
                    out.append((int(row["wall_ms"]), row))
                except (KeyError, ValueError, TypeError):
                    continue
    except OSError:
        pass
    out.sort(key=lambda s: s[0])
    return out


def thermal_samples(d):
    """{mux port: [(time of the scene in ms, file name)]}, each list sorted by time."""
    out = {}
    for p in d.iterdir():
        m = THERMAL_RE.match(p.name)
        if m:
            out.setdefault(int(m.group(1)), []).append((int(m.group(2)) - THERMAL_DELAY_MS, p.name))
    return {port: sorted(out[port]) for port in sorted(out)}


def nearest(times, t):
    """(index, gap) of the value in the sorted list `times` closest to t; (-1, -1) if empty."""
    if not times:
        return -1, -1
    i = bisect.bisect_left(times, t)
    best = min((j for j in (i - 1, i) if 0 <= j < len(times)), key=lambda j: abs(times[j] - t))
    return best, abs(times[best] - t)


def write_sync(gdir, max_gap_ms=250):
    """Write <gdir>/sync-<group>/sync.csv. Returns a summary dict (also when nothing was written)."""
    gdir = Path(gdir)
    rgb_d, evt_d, thermal_d = (sensor_dir(gdir, sensor) for sensor in ("rgb", "evt", "thermal"))
    rgb = rgb_samples(rgb_d) if rgb_d else []
    evt = evt_samples(evt_d) if evt_d else []
    thermal = thermal_samples(thermal_d) if thermal_d else {}
    info = {"anchor": "rgb", "max_gap_ms": max_gap_ms, "rgb_images": len(rgb), "evt_buffers": len(evt)}
    if thermal:
        info["thermal"] = {"port%d" % port: {"images": len(found), "paired": 0} for port, found in thermal.items()}
    if not rgb:
        return dict(info, written=False, note="no RGB images in this recording")
    times = [t for t, _ in evt]
    thermal_times = {port: [t for t, _ in found] for port, found in thermal.items()}

    def thermal_cells(ts):
        """The thermal columns of one RGB image: per camera time, gap and file of its nearest image."""
        cells = []
        for port, found in thermal.items():
            i, gap = nearest(thermal_times[port], ts)
            if i < 0 or gap > max_gap_ms:
                cells += [-1, -1, ""]
            else:
                cells += [found[i][0], gap, found[i][1]]
                info["thermal"]["port%d" % port]["paired"] += 1
        return cells

    out = gdir / ("sync-%s" % gdir.name) / "sync.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    paired, gaps = 0, []
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["anchor_index", "anchor_stream", "anchor_ts_ms", "anchor_files",
                    "evt_ts_ms", "evt_gap_ms", "evt_files"] + EXTRA
                   + ["thermal.port%d_%s" % (port, c) for port in thermal for c in ("ts_ms", "gap_ms", "files")])
        for idx, (ts, name, mono) in enumerate(rgb):
            i, gap = nearest(times, ts)
            if i < 0 or gap > max_gap_ms:
                w.writerow([idx, "rgb", ts, name, -1, -1, "", mono, "", "", "", "", "", ""] + thermal_cells(ts))
                continue
            row = evt[i][1]
            paired += 1
            gaps.append(gap)
            w.writerow([idx, "rgb", ts, name, times[i], gap, "events.raw", mono, row.get("mono_ns", ""),
                        row.get("seq", ""), row.get("offset", ""), row.get("length", ""),
                        row.get("first_sensor_us", ""), row.get("last_sensor_us", "")] + thermal_cells(ts))
    gaps.sort()
    return dict(info, written=True, file=str(out.relative_to(gdir)), rows=len(rgb), paired=paired,
                median_gap_ms=gaps[len(gaps) // 2] if gaps else None, max_gap_seen_ms=gaps[-1] if gaps else None)


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    gap = 250
    if "--max-gap-ms" in sys.argv:
        gap = int(sys.argv[sys.argv.index("--max-gap-ms") + 1])
    print(json.dumps(write_sync(sys.argv[1], gap), indent=2))
