#!/usr/bin/env python3
"""Pair the RGB images of one recording with the event and thermal cameras' data: sync.csv, as on the Jetson.

    python3 pisync.py ~/data/g20261212T143000            # writes sync-<group>/sync.csv in that folder

Same logic and file format as the Jetson dashboard (wearable/server/sync.py): one row per anchor
sample, and for every other stream its nearest sample in time, the gap in ms, and the file.
A pair further apart than --max-gap-ms (250) is written as ts = -1, gap = -1, file = ''.

On this device the streams are
  rgb   one sample per saved image; uses mono_ns from frames.csv when present
  evt   one sample per event-camera buffer (a line of evtget's frames.csv, about every 4 ms);
         time = that buffer's mono_ns when present; file = events.raw
  thermal.port<p>   one stream per mux port. New sessions use each camera's read timestamp; the delay
         from exposure has not been calibrated on the Pi. Legacy end-of-round recordings retain
         the 400 ms correction borrowed from the Jetson (2026-11-19).
For legacy recordings without monotonic timestamps, match on wall-clock milliseconds.
The anchor is always `rgb`: every image gets the event buffer nearest to it. (The Jetson picks the
slowest stream; here that is the RGB camera too, except when the scene is so still that the event
camera sends almost nothing, and the images are what the analysis is built around.)

Columns: the Jetson's (anchor_index, anchor_stream, anchor_ts_ms, anchor_files, evt_ts_ms,
evt_gap_ms, evt_files) followed by what the event converter needs to cut events.raw at that image:
anchor_mono_ns, evt_mono_ns, evt_seq, evt_offset, evt_length, evt_first_sensor_us, evt_last_sensor_us.
Then, only if there are thermal images, the Jetson's three columns per thermal camera:
thermal.port<p>_ts_ms, thermal.port<p>_gap_ms, thermal.port<p>_files.
"""
import argparse
import bisect
import csv
import json
import re
import stat
import tempfile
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


def frame_clocks(d):
    mono = {}
    try:
        with open(d / "frames.csv", newline="") as f:
            for row in csv.DictReader(f):
                mono[row.get("file", "")] = row.get("mono_ns") or ""
    except OSError:
        pass
    return mono


def rgb_samples(d):
    """[(wall_ms, file name, mono_ns or '')] sorted by time."""
    mono = frame_clocks(d)
    out = []
    for p in d.iterdir():
        m = RGB_RE.match(p.name)
        if m and p.is_file():
            out.append((int(m.group(3)), p.name, mono.get(p.name, "")))
    return sorted(out)


def evt_samples(d):
    """Stream event buffers whose payload fits in events.raw."""
    if d is None:
        return
    try:
        raw = (d / "events.raw").stat()
        if not stat.S_ISREG(raw.st_mode):
            return
        index = (d / "frames.csv").open(newline="")
    except FileNotFoundError:
        return
    with index:
        for row in csv.DictReader(index):
            try:
                wall, offset, length = (int(row[key]) for key in ("wall_ms", "offset", "length"))
            except (KeyError, TypeError, ValueError):
                continue
            if offset >= 0 and length > 0 and offset + length <= raw.st_size:
                yield wall, row


def thermal_samples(d, delay_ms):
    """{mux port: [(corrected wall ms, file name, mono_ns)]}, each list sorted by time."""
    out = {}
    mono = frame_clocks(d)
    for p in d.iterdir():
        m = THERMAL_RE.match(p.name)
        if m and p.is_file():
            out.setdefault(int(m.group(1)), []).append((int(m.group(2)) - delay_ms, p.name, mono.get(p.name, "")))
    return {port: sorted(out[port]) for port in sorted(out)}


def nearest(times, t):
    """(index, gap) of the value in the sorted list `times` closest to t; (-1, -1) if empty."""
    if not times:
        return -1, -1
    i = bisect.bisect_left(times, t)
    best = min((j for j in (i - 1, i) if 0 <= j < len(times)), key=lambda j: abs(times[j] - t))
    return best, abs(times[best] - t)


def monotonic_ns(value):
    try:
        stamp = int(value)
    except (TypeError, ValueError):
        return None
    return stamp if stamp > 0 else None


class EventSweep:
    """Merge sorted RGB queries with each nondecreasing run of event timestamps."""

    def __init__(self, queries, limit):
        self.queries = sorted(queries)
        self.limit = limit
        self.best = {}
        self.cursor = 0
        self.previous = None

    def add(self, stamp, sample):
        current = (stamp, sample)
        previous = self.previous
        if previous is None or stamp < previous[0]:
            self.finish()
            self.cursor = bisect.bisect_left(self.queries, (stamp - self.limit,))
            previous = current
        elif stamp == previous[0]:
            return
        self.consume(stamp, previous, current)
        self.previous = current

    def consume(self, end, left, right):
        while self.cursor < len(self.queries):
            query, index = self.queries[self.cursor]
            if query > end:
                break
            self.cursor += 1
            stamp, sample = left if query - left[0] <= right[0] - query else right
            gap = abs(stamp - query)
            if gap <= self.limit:
                best = self.best.get(index)
                if best is None or (gap, stamp) < best[:2]:
                    self.best[index] = (gap, stamp, sample)

    def finish(self):
        # A run's last buffer can also match queries after its last timestamp.
        if self.previous is not None:
            self.consume(self.previous[0] + self.limit, self.previous, self.previous)


def event_matches(d, rgb, max_gap_ms):
    mono_queries = [(stamp, i) for i, (_, _, value) in enumerate(rgb)
                    if (stamp := monotonic_ns(value)) is not None]
    mono = EventSweep(mono_queries, max_gap_ms * 1_000_000)
    wall = EventSweep(((ts, i) for i, (ts, _, _) in enumerate(rgb)), max_gap_ms)
    needs_wall = len(mono_queries) < len(rgb)
    has_mono = False
    count = 0
    for sample in evt_samples(d):
        count += 1
        if mono_queries:
            stamp = monotonic_ns(sample[1].get("mono_ns"))
            if stamp is not None:
                has_mono = True
                mono.add(stamp, sample)
        if needs_wall or (rgb and not has_mono):
            wall.add(sample[0], sample)
    mono.finish()
    wall.finish()
    return count, has_mono, mono.best, wall.best


class TimeIndex:
    """Index the same samples on both clocks. Use wall time only when a monotonic comparison is unavailable."""

    def __init__(self, samples, mono_value, delay_ms=0):
        self.samples = samples
        self.wall = [sample[0] for sample in samples]
        mono = [(monotonic_ns(mono_value(sample)), i) for i, sample in enumerate(samples)]
        ordered = sorted((stamp - delay_ms * 1_000_000, i) for stamp, i in mono if stamp is not None)
        self.stamps = [stamp for stamp, _ in ordered]
        self.indices = [i for _, i in ordered]
        self.matches = {"monotonic": 0, "wall": 0}

    def match(self, wall, mono, max_gap_ms):
        if mono is not None and self.stamps:
            i, gap = nearest(self.stamps, mono)
            if gap > max_gap_ms * 1_000_000:
                return None, -1
            self.matches["monotonic"] += 1
            return self.samples[self.indices[i]], round(gap / 1_000_000)
        i, gap = nearest(self.wall, wall)
        if i < 0 or gap > max_gap_ms:
            return None, -1
        self.matches["wall"] += 1
        return self.samples[i], gap


def write_sync(gdir, max_gap_ms=250):
    """Write <gdir>/sync-<group>/sync.csv. Returns a summary dict (also when nothing was written)."""
    gdir = Path(gdir)
    rgb_d, evt_d, thermal_d = (sensor_dir(gdir, sensor) for sensor in ("rgb", "evt", "thermal"))
    rgb = rgb_samples(rgb_d) if rgb_d else []
    evt_count, has_evt_mono, evt_mono, evt_wall = event_matches(evt_d, rgb, max_gap_ms)
    try:
        thermal_run = json.loads((thermal_d / "run.json").read_text()) if thermal_d else {}
    except (OSError, ValueError):
        thermal_run = {}
    per_camera = isinstance(thermal_run, dict) and thermal_run.get("timestamp_basis") == "per_camera_after_read"
    delay_ms = 0 if per_camera else THERMAL_DELAY_MS
    thermal = thermal_samples(thermal_d, delay_ms) if thermal_d else {}
    info = {"anchor": "rgb", "max_gap_ms": max_gap_ms, "rgb_images": len(rgb), "evt_buffers": evt_count}
    if thermal:
        info["thermal"] = {"port%d" % port: {"images": len(found), "paired": 0} for port, found in thermal.items()}
        info["thermal_clock"] = {"offset_ms": delay_ms, "basis": "uncalibrated read time" if per_camera else "legacy round time"}
    if not rgb:
        return dict(info, written=False, note="no RGB images in this recording")
    event_clocks = {"monotonic": 0, "wall": 0}
    thermal_indexes = {port: TimeIndex(found, lambda sample: sample[2], delay_ms)
                       for port, found in thermal.items()}

    def thermal_cells(ts, mono):
        """The thermal columns of one RGB image: per camera time, gap and file of its nearest image."""
        cells = []
        for port, index in thermal_indexes.items():
            found, gap = index.match(ts, mono, max_gap_ms)
            if found is None:
                cells += [-1, -1, ""]
            else:
                cells += [found[0], gap, found[1]]
                info["thermal"]["port%d" % port]["paired"] += 1
        return cells

    out = gdir / ("sync-%s" % gdir.name) / "sync.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    paired, gaps = 0, []
    with tempfile.TemporaryDirectory(prefix=".sync-", dir=out.parent) as staging:
        temporary = Path(staging) / out.name
        with temporary.open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["anchor_index", "anchor_stream", "anchor_ts_ms", "anchor_files",
                        "evt_ts_ms", "evt_gap_ms", "evt_files"] + EXTRA
                       + ["thermal.port%d_%s" % (port, c) for port in thermal for c in ("ts_ms", "gap_ms", "files")])
            for idx, (ts, name, mono) in enumerate(rgb):
                mono_stamp = monotonic_ns(mono)
                use_mono = mono_stamp is not None and has_evt_mono
                match = (evt_mono if use_mono else evt_wall).get(idx)
                cells = thermal_cells(ts, mono_stamp)
                if match is None:
                    w.writerow([idx, "rgb", ts, name, -1, -1, "", mono, "", "", "", "", "", ""] + cells)
                    continue
                gap, _, (event_ts, row) = match
                if use_mono:
                    gap = round(gap / 1_000_000)
                event_clocks["monotonic" if use_mono else "wall"] += 1
                paired += 1
                gaps.append(gap)
                w.writerow([idx, "rgb", ts, name, event_ts, gap, "events.raw", mono, row.get("mono_ns", ""),
                            row.get("seq", ""), row.get("offset", ""), row.get("length", ""),
                            row.get("first_sensor_us", ""), row.get("last_sensor_us", "")] + cells)
        temporary.replace(out)
    info["matching_clocks"] = {"evt": event_clocks,
                               **{"thermal.port%d" % port: index.matches for port, index in thermal_indexes.items()}}
    gaps.sort()
    return dict(info, written=True, file=str(out.relative_to(gdir)), rows=len(rgb), paired=paired,
                median_gap_ms=gaps[len(gaps) // 2] if gaps else None, max_gap_seen_ms=gaps[-1] if gaps else None)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Align saved camera streams to the RGB images.")
    parser.add_argument("group", type=Path)
    parser.add_argument("--max-gap-ms", type=int, default=250)
    args = parser.parse_args()
    if args.max_gap_ms < 0:
        parser.error("--max-gap-ms must be non-negative")
    print(json.dumps(write_sync(args.group, args.max_gap_ms), indent=2))
