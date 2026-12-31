#!/usr/bin/env python3
"""Small pictures of a finished recording, to look through it on the dashboard without downloading it.

A recording is cut into at most MAX_SLOTS equal steps (never shorter than MIN_STEP seconds). For each step, the RGB image and
the thermal images nearest in time are shrunk and the events of the 33 ms before it are painted. SHEET of these go into
one JPEG ("sheet"), so the phone asks for a few files instead of hundreds. Sheet "all" has SHEET pictures spread over the
whole recording: it comes first, and the page can jump anywhere at once while the sheets with the steps in between load.

Nothing is written to the recording's folder: finished sheets stay in memory (Cache) and in the browser.
"""
import csv
import io
import json
import threading
from collections import OrderedDict

import numpy as np
from PIL import Image

import pisync

MAX_SLOTS, MIN_STEP, SHEET, COLS = 240, 0.5, 24, 6
EVENT_NS, EVENT_BYTES = 33_000_000, 4_000_000      # events shown per picture, as in the live view; most bytes read for it
GRAY = (225, 222, 214)
TILE = {"rgb": 320, "evt": 200, "thermal": 72}     # width of one picture (thermal: of one camera)


class NoPreview(Exception):
    """Nothing to show; the text is for the page."""


class Cache:
    """The newest results, up to `limit` bytes."""

    def __init__(self, limit=48_000_000):
        self.limit, self.size, self.items, self.lock = limit, 0, OrderedDict(), threading.Lock()

    def get(self, key):
        with self.lock:
            if key in self.items:
                self.items.move_to_end(key)
                return self.items[key]
        return None

    def put(self, key, data):
        with self.lock:
            self.size += len(data) - len(self.items.pop(key, b""))
            self.items[key] = data
            while self.size > self.limit and len(self.items) > 1:
                self.size -= len(self.items.popitem(last=False)[1])


def table(path, columns):
    """The rows of a recorder's CSV as tuples, first column mono_ns as a number, sorted by it. A cut-off last line is left out."""
    out = []
    try:
        with open(path, newline="") as f:
            rows = csv.reader(f)
            header = next(rows, [])
            at = [header.index(c) for c in columns]
            for row in rows:
                try:
                    out.append((int(row[at[0]]),) + tuple(row[i] for i in at[1:]))
                except (ValueError, IndexError):
                    pass
    except (OSError, ValueError, csv.Error):
        return []
    return sorted(out)


def decode_events(data, fmt):
    """x, y, polarity of the events in raw camera data (formats: evtget/evt_parse.c), as three arrays in order."""
    fmt = str(fmt).upper()
    if fmt == "EVT21":
        w = np.frombuffer(data[:len(data) // 8 * 8], "<u8")
        w = w[(w >> np.uint64(60)) <= 1]
        i, bit = np.nonzero((w[:, None] >> np.arange(32, dtype=np.uint64)) & np.uint64(1))
        return (((w >> np.uint64(43)) & np.uint64(0x7FF)).astype(int)[i] + bit,
                ((w >> np.uint64(32)) & np.uint64(0x7FF)).astype(int)[i], (w >> np.uint64(60)).astype(int)[i])
    if fmt == "EVT2":
        w = np.frombuffer(data[:len(data) // 4 * 4], "<u4").astype(np.int64)
        w = w[(w >> 28) <= 1]
        return (w >> 11) & 0x7FF, w & 0x7FF, w >> 28
    w = np.frombuffer(data[:len(data) // 2 * 2], "<u2").astype(np.int64)
    kind, n = w >> 12, len(w)
    if not n:
        return (np.zeros(0, int),) * 3
    place = np.arange(n)

    def last(of):                                   # for each word: the place of the newest word of this kind, or -1
        return np.maximum.accumulate(np.where(kind == of, place, -1))
    row, base = last(0), last(3)
    width = np.where(kind == 4, 12, np.where(kind == 5, 8, 0))
    before = np.cumsum(width) - width               # vector columns before this word; counted from its VECT_BASE_X
    vector = (width > 0) & (base >= 0)
    mask = np.where(vector, w & np.where(kind == 4, 0xFFF, 0xFF), np.where(kind == 2, 1, 0))
    mask[row < 0] = 0
    start = np.where(vector, (w[base] & 0x7FF) + before - before[base], w & 0x7FF)
    on = np.where(vector, w[base] >> 11 & 1, w >> 11 & 1)
    i, bit = np.nonzero((mask[:, None] >> np.arange(12)) & 1)
    return start[i] + bit, (w[row] & 0x7FF)[i], on[i]


def jet(values):
    """Temperatures as the live view's colors, from this picture's coldest (blue) to its warmest (red)."""
    low, high = float(values.min()), float(values.max())
    x = (values - low) / (high - low) if high > low else np.zeros_like(values)
    parts = [np.minimum(4 * x - a, b - 4 * x) for a, b in ((1.5, 4.5), (0.5, 3.5), (-0.5, 2.5))]
    return (np.clip(np.stack(parts, -1), 0, 1) * 255).astype(np.uint8)


class Recording:
    """What one recording has, and when. `look`: evt_rotate, evt_mirror, thermal_rotate as in the live view."""

    def __init__(self, gdir, look):
        self.dirs = {s: pisync.sensor_dir(gdir, s) for s in ("rgb", "evt", "thermal", "imu")}
        self.look, self.raw = look, None
        d = self.dirs
        self.rgb = table(d["rgb"] / "frames.csv", ("mono_ns", "file")) if d["rgb"] else []
        self.evt = table(d["evt"] / "frames.csv", ("mono_ns", "offset", "length")) if d["evt"] else []
        self.thermal = {}
        for mono, port, name in table(d["thermal"] / "frames.csv", ("mono_ns", "port", "file")) if d["thermal"] else []:
            self.thermal.setdefault(port, []).append((mono, name))
        run = self._json(gdir / "run.json")
        order = [str(p) for p in ((run.get("thermal") or {}).get("mux_ports_left_to_right") or [])]
        self.ports = sorted(self.thermal, key=lambda p: (order.index(p) if p in order else 99, p))
        self.format = self._json(d["evt"] / "run.json").get("format") or run.get("camera_format") or "EVT3" if d["evt"] else ""
        self.gyro = table(d["imu"] / "gyro.csv", ("mono_ns", "x", "y", "z")) if d["imu"] else []
        ends = [(r[0][0], r[-1][0]) for r in (self.rgb, self.evt, *self.thermal.values(), self.gyro) if r]
        if not ends:
            raise NoPreview("This recording has nothing to show.")
        self.start = min(a for a, _ in ends)
        self.seconds = (max(b for _, b in ends) - self.start) / 1e9
        self.count = min(MAX_SLOTS, int(self.seconds / MIN_STEP) + 1)
        self.step = self.seconds / max(1, self.count - 1)
        self.times = {}

    @staticmethod
    def _json(path):
        try:
            value = json.loads(path.read_text())
            return value if isinstance(value, dict) else {}
        except (OSError, ValueError):
            return {}

    def at(self, slot):
        return self.start + int(slot * self.step * 1e9)

    def nearest(self, key, rows, mono):
        """The row nearest to this time, or None in a gap."""
        if key not in self.times:
            self.times[key] = np.array([r[0] for r in rows], np.int64)
        t = self.times[key]
        i = int(np.searchsorted(t, mono))
        i = min((j for j in (i - 1, i) if 0 <= j < len(t)), key=lambda j: abs(int(t[j]) - mono), default=None)
        return rows[i] if i is not None and abs(int(t[i]) - mono) <= max(self.step, 1) * 1e9 else None

    # one picture each; None = nothing at that time
    def rgb_tile(self, slot, width=TILE["rgb"]):
        row = self.nearest("rgb", self.rgb, self.at(slot))
        if row is None:
            return None
        with Image.open(self.dirs["rgb"] / row[1]) as im:
            im.draft("RGB", (width, width))         # the JPEG reader itself skips most of the work
            im = im.convert("RGB")
        return im.resize((width, max(1, round(width * im.height / im.width))), Image.BILINEAR)

    def evt_tile(self, slot, width=TILE["evt"]):
        self.nearest("evt", self.evt, 0)
        mono, t = self.at(slot), self.times["evt"]
        if not t[0] - EVENT_NS <= mono <= t[-1] + EVENT_NS:
            return None
        a, b = np.searchsorted(t, (mono - EVENT_NS, mono), "right")
        img = np.full((320, 320), 128, np.uint8)
        rows = self.evt[max(0, a - 1):b]                # one more: the row address can carry over from it
        if rows:
            first = int(rows[0][1])
            length = min(EVENT_BYTES, int(rows[-1][1]) + int(rows[-1][2]) - first)
            with open(self.dirs["evt"] / "events.raw", "rb") as f:
                f.seek(first)
                x, y, on = decode_events(f.read(max(0, length)), self.format)
            ok = (x < 320) & (y < 320)
            img[y[ok], x[ok]] = np.where(on[ok] > 0, 255, 0)
        img = np.rot90(img, -(self.look["evt_rotate"] // 90) % 4)
        if self.look["evt_mirror"]:
            img = img[:, ::-1]
        return Image.fromarray(np.ascontiguousarray(img)).convert("RGB").resize((width, width), Image.BOX)

    def thermal_size(self):
        turned = self.look["thermal_rotate"] // 90 % 2
        w = TILE["thermal"]
        return w, w * 32 // 24 if turned else w * 24 // 32

    def thermal_tile(self, slot):
        w, h = self.thermal_size()
        out = Image.new("RGB", (len(self.ports) * (w + 4) - 4, h), "white")
        for k, port in enumerate(self.ports):
            row = self.nearest("thermal" + port, self.thermal[port], self.at(slot))
            tile = Image.new("RGB", (w, h), GRAY)
            if row is not None:
                try:
                    path = self.dirs["thermal"] / row[1]
                    if path.suffix == ".json":
                        px = jet(np.array(json.loads(path.read_text())["data"], float).reshape(24, 32))
                    else:
                        with Image.open(path) as im:
                            px = np.asarray(im.convert("RGB"))
                    px = np.ascontiguousarray(np.rot90(px, -(self.look["thermal_rotate"] // 90) % 4))
                    tile = Image.fromarray(px).resize((w, h), Image.BICUBIC)
                except (OSError, ValueError, KeyError, TypeError):
                    pass
            out.paste(tile, (k * (w + 4), 0))
        return out

    def tile(self, sensor, slot):
        """The picture, or a gray one if there is none or its file is damaged (after a power cut)."""
        try:
            im = {"rgb": self.rgb_tile, "evt": self.evt_tile, "thermal": self.thermal_tile}[sensor](slot)
        except (OSError, ValueError, IndexError, Image.DecompressionBombError, SyntaxError):
            im = None
        return im or Image.new("RGB", self.size(sensor), GRAY)

    def size(self, sensor):
        if sensor == "evt":
            return TILE["evt"], TILE["evt"]
        if sensor == "thermal":
            w, h = self.thermal_size()
            return len(self.ports) * (w + 4) - 4, h
        for _, name in self.rgb[:3]:
            try:
                with Image.open(self.dirs["rgb"] / name) as im:
                    return TILE["rgb"], max(1, round(TILE["rgb"] * im.height / im.width))
            except (OSError, SyntaxError):
                pass
        return TILE["rgb"], TILE["rgb"] * 3 // 4

    def sensors(self):
        return [s for s, there in (("rgb", self.rgb), ("evt", self.evt), ("thermal", self.ports)) if there]

    def slots(self, number):
        if number == "all":
            return overview(self.count)
        return list(range(int(number) * SHEET, min(self.count, (int(number) + 1) * SHEET)))

    def sheet(self, sensor, number):
        slots = self.slots(number)
        if sensor not in self.sensors() or not slots:
            raise NoPreview("no such picture")
        w, h = self.size(sensor)
        out = Image.new("RGB", (w * COLS, h * -(-len(slots) // COLS)), GRAY)
        for i, slot in enumerate(slots):
            im = self.tile(sensor, slot)
            out.paste(im if im.size == (w, h) else im.resize((w, h)), (i % COLS * w, i // COLS * h))
        return jpeg(out, 65 if sensor == "rgb" else 75)

    def movement(self):
        """How fast the device turned (degrees/s, strongest within each step); [] without an IMU."""
        if not self.gyro:
            return []
        out = [0.0] * self.count
        for mono, *xyz in self.gyro:
            slot = round((mono - self.start) / 1e9 / self.step) if self.step else 0
            if 0 <= slot < self.count:
                try:
                    out[slot] = max(out[slot], sum(float(v) ** 2 for v in xyz) ** .5)
                except ValueError:
                    pass
        return [round(v, 1) for v in out]

    def describe(self):
        return {"seconds": round(self.seconds, 2), "count": self.count, "step": self.step, "per_sheet": SHEET, "columns": COLS,
                "overview": overview(self.count), "sensors": {s: self.size(s) for s in self.sensors()}, "movement": self.movement()}


def overview(count):
    return sorted({round(i * (count - 1) / (SHEET - 1)) for i in range(SHEET)})


def jpeg(im, quality):
    out = io.BytesIO()
    im.save(out, "JPEG", quality=quality)
    return out.getvalue()


def cover(gdir, look):
    """One small picture for the list: the middle of the recording."""
    rec = Recording.__new__(Recording)
    d = pisync.sensor_dir(gdir, "rgb")
    rows = table(d / "frames.csv", ("mono_ns", "file")) if d else []
    if rows:                                        # only the short list of RGB images has to be read
        rec.dirs, rec.rgb, rec.start, rec.step, rec.times = {"rgb": d}, rows, rows[len(rows) // 2][0], 1, {}
        try:
            return jpeg(rec.rgb_tile(0, 192), 65)
        except (OSError, SyntaxError):
            pass
    rec = Recording(gdir, look)
    sensors = [s for s in rec.sensors() if s != "rgb"]
    if not sensors:
        raise NoPreview("no pictures")
    return jpeg(rec.tile(sensors[0], rec.count // 2), 70)
