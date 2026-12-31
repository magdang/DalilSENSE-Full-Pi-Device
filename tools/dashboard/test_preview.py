#!/usr/bin/env python3
"""Tests of the recordings' previews: python3 test_preview.py (a second, no hardware needed)."""
import io
import json
import os
import re
import struct
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from PIL import Image

STATE = tempfile.TemporaryDirectory()
os.environ.update(DALIL_DATA=STATE.name + "/data", DALIL_SETTINGS=STATE.name + "/settings.json")
sys.path.insert(0, str(Path(__file__).resolve().parent))
import dashboard   # noqa: E402
import preview     # noqa: E402

LOOK = {"evt_rotate": 0, "evt_mirror": False, "thermal_rotate": 0}
T0 = 5_000_000_000_000
DATA = Path(STATE.name) / "data"


def recording(name, seconds=30, sensors=("rgb", "evt", "thermal", "imu"), ports="210"):
    """RGB turns from black to red, the event camera sees a column move right, one thermal pixel is warm."""
    g = DATA / name
    d = {s: g / ("%s-%s" % (s, name)) for s in sensors}
    for path in d.values():
        path.mkdir(parents=True)
    if "rgb" in d:
        rows = ["idx,mono_ns,wall_ms,file"]
        for i in range(seconds * 4):
            Image.new("RGB", (640, 480), (i * 255 // (seconds * 4), 0, 0)).save(d["rgb"] / ("%d.jpg" % i))
            rows.append("%d,%d,0,%d.jpg" % (i, T0 + i * 250_000_000, i))
        (d["rgb"] / "frames.csv").write_text("\n".join(rows) + "\n")
    if "evt" in d:
        rows, raw = ["seq,mono_ns,wall_ms,offset,length,events,first_sensor_us,last_sensor_us"], b"% end\n"
        for i in range(seconds * 50):
            data = struct.pack("<641H", 0x8000, *(w for y in range(320) for w in (y, 0x2800 | i * 320 // (seconds * 50))))
            rows.append("%d,%d,0,%d,%d,320,0,0" % (i, T0 + i * 20_000_000, len(raw), len(data)))
            raw += data
        (d["evt"] / "events.raw").write_bytes(raw)
        (d["evt"] / "frames.csv").write_text("\n".join(rows) + "\n")
    if "thermal" in d:
        rows = ["idx,port,mono_ns,wall_ms,min_c,max_c,avg_c,sensor_c,file"]
        for port in ports:
            temps = [20.0] * 768
            temps[int(port)] = 35.0
            (d["thermal"] / (port + ".json")).write_text(json.dumps({"data": temps}))
            rows += ["%d,%s,%d,0,20,35,20,30,%s.json" % (i, port, T0 + i * 250_000_000, port) for i in range(seconds * 4)]
        (d["thermal"] / "frames.csv").write_text("\n".join(rows) + "\n")
    if "imu" in d:
        (d["imu"] / "gyro.csv").write_text("mono_ns,wall_ms,x,y,z\n" + "".join(
            "%d,0,%d,0,0\n" % (T0 + i * 10_000_000, 90 if i == seconds * 50 else 1) for i in range(seconds * 100)))
    (g / "run.json").write_text(json.dumps({"thermal": {"mux_ports_left_to_right": [int(p) for p in ports]}}))
    return g


class Pictures(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.g = recording("g1")
        cls.rec = preview.Recording(cls.g, LOOK)

    def test_description(self):
        d = self.rec.describe()
        self.assertEqual((d["count"], list(d["sensors"]), d["sensors"]["rgb"]), (60, ["rgb", "evt", "thermal"], (320, 240)))
        self.assertAlmostEqual(d["step"], 0.5, 1)
        self.assertEqual((d["overview"][0], d["overview"][-1], len(d["overview"])), (0, 59, preview.SHEET))
        self.assertAlmostEqual(d["movement"].index(max(d["movement"])), 30, delta=1)
        json.dumps(d)

    def test_pictures_belong_to_their_moment(self):
        for slot in (0, 30, 59):
            self.assertAlmostEqual(self.rec.rgb_tile(slot).getpixel((160, 120))[0], slot / 59 * 253, delta=6)
            columns = np.nonzero((np.asarray(self.rec.evt_tile(slot, 320).convert("L")) > 200).any(0))[0]
            self.assertTrue(len(columns) and abs(columns.mean() - slot / 59 * 319) < 4, (slot, columns))

    def test_thermal_order_is_the_one_worn(self):
        self.assertEqual(self.rec.ports, ["2", "1", "0"])

    def test_sheets_hold_every_picture_once(self):
        slots = [s for k in range(3) for s in self.rec.slots(str(k))]
        self.assertEqual(slots, list(range(60)))
        with Image.open(io.BytesIO(self.rec.sheet("rgb", "2"))) as im:
            self.assertEqual(im.size, (320 * preview.COLS, 240 * 2))
            self.assertAlmostEqual(im.getpixel((5 * 320 + 160, 360))[0], 59 / 59 * 253, delta=8)
        for bad in (("rgb", "3"), ("sound", "0")):
            self.assertRaises(preview.NoPreview, self.rec.sheet, *bad)

    def test_turned_views(self):
        rec = preview.Recording(self.g, {"evt_rotate": 90, "evt_mirror": True, "thermal_rotate": 90})
        self.assertEqual(rec.size("thermal"), rec.thermal_tile(3).size)
        self.assertNotEqual(rec.size("thermal"), self.rec.size("thermal"))

    def test_long_recording_stays_small(self):
        rows = [(T0 + i * 10**9, "x") for i in range(3600)]
        with patch.object(preview, "table", return_value=rows):
            rec = preview.Recording.__new__(preview.Recording)
            with patch.object(preview.pisync, "sensor_dir", side_effect=lambda g, s: g if s == "rgb" else None):
                rec.__init__(self.g, LOOK)
        self.assertEqual(rec.count, preview.MAX_SLOTS)

    def test_power_cut_and_missing_cameras(self):
        g = recording("g2", 5)
        rgb = g / "rgb-g2"
        (rgb / "19.jpg").write_bytes((rgb / "0.jpg").read_bytes()[:300])
        (rgb / "frames.csv").write_text((rgb / "frames.csv").read_text() + "20,50000")
        os.truncate(g / "evt-g2/events.raw", 5000)
        (g / "run.json").write_text("{")
        rec = preview.Recording(g, LOOK)
        for sensor in rec.sensors():
            self.assertTrue(rec.sheet(sensor, "all").startswith(b"\xff\xd8"))
        for sensors in (("thermal",), ("evt",)):
            g = recording("g3" + str(len(sensors[0])), 2, sensors)
            self.assertEqual(preview.Recording(g, LOOK).sensors(), list(sensors))
            self.assertTrue(preview.cover(g, LOOK).startswith(b"\xff\xd8"))
        (DATA / "g9").mkdir()
        self.assertRaises(preview.NoPreview, preview.cover, DATA / "g9", LOOK)

    def test_vectors_of_events(self):
        words = [7, 0x3000 | 0x800 | 100, 0x4000 | 0b101, 0x5000 | 1, 0x2000 | 9]      # row 7: 100, 102, 112 up; 9 down
        x, y, on = preview.decode_events(struct.pack("<5H", *words), "EVT3")
        self.assertEqual((x.tolist(), set(y.tolist()), on.tolist()), ([100, 102, 112, 9], {7}, [1, 1, 1, 0]))
        x, y, on = preview.decode_events(struct.pack("<I", 1 << 28 | 30 << 11 | 40), "EVT2")
        self.assertEqual((x[0], y[0], on[0]), (30, 40, 1))
        x, y, on = preview.decode_events(struct.pack("<Q", 32 << 43 | 40 << 32 | 0b11), "EVT21")
        self.assertEqual((x.tolist(), y.tolist(), on.tolist()), ([32, 33], [40, 40], [0, 0]))


class Dashboard(unittest.TestCase):
    def test_none_while_recording(self):
        recording("g5", 2)
        with patch.object(dashboard.REC, "mode", "recording"):
            self.assertRaises(BlockingIOError, dashboard.preview_of, "g5", "rgb-all")
        first = dashboard.preview_of("g5", "rgb-all")
        with patch.object(dashboard.REC, "mode", "recording"):
            self.assertIs(dashboard.preview_of("g5", "rgb-all"), first)                    # already made: still shown

    def test_nothing_is_added_to_the_recording(self):
        g = recording("g6", 2)
        before = sorted(p.name for p in g.rglob("*"))
        for what in ("info", "cover", "evt-all"):
            dashboard.preview_of("g6", what)
        self.assertEqual(sorted(p.name for p in g.rglob("*")), before)

    def test_cache_is_bounded(self):
        cache = preview.Cache(100)
        for k in range(9):
            cache.put(k, b"x" * 30)
        self.assertEqual((cache.size, cache.get(0), len(cache.get(8))), (90, None, 30))

    def test_page_functions_have_names_of_their_own(self):
        names = re.findall(r"^(?:async )?function (\w+)", dashboard.PAGE, re.M)
        self.assertEqual(sorted(names), sorted(set(names)))


if __name__ == "__main__":
    unittest.main()
