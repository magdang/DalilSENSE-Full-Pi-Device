#!/usr/bin/env python3
"""Tests of pisync.py (sync.csv): python3 test_pisync.py. Needs no hardware, takes a second."""
import csv
import tempfile
import unittest
from pathlib import Path

import pisync

OLD_COLUMNS = ["anchor_index", "anchor_stream", "anchor_ts_ms", "anchor_files", "evt_ts_ms", "evt_gap_ms", "evt_files",
               "anchor_mono_ns", "evt_mono_ns", "evt_seq", "evt_offset", "evt_length", "evt_first_sensor_us", "evt_last_sensor_us"]
T0 = 1_800_000_000_000


class Sync(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.g = Path(self.tmp.name) / "g20261228T120000"
        for sensor in ("rgb", "evt"):
            (self.g / ("%s-%s" % (sensor, self.g.name))).mkdir(parents=True)
        for i in range(5):
            (self.g / ("rgb-" + self.g.name) / ("rgb_capture_0_%d_%d.jpg" % (i, T0 + 250 * i))).touch()
        (self.g / ("evt-" + self.g.name) / "frames.csv").write_text(
            "seq,mono_ns,wall_ms,offset,length,events,first_sensor_us,last_sensor_us\n"
            + "".join("%d,%d,%d,0,10,5,1,2\n" % (i, i, T0 + 4 * i) for i in range(300)))

    def tearDown(self):
        self.tmp.cleanup()

    def thermal(self, port, times, kind="data", ext="json"):
        d = self.g / ("thermal-" + self.g.name)
        d.mkdir(exist_ok=True)
        for i, ms in enumerate(times):
            (d / ("%s_capture_%d_%d_%d.%s" % (kind, port, i, ms, ext))).touch()

    def rows(self):
        self.info = pisync.write_sync(self.g)
        with open(self.g / ("sync-" + self.g.name) / "sync.csv", newline="") as f:
            r = csv.DictReader(f)
            rows = list(r)
            self.columns = r.fieldnames
        return rows

    def test_without_thermal_nothing_changes(self):
        rows = self.rows()
        self.assertEqual(self.columns, OLD_COLUMNS)
        self.assertEqual((len(rows), self.info["paired"]), (5, 5))
        self.assertNotIn("thermal", self.info)

    def test_nearest_image_after_the_jetsons_correction(self):
        # stamped 400 ms after the scene: the image stamped T0 + 640 shows T0 + 240, the moment of RGB image 1
        self.thermal(5, [T0 + 390, T0 + 640, T0 + 890])
        self.thermal(2, [T0 + 400 + 250 * i for i in range(5)])
        rows = self.rows()
        self.assertEqual(self.columns, OLD_COLUMNS + ["thermal.port%d_%s" % (p, c) for p in (2, 5) for c in ("ts_ms", "gap_ms", "files")])
        self.assertEqual([rows[1]["thermal.port5_" + c] for c in ("ts_ms", "gap_ms", "files")],
                         [str(T0 + 240), "10", "data_capture_5_1_%d.json" % (T0 + 640)])
        self.assertEqual([r["thermal.port2_gap_ms"] for r in rows], ["0"] * 5)
        self.assertEqual(self.info["thermal"], {"port2": {"images": 5, "paired": 5}, "port5": {"images": 3, "paired": 3}})   # the image at 750 ms is 260 ms away

    def test_too_far_apart(self):
        self.thermal(4, [T0 + 400])                          # shows T0; RGB image 2 (T0 + 500) is too far
        rows = self.rows()
        self.assertEqual([r["thermal.port4_ts_ms"] for r in rows], [str(T0), str(T0), "-1", "-1", "-1"])
        self.assertEqual([rows[2]["thermal.port4_" + c] for c in ("ts_ms", "gap_ms", "files")], ["-1", "-1", ""])

    def test_colour_images(self):
        self.thermal(2, [T0 + 400], "color", "tif")
        self.assertEqual(self.rows()[0]["thermal.port2_files"], "color_capture_2_0_%d.tif" % (T0 + 400))

    def test_other_files_are_ignored(self):
        self.thermal(2, [T0 + 400])
        for name in ("frames.csv", "run.json", "data_capture_2_9_%d.json.tmp" % T0, "notes.txt"):
            (self.g / ("thermal-" + self.g.name) / name).touch()
        self.rows()
        self.assertEqual(self.info["thermal"]["port2"]["images"], 1)

    def test_empty_thermal_folder(self):
        (self.g / ("thermal-" + self.g.name)).mkdir()
        self.rows()
        self.assertEqual(self.columns, OLD_COLUMNS)


if __name__ == "__main__":
    unittest.main()
