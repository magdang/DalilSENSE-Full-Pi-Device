#!/usr/bin/env python3
"""Tests of pisync.py (sync.csv): python3 test_pisync.py. Needs no hardware, takes a second."""
import csv
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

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
        self.evt = self.g / ("evt-" + self.g.name)
        (self.evt / "events.raw").write_bytes(bytes(10))
        (self.evt / "frames.csv").write_text(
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

    def test_missing_raw_disables_event_pairing(self):
        (self.evt / "events.raw").unlink()
        self.assertEqual([r["evt_files"] for r in self.rows()], [""] * 5)
        self.assertEqual(self.info["evt_buffers"], 0)

    def test_failed_publish_preserves_previous_sync(self):
        self.rows()
        out = self.g / self.info["file"]
        previous = out.read_bytes()
        (self.evt / "events.raw").unlink()
        with patch.object(Path, "replace", side_effect=OSError("publish failed")):
            with self.assertRaisesRegex(OSError, "publish failed"):
                pisync.write_sync(self.g)
        self.assertEqual(out.read_bytes(), previous)
        self.assertEqual(list(out.parent.iterdir()), [out])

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

    def test_clock_step_prefers_monotonic_and_preserves_legacy_wall_pairing(self):
        # The wall clock jumped forward 500 ms between the RGB anchor and its nearest samples.
        rgb_index = self.g / ("rgb-" + self.g.name) / "frames.csv"
        rgb_index.write_text("file,mono_ns\nrgb_capture_0_0_%d.jpg,1000000000\n" % T0)
        evt_index = self.evt / "frames.csv"
        evt_index.write_text("seq,mono_ns,wall_ms,offset,length\n1,700000000,%d,0,5\n2,1005000000,%d,5,5\n"
                             % (T0, T0 + 500))
        self.thermal(2, [T0 + 400, T0 + 900])
        thermal = self.g / ("thermal-" + self.g.name)
        wall_file = "data_capture_2_0_%d.json" % (T0 + 400)
        mono_file = "data_capture_2_1_%d.json" % (T0 + 900)
        (thermal / "frames.csv").write_text("file,mono_ns\n%s,1100000000\n%s,1405000000\n" % (wall_file, mono_file))
        cols = ("evt_seq", "evt_gap_ms", "thermal.port2_files", "thermal.port2_gap_ms")

        row = self.rows()[0]
        self.assertEqual([row[c] for c in cols], ["2", "5", mono_file, "5"])
        rgb_index.unlink()  # Legacy RGB files have only the timestamp in the filename.
        row = self.rows()[0]
        self.assertEqual([row[c] for c in cols], ["1", "0", wall_file, "0"])

    def test_backward_wall_step_and_invalid_buffers(self):
        (self.evt / "frames.csv").write_text(
            "seq,wall_ms,offset,length\n"
            f"1,{T0 + 10},0,2\n"
            f"2,{T0 + 249},2,2\n"
            f"3,{T0 - 10},4,2\n"
            f"4,{T0},6,0\n"
            f"5,{T0},9,2\n"
            f"6,{T0},-1,2\n"
            f"7,{T0},bad,2\n"
            f"8,{T0 + 500},8,2\n"
        )
        rows = self.rows()
        self.assertEqual(self.info["evt_buffers"], 4)
        self.assertEqual([r["evt_seq"] for r in rows], ["3", "2", "8", "8", ""])
        self.assertEqual([r["evt_gap_ms"] for r in rows], ["10", "1", "0", "250", "-1"])

    def test_only_valid_monotonic_buffers_disable_wall_fallback(self):
        rgb = self.g / ("rgb-" + self.g.name)
        (rgb / "frames.csv").write_text(f"file,mono_ns\nrgb_capture_0_0_{T0}.jpg,1000000000\n")
        index = self.evt / "frames.csv"
        index.write_text(
            "seq,mono_ns,wall_ms,offset,length\n"
            f"1,,{T0},0,5\n"
            f"2,1000000000,{T0},5,0\n"
        )
        self.assertEqual(self.rows()[0]["evt_seq"], "1")
        with index.open("a") as f:
            f.write(f"3,2000000000,{T0 + 250},5,5\n")
        rows = self.rows()
        self.assertEqual([r["evt_seq"] for r in rows[:2]], ["", "3"])
        self.assertEqual(self.info["matching_clocks"]["evt"], {"monotonic": 0, "wall": 2})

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
