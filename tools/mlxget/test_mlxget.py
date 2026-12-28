#!/usr/bin/env python3
"""Tests of mlxget_pi with simulated cameras: python3 test_mlxget.py (or `make test`). Works on the Mac and the Pi, no
hardware needed; the runs go side by side and take about 12 s. The Jetson's unchanged mux driver and Melexis code run
in them; only the wires, the mux and the cameras are simulated (sim/sim_i2c.c)."""
import csv
import json
import os
import re
import signal
import struct
import subprocess
import sys
import tempfile
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
SIM = HERE / "mlxget_sim"
SUBMODULE = HERE.parents[1] / "repos/wearable/services/mlxget"
NAME = re.compile(r"(data|color)_capture_(\d+)_(\d+)_(\d+)\.(json|tif)")
TMP = tempfile.TemporaryDirectory()


class Run:
    """One run of mlxget_sim: exit code, output, and what it left behind."""

    def __init__(self, name, args, env=None, stop_after=None, sig=signal.SIGINT):
        self.dir = Path(TMP.name) / name
        self.dir.mkdir()
        self.out, self.status_file, self.view = self.dir / "thermal", self.dir / "status.json", self.dir / "view.bin"
        cmd = [str(SIM)] + [a.replace("OUT", str(self.out)) for a in args] + ["--status", str(self.status_file), "--view", str(self.view)]
        t = time.monotonic()
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=dict(os.environ, **(env or {})))
        self.mid = {}
        if stop_after:
            time.sleep(stop_after)
            self.mid = self.status()
            p.send_signal(sig)
        self.text = p.communicate(timeout=60)[0]
        self.code, self.seconds = p.returncode, time.monotonic() - t

    def status(self):
        try:
            return json.loads(self.status_file.read_text())
        except (OSError, ValueError):
            return {}

    def files(self, port=None):
        """[(port, index, ms, path)] in order."""
        out = []
        for f in self.out.iterdir() if self.out.is_dir() else ():
            m = NAME.fullmatch(f.name)
            if m and (port is None or int(m[2]) == port):
                out.append((int(m[2]), int(m[3]), int(m[4]), f))
        return sorted(out)

    def run_json(self):
        return json.loads((self.out / "run.json").read_text())


RUNS = {
    "normal": dict(args=["-o", "OUT", "-s", "8"], env={"SIM_STILL": "1"}),
    "tif": dict(args=["-o", "OUT", "-s", "4", "--format", "tif"], env={"SIM_STILL": "1"}),
    "one_missing": dict(args=["-o", "OUT", "-s", "5"], env={"SIM_PORTS": "2,4"}),
    "comes_back": dict(args=["-o", "OUT", "-s", "12"], env={"SIM_LOST": "5:3-6"}),
    "stuck": dict(args=["-o", "OUT", "-s", "10"], env={"SIM_STUCK": "4:3-99"}),
    "nonsense": dict(args=["-o", "OUT", "-s", "8"], env={"SIM_NAN": "5:3-5"}),
    "wrong_ports": dict(args=["-o", "OUT", "-s", "3", "--ports", "2,6,7"], env={"SIM_PORTS": "2,5,4"}),
    "none": dict(args=["-o", "OUT"], env={"SIM_PORTS": "1"}),
    "no_mux": dict(args=["-o", "OUT"], env={"SIM_NO_MUX": "1"}),
    "no_bus": dict(args=["-o", "OUT"], env={"SIM_NO_BUS": "1"}),
    "live": dict(args=["-l"], stop_after=4),
    "sigterm": dict(args=["-o", "OUT"], stop_after=4, sig=signal.SIGTERM),
    "disk_full": dict(args=["-o", "OUT", "--min-free-gb", "999999"]),
    "probe": dict(args=["--probe"], env={"SIM_PORTS": "2,4"}),
}
R = {}


def setUpModule():
    with ThreadPoolExecutor(len(RUNS)) as ex:
        R.update(zip(RUNS, ex.map(lambda n: Run(n, **RUNS[n]), RUNS)))


def scene(port):
    """sim_scene() at rest: the temperatures the camera on this port should report, row by row."""
    return [34.0 if 4 + port <= x < 12 + port and 9 <= y < 15 else 20.0 + port for y in range(24) for x in range(32)]


def jetson_json(d):
    """A file as the Jetson's mlxget writes it (save_thermal_json in its tool.cpp)."""
    return ('{\n  "mux_port": %d,\n  "frame_index": %d,\n  "timestamp": "%s",\n  "unix_time": %d,\n  "unix_time_ms": %d,\n'
            '  "avg": %.6f,\n  "data": [\n' % (d["mux_port"], d["frame_index"], d["timestamp"], d["unix_time"], d["unix_time_ms"], d["avg"])
            + ",\n".join("    %.2f" % v for v in d["data"]) + "\n  ]\n}\n")


class Recording(unittest.TestCase):
    def test_three_cameras_four_images_a_second(self):
        r = R["normal"]
        self.assertEqual(r.code, 0, r.text)
        for port in (2, 5, 4):
            f = r.files(port)
            self.assertGreaterEqual(len(f), 23)                     # 8 s at 4/s, less the 1.5 s the cameras need to settle
            self.assertEqual([x[1] for x in f], list(range(len(f))))
            gaps = sorted(b[2] - a[2] for a, b in zip(f, f[1:]))
            self.assertAlmostEqual(gaps[len(gaps) // 2], 250, delta=15)

    def test_one_time_stamp_per_round(self):
        by = {}
        for port, _i, ms, _f in R["normal"].files():
            by.setdefault(ms, set()).add(port)
        self.assertGreater(sum(v == {2, 4, 5} for v in by.values()), 0.9 * len(by))

    def test_json_is_the_jetsons(self):
        for port, idx, ms, f in R["normal"].files():
            d = json.loads(f.read_text())
            self.assertEqual((d["mux_port"], d["frame_index"], d["unix_time_ms"], d["unix_time"]), (port, idx, ms, ms // 1000))
            self.assertEqual(f.read_text(), jetson_json(d))

    def test_temperatures_from_the_first_file_on(self):
        for port, idx, _ms, f in R["normal"].files():
            data = json.loads(f.read_text())["data"]
            worst = max(abs(a - b) for a, b in zip(data, scene(port)))
            self.assertLess(worst, 0.5, "%s is off by %.1f degrees" % (f.name, worst))

    def test_frames_csv_and_run_json(self):
        r = R["normal"]
        rows = list(csv.DictReader((r.out / "frames.csv").read_text().splitlines()))
        self.assertEqual({x["file"] for x in rows}, {f.name for *_, f in r.files()})
        for x in rows:
            self.assertIn("_%s_%s_%s.json" % (x["port"], x["idx"], x["wall_ms"]), x["file"])
        mono = [int(x["mono_ns"]) for x in rows]
        self.assertEqual(mono, sorted(mono))
        self.assertLess(abs(mono[-1] - time.monotonic_ns()), 120e9)
        run = r.run_json()
        self.assertEqual(run["frames_saved"], len(rows))
        self.assertEqual((run["frames_dropped_queue_full"], run["images_not_plausible"], run["stop_reason"]), (0, 0, "time is up"))
        self.assertEqual([c["port"] for c in run["cameras"]], [2, 5, 4])
        self.assertAlmostEqual(run["duration_s"], 8, delta=1)

    def test_tif(self):
        from PIL import Image
        r = R["tif"]
        self.assertEqual(r.code, 0, r.text)
        self.assertGreater(len(r.files()), 10)
        for port, _i, _ms, f in r.files():
            im = Image.open(f)
            self.assertEqual((im.size, im.mode), ((32, 24), "RGB"))
            self.assertGreater(im.getpixel((6 + port, 11))[0], 120)     # the warm patch: red end of JET
            self.assertEqual(im.getpixel((6 + port, 11))[2], 0)
            self.assertGreater(im.getpixel((0, 0))[2], 120)             # the room: blue end
            self.assertEqual(im.getpixel((0, 0))[0], 0)


class Faults(unittest.TestCase):
    def test_one_missing(self):
        r = R["one_missing"]
        self.assertEqual(r.code, 0, r.text)
        self.assertGreater(len(r.files(2)), 10)
        self.assertGreater(len(r.files(4)), 10)
        self.assertEqual(r.files(5), [])
        self.assertEqual({c["port"]: c["saved"] > 0 for c in r.run_json()["cameras"]}, {2: True, 5: False, 4: True})

    def test_lost_camera_comes_back(self):
        r = R["comes_back"]
        t0 = r.run_json()["start_wall_ms"]
        s = [(ms - t0) / 1000 for _p, _i, ms, _f in r.files(5)]
        self.assertTrue([x for x in s if x < 3.3] and [x for x in s if x > 9], s)
        self.assertFalse([x for x in s if 3.5 < x < 6], s)
        self.assertGreater(len(r.files(2)), 34)                         # the others went on: 12 s at 4/s
        for *_, f in r.files():
            d = json.loads(f.read_text())["data"]
            self.assertTrue(18 < min(d) and max(d) < 36, "%s: %.0f to %.0f" % (f.name, min(d), max(d)))

    def test_stuck_camera_does_not_hold_the_others(self):
        r = R["stuck"]
        ms = [x[2] for x in r.files(2)]
        self.assertGreater(len(ms), 24)                                 # 10 s, less 1.5 s and the 0.6 s waits
        self.assertLess(max(b - a for a, b in zip(ms, ms[1:])), 1200)
        self.assertLess(r.seconds, 12)

    def test_impossible_values_are_not_saved(self):
        r = R["nonsense"]
        self.assertGreater(r.run_json()["images_not_plausible"], 3)
        for *_, f in r.files():
            self.assertNotIn("nan", f.read_text())
        self.assertGreater(len(r.files(5)), 5)

    def test_wrong_ports_names_the_right_ones(self):
        r = R["wrong_ports"]
        self.assertEqual({x[0] for x in r.files()}, {2})
        self.assertEqual(r.run_json()["ports_with_a_camera"], [2, 4, 5])

    def test_nothing_there(self):
        for name, words in (("none", "no thermal camera on mux ports 2, 5, 4 (found on: 1)"),
                            ("no_mux", "the thermal mux does not answer"), ("no_bus", "I2C is off")):
            r = R[name]
            self.assertEqual(r.code, 4, r.text)
            self.assertIn(words, r.status()["error"])
            self.assertFalse(r.out.exists(), "an empty folder was left behind")
            self.assertLess(r.seconds, 3)

    def test_disk_full(self):
        r = R["disk_full"]
        self.assertEqual(r.code, 0, r.text)
        self.assertIn("disk", r.run_json()["stop_reason"])

    def test_bad_arguments(self):
        for args in (["-l", "--ports", "2,2"], ["-l", "--ports", "8"], ["-l", "--ports", ""], ["-l", "--ports", "2;5"], [],
                     ["-l", "--format", "png"]):
            self.assertEqual(subprocess.run([str(SIM)] + args, capture_output=True).returncode, 2, args)


class LiveAndStop(unittest.TestCase):
    def test_live(self):
        r = R["live"]
        self.assertEqual(r.code, 0, r.text)
        self.assertFalse(r.out.exists())
        self.assertEqual(r.mid["mode"], "live")
        self.assertEqual([(c["port"], c["state"]) for c in r.mid["cameras"]], [(2, "ok"), (5, "ok"), (4, "ok")])
        self.assertTrue(20 < r.mid["cameras"][0]["min_c"] < 24 and 33 < r.mid["cameras"][0]["max_c"] < 35)
        self.assertEqual(r.status()["mode"], "off")

    def test_view_file(self):
        b = R["live"].view.read_bytes()
        magic, n, w, h, _z, mono, number = struct.unpack_from("<4sHHHHQI", b)
        self.assertEqual((magic, n, w, h), (b"THV1", 3, 32, 24))
        self.assertEqual(len(b), 32 + 3 * (12 + 32 * 24 * 3))
        self.assertLess(abs(mono - time.monotonic_ns()), 120e9)
        self.assertGreater(number, 4)
        self.assertEqual([struct.unpack_from("<BB", b, 32 + k * (12 + 2304)) for k in range(3)], [(2, 1), (5, 1), (4, 1)])

    def test_sigterm_finishes_the_files(self):
        r = R["sigterm"]
        self.assertEqual(r.code, 0, r.text)
        run = r.run_json()
        self.assertEqual((run["stop_reason"], run["frames_saved"]), ("signal", len(r.files())))
        self.assertGreater(run["frames_saved"], 15)

    def test_probe(self):
        r = R["probe"]
        self.assertEqual(r.code, 0, r.text)
        for port, word in ((2, "camera"), (4, "camera"), (5, "-"), (0, "-")):
            self.assertRegex(r.text, r"(?m)^ *port %d: %s" % (port, word))


class SameAsJetson(unittest.TestCase):
    @unittest.skipUnless((SUBMODULE / "tool.cpp").exists(), "repos/wearable/services/mlxget is not here")
    def test_files_are_unchanged(self):
        for f in (HERE / "jetson").iterdir():
            self.assertEqual(f.read_bytes(), (SUBMODULE / f.name).read_bytes(), f.name)


if __name__ == "__main__":
    if not SIM.exists():
        sys.exit("build it first: make mlxget_sim")
    unittest.main(verbosity=1)
