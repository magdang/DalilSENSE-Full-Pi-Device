#!/usr/bin/env python3
"""Tests of the dashboard with stand-in cameras: python3 test_dashboard.py (about 20 s, no hardware needed).

Starts four real dashboards on free ports, side by side: with three thermal cameras, with one of them missing, without
the mux, and without the thermal recorder. Stand-ins: a small evtget written below, rgbget_pi --fake, and mlxget_sim (the thermal
recorder with simulated mux and cameras; built first with `make`). Everything is written to a temporary folder."""
import csv
import io
import json
import os
import signal
import socket
import struct
import subprocess
import sys
import tarfile
import tempfile
import time
import unittest
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
MLXGET = HERE.parent / "mlxget"
TMP = tempfile.TemporaryDirectory()

FAKE_EVTGET = '''#!%s
import json, os, signal, struct, sys, time
a = sys.argv[1:]
if "--help" in a: print("--view --roi"); sys.exit()
get = lambda k: a[a.index(k) + 1] if k in a else None
stop = []
signal.signal(signal.SIGINT, lambda *_: stop.append(1))
out, n, t0 = get("-o"), 0, time.time()
if out:
    os.makedirs(out); csv = open(out + "/frames.csv", "w"); csv.write("seq,mono_ns,wall_ms,offset,length,events,first_sensor_us,last_sensor_us\\n")
    open(out + "/events.raw", "wb").write(b"0" * 1000)
def put(path, data):
    open(path + ".tmp", "wb").write(data); os.replace(path + ".tmp", path)
while not stop:
    time.sleep(.03); n += 1
    put(get("--view"), struct.pack("<4sHHQII8x", b"EVV1", 320, 320, time.monotonic_ns(), 9, n) + bytes([128]) * 102400)
    if out: csv.write("%%d,%%d,%%d,0,10,5,1,2\\n" %% (n, time.monotonic_ns(), time.time() * 1000))
    put(get("--status"), json.dumps({"events_per_s": 1e5, "mb_per_s": .1, "mb_written": 1, "dropped": 0, "queue_full": 0, "format": "EVT3"}).encode())
if out:
    csv.close(); json.dump({"duration_s": time.time() - t0}, open(out + "/run.json", "w"))
''' % sys.executable


def heed_ctrl_c():
    """A shell starts background commands deaf to SIGINT, and children inherit it: then every early stop would wait 10 s."""
    signal.signal(signal.SIGINT, signal.SIG_DFL)


class Dash:
    def __init__(self, name, **env):
        self.dir = Path(TMP.name) / name
        self.dir.mkdir()
        fake = self.dir / "evtget"
        fake.write_text(FAKE_EVTGET)
        fake.chmod(0o755)
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            self.port = s.getsockname()[1]
        self.data, self.during = self.dir / "data", {}
        d = lambda f: str(self.dir / f)
        self.p = subprocess.Popen([sys.executable, str(HERE / "dashboard.py")], stdout=open(d("log"), "w"), stderr=subprocess.STDOUT, preexec_fn=heed_ctrl_c, env=dict(
            os.environ, **dict(dict(DALIL_PORT=str(self.port), DALIL_DATA=str(self.data), DALIL_EVTGET=str(fake), DALIL_SETUP="/none", DALIL_EVT_DEVICE="none",
                                    DALIL_EVT_VIEW=d("evt.bin"), DALIL_STATUS=d("evt.json"), DALIL_SETTINGS=d("settings.json"), DALIL_RGB_ARGS="--fake",
                                    DALIL_RGBGET=str(HERE.parent / "rgbget/rgbget_pi.py"), DALIL_RGB_PREVIEW=d("rgb.jpg"), DALIL_RGB_STATUS=d("rgb.json"),
                                    DALIL_MLXGET=str(MLXGET / "mlxget_sim"), DALIL_THERMAL_VIEW=d("th.bin"), DALIL_THERMAL_STATUS=d("th.json")), **env)))

    def get(self, path, post=False):
        """(HTTP code, body)"""
        try:
            with urllib.request.urlopen(urllib.request.Request("http://127.0.0.1:%d%s" % (self.port, path), method="POST" if post else "GET"), timeout=20) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as e:
            with e:
                return e.code, e.read()

    def json(self, path, post=False):
        code, body = self.get(path, post)
        return dict(json.loads(body), http=code) if body[:1] == b"{" else json.loads(body)

    def wait(self, test, seconds=20):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                s = self.json("/api/status")
                if test(s):
                    return s
            except OSError:
                pass
            time.sleep(.1)
        raise AssertionError("waited %d s in vain; last status %s" % (seconds, json.dumps(s.get("thermal"))))

    def frame(self, view):
        """One picture of a live view: (time, PIL image)."""
        from PIL import Image
        with urllib.request.urlopen("http://127.0.0.1:%d/frames/%s" % (self.port, view), timeout=10) as r:
            while True:
                t, n = struct.unpack("<dI", r.read(12))
                if n:
                    return t, Image.open(io.BytesIO(r.read(n))).convert("RGB")

    def record(self, seconds):
        g = self.json("/api/start", post=True)["group"]
        time.sleep(seconds)
        self.during[g] = self.json("/api/status"), self.json("/api/recordings")      # while it runs
        self.json("/api/stop", post=True)
        end = time.monotonic() + 10
        while time.monotonic() < end and "sync" not in json.loads((self.data / g / "run.json").read_text()):
            time.sleep(.1)
        return self.data / g

    def close(self):
        self.p.send_signal(signal.SIGTERM)
        self.p.wait(20)


def ok(n):
    return lambda s: sum(c["state"] == "ok" for c in s["thermal"]["status"].get("cameras", ())) == n and s["rgb"]["mode"] == "live"


def full():
    d = Dash("full")
    d.live = d.wait(ok(3))
    d.picture = d.frame("thermal")
    d.g = d.record(6)
    d.after = d.wait(ok(3))
    d.answers = {q: d.json("/api/settings?" + q, post=True) for q in
                 ("thermal_ports=2,2", "thermal_ports=9", "thermal_ports=", "thermal_format=png", "thermal_ports=4+5+2", "thermal_rotate=0")}
    d.changed = d.wait(lambda s: ok(3)(s) and [c["port"] for c in s["thermal"]["status"]["cameras"]] == [4, 5, 2])
    d.flat = d.frame("thermal")
    d.reset = d.json("/api/settings?reset=thermal", post=True)
    d.json("/api/settings?record_thermal=0", post=True)
    d.g_off = d.record(2)
    return d


def missing():
    d = Dash("missing", SIM_PORTS="2,4")
    d.live = d.wait(ok(2))
    d.picture = d.frame("thermal")
    d.g = d.record(4)
    return d


def none():
    d = Dash("none", DALIL_MLXGET="/not/there")
    d.live = d.wait(lambda s: s["rgb"]["mode"] == "live" and s["rgb"]["status"])
    d.g = d.record(2)
    return d


def no_mux():
    d = Dash("no_mux", SIM_NO_MUX="1")
    d.live = d.wait(lambda s: s["thermal"]["error"] and s["rgb"]["mode"] == "live")
    d.g = d.record(3)
    return d


D = {}


def setUpModule():
    with ThreadPoolExecutor(4) as ex:
        D.update(zip(("full", "missing", "none", "no_mux"), ex.map(lambda f: f(), (full, missing, none, no_mux))))


def tearDownModule():
    for d in D.values():
        d.close()


def sync_rows(g):
    with open(g / ("sync-" + g.name) / "sync.csv", newline="") as f:
        return list(csv.DictReader(f))


class ThreeCameras(unittest.TestCase):
    d = property(lambda self: D["full"])

    def test_live_view(self):
        self.assertEqual((self.d.live["thermal"]["available"], self.d.live["thermal"]["mode"], self.d.live["thermal"]["error"]), (True, "live", ""))
        t, im = self.d.picture
        self.assertEqual(im.size, (736, 320))                       # three upright pictures of 240 x 320, 8 apart
        self.assertLess(abs(t - time.monotonic()), 120)
        for x in (100, 350, 600):                                   # each has a warm patch (red) and a cool room (blue)
            tile = im.crop((x - 80, 10, x + 80, 310))
            colours = [tile.getpixel((a, b)) for a in range(0, 160, 5) for b in range(0, 300, 5)]
            self.assertTrue(any(r > 110 and b < 60 for r, _g, b in colours) and any(b > 100 and r < 40 for r, _g, b in colours))

    def test_recording(self):
        g = self.d.g
        during = self.d.during[g.name][0]
        self.assertEqual((during["thermal"]["mode"], during["mode"]), ("recording", "recording"))
        files = list((g / ("thermal-" + g.name)).glob("data_capture_*.json"))
        self.assertEqual({f.name.split("_")[2] for f in files}, {"2", "4", "5"})
        self.assertGreater(len(files), 36)                          # 3 cameras x 4/s x (6 s - 1.5 s settling), with room to spare
        run = json.loads((g / "run.json").read_text())
        self.assertEqual((run["thermal"]["mux_ports_left_to_right"], run["thermal"]["format"]), ([2, 5, 4], "json"))
        self.assertEqual((run["mlxget_exit_code"], run["rgbget_exit_code"], run["evtget_exit_code"]), (0, 0, 0))
        self.assertEqual(self.d.after["thermal"]["mode"], "live")

    def test_sync(self):
        rows = sync_rows(self.d.g)
        self.assertGreater(len(rows), 15)
        settled = rows[8:]                                          # the first 1.5 s have no thermal image yet
        for port in (2, 4, 5):
            gaps = [int(r["thermal.port%d_gap_ms" % port]) for r in settled]
            self.assertGreater(sum(0 <= x <= 130 for x in gaps), 0.8 * len(gaps), gaps)
            for r in rows:
                name = r["thermal.port%d_files" % port]
                self.assertTrue(not name or (self.d.g / ("thermal-" + self.d.g.name) / name).is_file())

    def test_table_details_and_download(self):
        rows = {r["name"]: r for r in self.d.json("/api/recordings")}
        r = rows["thermal-" + self.d.g.name]
        self.assertEqual((r["state"], r["files"]), ("done", len(list((self.d.g / ("thermal-" + self.d.g.name)).iterdir()))))
        during = {r["name"]: r for r in self.d.during[self.d.g.name][1]}["thermal-" + self.d.g.name]
        self.assertEqual(during["state"], "recording")
        self.assertIn("thermal-%s/run.json" % self.d.g.name, self.d.json("/api/run/" + self.d.g.name))
        names = tarfile.open(fileobj=io.BytesIO(self.d.get("/download/%s.tar" % self.d.g.name)[1])).getnames()
        self.assertTrue(any("/thermal-%s/data_capture_5_" % self.d.g.name in n for n in names))

    def test_settings(self):
        a = self.d.answers
        for q in ("thermal_ports=2,2", "thermal_ports=9", "thermal_ports=", "thermal_format=png"):
            self.assertEqual(a[q]["http"], 400, q)
        self.assertIn("mux ports", a["thermal_ports=2,2"]["error"])
        self.assertEqual(a["thermal_ports=4+5+2"]["thermal_ports"], "4,5,2")
        self.assertEqual(self.d.flat[1].size, (976, 240))           # not turned: 320 x 240 each
        self.assertEqual((self.d.reset["thermal_ports"], self.d.reset["thermal_rotate"]), ("2,5,4", "90"))

    def test_box_not_ticked(self):
        g = self.d.g_off
        self.assertFalse((g / ("thermal-" + g.name)).exists())
        self.assertIsNone(json.loads((g / "run.json").read_text())["thermal"])
        self.assertNotIn("thermal", ",".join(sync_rows(g)[0]))


class Faults(unittest.TestCase):
    def test_one_camera_missing(self):
        d = D["missing"]
        self.assertEqual({c["port"]: c["state"] for c in d.live["thermal"]["status"]["cameras"]}, {2: "ok", 5: "no camera", 4: "ok"})
        im = d.picture[1]
        self.assertEqual(im.size, (736, 320))                       # its place stays, as an empty gray tile
        self.assertEqual(len({im.getpixel((x, 160)) for x in range(260, 480, 20)}), 1)
        files = (d.g / ("thermal-" + d.g.name)).glob("data_capture_*.json")
        self.assertEqual({f.name.split("_")[2] for f in files}, {"2", "4"})

    def test_no_mux(self):
        d = D["no_mux"]
        self.assertIn("mux does not answer", d.live["thermal"]["error"])
        run = json.loads((d.g / "run.json").read_text())
        self.assertEqual((run["mlxget_exit_code"], run["evtget_exit_code"], run["rgbget_exit_code"]), (4, 0, 0))
        self.assertFalse((d.g / ("thermal-" + d.g.name)).exists())
        self.assertGreater(len(sync_rows(d.g)), 5)                  # the other cameras recorded as always
        self.assertIn("mux does not answer", d.during[d.g.name][0]["thermal"]["error"])

    def test_without_the_recorder(self):
        d = D["none"]
        self.assertFalse(d.live["thermal"]["available"])
        self.assertFalse((d.g / ("thermal-" + d.g.name)).exists())
        self.assertIsNone(json.loads((d.g / "run.json").read_text())["thermal"])


class Shutdown(unittest.TestCase):
    def test_no_recorder_is_started_again_while_closing(self):
        """The watcher brings a stopped live view back within a second; after stop_all it must not."""
        code = ("import threading, time, dashboard as d\n"
                "for r in (d.RGBREC, d.THERMREC):\n"
                "    r.start_live(); assert r.proc\n"
                "    threading.Thread(target=r.watch, daemon=True).start()\n"
                "    r.stop_all()\n"
                "time.sleep(2.5)\n"
                "back = [r.NAME for r in (d.RGBREC, d.THERMREC) if r.proc]\n"
                "for r in (d.RGBREC, d.THERMREC): r._stop_proc(10)\n"
                "print('started again:', back)")
        tmp = Path(TMP.name) / "shutdown"
        tmp.mkdir()
        env = dict(os.environ, DALIL_RGB_ARGS="--fake", DALIL_MLXGET=str(MLXGET / "mlxget_sim"), DALIL_SETTINGS=str(tmp / "s.json"),
                   **{"DALIL_" + k: str(tmp / k) for k in ("STATUS", "RGB_STATUS", "RGB_PREVIEW", "THERMAL_STATUS", "THERMAL_VIEW")})
        r = subprocess.run([sys.executable, "-c", code], cwd=HERE, env=env, preexec_fn=heed_ctrl_c, capture_output=True, text=True, timeout=40)
        self.assertEqual(r.stdout.strip(), "started again: []", r.stderr)


if __name__ == "__main__":
    subprocess.run(["make", "-s", "-C", str(MLXGET), "mlxget_sim"], check=True)
    unittest.main()
