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
import threading
import time
import unittest
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from functools import partial
from pathlib import Path
from unittest.mock import Mock, patch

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
        with open(d("log"), "w") as log:
            self.p = subprocess.Popen([sys.executable, str(HERE / "dashboard.py")], stdout=log, stderr=subprocess.STDOUT, preexec_fn=heed_ctrl_c, env=dict(
                os.environ, **dict(dict(DALIL_PORT=str(self.port), DALIL_DATA=str(self.data), DALIL_EVTGET=str(fake), DALIL_SETUP="/none", DALIL_EVT_DEVICE="none",
                                        DALIL_EVT_VIEW=d("evt.bin"), DALIL_STATUS=d("evt.json"), DALIL_SETTINGS=d("settings.json"), DALIL_RGB_ARGS="--fake",
                                        DALIL_RGBGET=str(HERE.parent / "rgbget/rgbget_pi.py"), DALIL_RGB_PREVIEW=d("rgb.jpg"), DALIL_RGB_STATUS=d("rgb.json"),
                                        DALIL_MLXGET=str(MLXGET / "mlxget_sim"), DALIL_THERMAL_VIEW=d("th.bin"), DALIL_THERMAL_STATUS=d("th.json"),
                                        DALIL_IMU_ARGS="--fake", DALIL_IMU_STATUS=d("imu.json")), **env)))
        unittest.addModuleCleanup(self.close)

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
        while time.monotonic() < end and b'"sync"' not in (self.data / g / "run.json").read_bytes():   # may be half written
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
    d.imu_live = d.wait(lambda s: s["imu"]["status"].get("hz"))
    d.imu_answers = {q: d.json("/api/settings?" + q, post=True) for q in ("imu_port=8", "imu_port=5")}
    d.imu_wrong = d.wait(lambda s: s["imu"]["error"])
    d.imu_reset = d.json("/api/settings?reset=imu", post=True)
    d.json("/api/settings?record_thermal=0&record_imu=0", post=True)
    d.g_off = d.record(2)
    d.json("/api/settings?record_evt=0&rgb_detect=fake&rgb_detect_show=0", post=True)
    d.g_rgb = d.record(2)
    d.json("/api/settings?record_rgb=0", post=True)
    d.empty_start = d.json("/api/start", post=True)
    return d


def missing():
    d = Dash("missing", SIM_PORTS="2,4")
    d.live = d.wait(ok(2))
    d.picture = d.frame("thermal")
    d.g = d.record(4)
    return d


def none():
    d = Dash("none", DALIL_MLXGET="/not/there", DALIL_IMUGET="/not/there")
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

    def test_event_camera_can_be_excluded(self):
        g = self.d.g_rgb
        during = self.d.during[g.name][0]
        self.assertEqual((during["mode"], during["evt_mode"], during["rgb"]["mode"]),
                         ("recording", "live", "recording"))
        self.assertFalse((g / ("evt-" + g.name)).exists())
        run = json.loads((g / "run.json").read_text())
        self.assertIsNone(run["event_camera"])
        self.assertIsNone(run["evtget_exit_code"])
        rows = sync_rows(g)
        self.assertTrue(rows)
        self.assertTrue(all(not row["evt_files"] for row in rows))
        self.assertEqual(self.d.empty_start["http"], 400)

    def test_clean_and_annotated_rgb_download(self):
        g = self.d.g_rgb
        self.assertFalse(self.d.during[g.name][0]["settings"]["rgb_detect_show"])
        rgb = g / ("rgb-" + g.name)
        with (rgb / "frames.csv").open(newline="") as f:
            clean = list(csv.DictReader(f))
        with (rgb / "annotated" / "frames.csv").open(newline="") as f:
            annotated = list(csv.DictReader(f))
        def frame_key(row):
            return row["idx"], row["mono_ns"], row["wall_ms"], row["file"]

        self.assertTrue(clean)
        self.assertEqual([frame_key(row) for row in clean], [frame_key(row) for row in annotated])
        name = clean[0]["file"]
        self.assertNotEqual((rgb / name).read_bytes(), (rgb / "annotated" / name).read_bytes())
        clean_files = {frame["file"] for frame in clean}
        self.assertTrue(all(row["anchor_files"] in clean_files for row in sync_rows(g)))
        (rgb / ".rgbget-interrupted").write_bytes(b"unfinished image")
        staging = g / ("sync-" + g.name) / ".sync-interrupted"
        staging.mkdir()
        (staging / "sync.csv").write_text("unfinished sync")
        archive = self.d.get("/download/%s.tar" % g.name)[1]
        with tarfile.open(fileobj=io.BytesIO(archive)) as tar:
            names = tar.getnames()
            self.assertIn(f"{g.name}/{rgb.name}/annotated/{name}", names)
            self.assertIn(f"{g.name}/sync-{g.name}/sync.csv", names)
            self.assertFalse(any("interrupted" in path for path in names))


class Imu(unittest.TestCase):
    d = property(lambda self: D["full"])

    def test_live(self):
        q = self.d.imu_live["imu"]
        self.assertEqual((q["available"], q["mode"], q["error"], q["status"]["state"]), (True, "live", "", "ok"))
        self.assertAlmostEqual(q["status"]["accel"][0], -9.81, 1)
        self.assertTrue(80 < q["status"]["hz"] < 120)

    def test_recording(self):
        g = self.d.g
        self.assertEqual(self.d.during[g.name][0]["imu"]["mode"], "recording")
        run = json.loads((g / "run.json").read_text())
        self.assertEqual((run["imu"]["mux_port"], run["imuget_exit_code"]), (3, 0))
        d = g / ("imu-" + g.name)
        for name, least in (("accel", 450), ("gyro", 450), ("mag", 40)):                      # about 6 s
            with open(d / (name + ".csv"), newline="") as f:
                rows = list(csv.DictReader(f))
            t = [int(r["mono_ns"]) for r in rows]
            self.assertGreater(len(t), least)
            self.assertEqual(t, sorted(set(t)))
            self.assertGreaterEqual(t[0], run["start_click_mono_ns"])
        row = {r["name"]: r for r in self.d.json("/api/recordings")}["imu-" + g.name]
        self.assertEqual((row["state"], row["files"]), ("done", 4))
        self.assertIn("imu-%s/run.json" % g.name, self.d.json("/api/run/" + g.name))

    def test_settings_and_box_not_ticked(self):
        self.assertEqual(self.d.imu_answers["imu_port=8"]["http"], 400)
        self.assertIn("found one on port 3", self.d.imu_wrong["imu"]["error"])
        self.assertEqual(self.d.imu_reset["imu_port"], "3")
        g = self.d.g_off
        self.assertFalse((g / ("imu-" + g.name)).exists())
        self.assertIsNone(json.loads((g / "run.json").read_text())["imu"])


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
        self.assertFalse(d.live["thermal"]["available"] or d.live["imu"]["available"])
        self.assertFalse((d.g / ("thermal-" + d.g.name)).exists())
        self.assertIsNone(json.loads((d.g / "run.json").read_text())["thermal"])


def pci_function(devices, bdf="0007:02:00.0", *, vendor=0x1de4, device=1, command=6):
    fn = devices / bdf
    fn.mkdir(parents=True)
    (fn / "vendor").write_text("0x%04x\n" % vendor)
    (fn / "device").write_text("0x%04x\n" % device)
    (fn / "power_state").write_text("D0\n")
    driver = devices.parent / "rp1"
    driver.mkdir(exist_ok=True)
    (fn / "driver").symlink_to(driver, target_is_directory=True)
    (fn / "config").write_bytes(struct.pack("<HHH", vendor, device, command))
    return fn


class Rp1Health(unittest.TestCase):
    def setUp(self):
        import dashboard as d

        self.d = d
        tmp = self.enterContext(tempfile.TemporaryDirectory())
        self.devices = Path(tmp) / "devices"

    def test_exact_ids_and_dual_disable(self):
        d = self.d
        pci_function(self.devices, "0000:01:00.0", vendor=0x1234, command=0)
        pci_function(self.devices, "0000:02:00.0", device=2, command=0)
        self.assertEqual(d.probe_rp1(self.devices)["state"], "unknown")
        fn = pci_function(self.devices, command=0x0406)
        sample = d.probe_rp1(self.devices)
        self.assertEqual((sample["state"], sample["bdf"], sample["command"]), ("healthy", fn.name, "0x0406"))
        for command, state in ((0, "disabled"), (0x0400, "disabled"), (2, "unknown"), (4, "unknown"),
                               (0xffff, "unknown")):
            with self.subTest(command=command):
                (fn / "config").write_bytes(struct.pack("<HHH", 0x1de4, 1, command))
                self.assertEqual(d.probe_rp1(self.devices)["state"], state)

    def test_matching_device_bound_to_another_driver_is_unknown(self):
        fn = pci_function(self.devices, command=0)
        other = self.devices.parent / "vfio-pci"
        other.mkdir()
        (fn / "driver").unlink()
        (fn / "driver").symlink_to(other, target_is_directory=True)
        self.assertEqual(self.d.probe_rp1(self.devices)["state"], "unknown")

    def test_absent_unbound_suspended_unreadable_and_ambiguous(self):
        d = self.d
        self.assertEqual(d.probe_rp1(self.devices)["state"], "unknown")
        fn = pci_function(self.devices, command=0)
        (fn / "power_state").write_text("D3hot\n")
        self.assertEqual(d.probe_rp1(self.devices)["state"], "unknown")
        (fn / "power_state").write_text("D0\n")
        (fn / "power").mkdir()
        runtime = fn / "power/runtime_status"
        runtime.write_text("suspended\n")
        self.assertEqual(d.probe_rp1(self.devices)["state"], "unknown")
        runtime.write_text("active\n")
        config = fn / "config"
        good = config.read_bytes()
        config.unlink()
        self.assertEqual(d.probe_rp1(self.devices)["state"], "unknown")
        config.write_bytes(good[:5])
        self.assertEqual(d.probe_rp1(self.devices)["state"], "unknown")
        config.write_bytes(struct.pack("<HHH", 0x1234, 1, 0))
        self.assertEqual(d.probe_rp1(self.devices)["state"], "unknown")
        config.write_bytes(good)
        binding = (fn / "driver").readlink()
        (fn / "driver").unlink()
        self.assertEqual(d.probe_rp1(self.devices)["state"], "unknown")
        (fn / "driver").symlink_to(binding, target_is_directory=True)
        pci_function(self.devices, "0000:03:00.0")
        self.assertEqual(d.probe_rp1(self.devices)["state"], "unknown")


class RecordingLifecycle(unittest.TestCase):
    def setUp(self):
        import dashboard as d

        self.d = d
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.enterContext(patch.multiple(
            d, DATA=root, SETTINGS=root / "settings.json", STATUS=str(root / "evt.json"),
            LIVE_LOG=str(root / "evt.log"), SETUP="/none", MIN_FREE_GB=0,
            CLOSING=threading.Event(), EVT_DEV={"path": "fake"}, EVT_PAINTS={"ok": True}, EVT_ROI={"ok": True},
            PCI_DEVICES=root / "pci" / "devices", RP1_CACHE=(float("-inf"), {}),
            EVT_DEVICE="", EVTGET="evtget", RGB_ARGS="", MLXGET="mlxget_pi", IMU_ARGS="",
            REC=d.Recorder(), RGBREC=d.RgbRecorder(), THERMREC=d.ThermalRecorder(), IMUREC=d.ImuRecorder(),
            find_evt_device=Mock(return_value=("fake", "")), evtget_can=Mock(return_value=(True, True)),
            device_readings=Mock(return_value=({}, {}))))
        self.enterContext(patch.object(d, "CFG", d.Settings()))
        self.enterContext(patch.object(d.CFG, "ask_camera"))
        for rec in (d.RGBREC, d.THERMREC, d.IMUREC):
            self.enterContext(patch.object(rec, "STATUS", str(root / (rec.SENSOR + ".json"))))
        for rec, availability, status in ((d.REC, "event_available", d.STATUS),
                                          (d.RGBREC, "available", d.RGBREC.STATUS),
                                          (d.THERMREC, "available", d.THERMREC.STATUS),
                                          (d.IMUREC, "available", d.IMUREC.STATUS)):
            self.enterContext(patch.object(rec, availability, return_value=True))
            self.enterContext(patch.object(rec, "_spawn", side_effect=partial(self.spawn, status=status)))

    @staticmethod
    def spawn(args, log_path=None, *, status):
        proc = Mock(returncode=None)
        proc.poll.side_effect = lambda: proc.returncode
        proc.wait.side_effect = lambda timeout=None: proc.returncode

        def stop(sig):
            proc.returncode = 0

        proc.send_signal.side_effect = stop
        if "-o" in args:
            folder = Path(args[args.index("-o") + 1])
            folder.mkdir()
            if folder.name.startswith("rgb-"):
                (folder / "rgb_capture_0_0_1800000000000.jpg").touch()
            Path(status).write_text(json.dumps({"mode": "recording", "recording": True}))
        return proc

    def request(self, path, post=False):
        handler = self.d.Handler.__new__(self.d.Handler)
        handler.path, handler.headers = path, {}
        handler.send_response = Mock()
        handler.send_header = handler.end_headers = Mock()
        handler.connection, handler.wfile = Mock(), io.BytesIO()
        (handler.do_POST if post else handler.do_GET)()
        handler.send_response.assert_called_once()
        return handler.send_response.call_args.args[0], handler.wfile.getvalue()

    def start(self, evt=True, rgb=True, thermal=True, imu=False):
        self.d.CFG.change(dict(record_evt=evt, record_rgb=rgb, record_thermal=thermal, record_imu=imu))
        code, body = self.request("/api/start", post=True)
        self.assertEqual(code, 200, body)
        return json.loads(body)["group"]

    def watch_once(self, rec):
        with patch.object(self.d.CLOSING, "wait", side_effect=[False, True]):
            rec.watch()

    def run_metadata(self, group):
        return json.loads((self.d.DATA / group / "run.json").read_text())

    def test_main_gates_event_hardware_setup_but_keeps_preview_startup(self):
        d = self.d
        config = pci_function(d.PCI_DEVICES, command=0) / "config"
        setup = d.DATA / "setup"
        setup.touch()
        for device, blocked in (("", True), ("simulated", False), ("", False)):
            with self.subTest(device=device, blocked=blocked), ExitStack() as stack:
                stack.enter_context(patch.multiple(
                    d, EVENT=True, EVT_DEVICE=device, SETUP=str(setup), CLOSING=threading.Event(),
                    RP1_CACHE=(float("-inf"), {}), shutdown_recorders=Mock()))
                server = stack.enter_context(patch.object(d, "Server")).return_value
                server.handle_request.side_effect = d.CLOSING.set
                stack.enter_context(patch.object(d.threading, "Thread")).return_value.is_alive.return_value = False
                stack.enter_context(patch.object(d.signal, "signal"))
                setup_run = stack.enter_context(patch.object(d.subprocess, "run"))
                previews = [stack.enter_context(patch.object(rec, "start_live"))
                            for rec in (d.REC, d.RGBREC, d.THERMREC, d.IMUREC)]
                d.CFG.ask_camera.reset_mock()
                d.evtget_can.reset_mock()
                d.main()
                server.handle_request.assert_called_once_with()
                d.evtget_can.assert_called_once_with()
                if blocked:
                    setup_run.assert_not_called()
                    d.CFG.ask_camera.assert_not_called()
                else:
                    setup_run.assert_called_once_with([str(setup)], check=True, timeout=20)
                    d.CFG.ask_camera.assert_called_once_with()
                for preview in previews:
                    preview.assert_called_once_with()
            if device == "simulated":
                config.unlink()

    def test_start_refreshes_cached_rp1_and_blocks_before_capture(self):
        d = self.d
        fn = pci_function(d.PCI_DEVICES)
        self.assertEqual(json.loads(self.request("/api/status")[1])["rp1"]["state"], "healthy")
        (fn / "config").write_bytes(struct.pack("<HHH", 0x1de4, 1, 0))
        self.assertEqual(json.loads(self.request("/api/status")[1])["rp1"]["state"], "healthy")
        code, body = self.request("/api/start", post=True)
        self.assertEqual((code, json.loads(body)["error"]), (400, d.RP1_FAULT))
        self.assertEqual(json.loads(self.request("/api/status")[1])["rp1"]["state"], "disabled")
        self.assertEqual(list(d.groups()), [])
        for rec in (d.REC, d.RGBREC, d.THERMREC, d.IMUREC):
            rec.start_live()
            rec._spawn.assert_not_called()
        d.find_evt_device.assert_not_called()
        (fn / "config").unlink()
        group = self.start(evt=False, thermal=False)
        self.assertEqual(json.loads(self.request("/api/status")[1])["rp1"]["state"], "unknown")
        self.assertEqual(json.loads(self.request("/api/stop", post=True)[1])["group"], group)

    def test_simulated_capture_skips_rp1_even_on_a_pi(self):
        d = self.d
        pci_function(d.PCI_DEVICES, command=0)
        with patch.multiple(d, EVT_DEVICE="simulated", MLXGET="mlxget_sim", RGB_ARGS="'--fake'", IMU_ARGS="--fake"):
            with patch.object(d, "probe_rp1", wraps=d.probe_rp1) as probe:
                group = self.start(imu=True)
                self.watch_once(d.REC)
                status = json.loads(self.request("/api/status")[1])
                self.assertEqual(status["rp1"]["state"], "skipped")
                self.assertEqual(json.loads(self.request("/api/stop", post=True)[1])["group"], group)
                probe.assert_not_called()

    def test_missing_recorders_keep_legacy_start_error(self):
        d = self.d
        pci_function(d.PCI_DEVICES, command=0)
        for available in (d.REC.event_available, d.RGBREC.available, d.THERMREC.available, d.IMUREC.available):
            available.return_value = False
        status = json.loads(self.request("/api/status")[1])
        self.assertEqual(status["rp1"]["state"], "skipped")
        code, body = self.request("/api/start", post=True)
        self.assertEqual(code, 400)
        self.assertIn("recorder unavailable", json.loads(body)["error"])

    def test_settings_save_while_live_relaunch_waits_for_rp1(self):
        d = self.d
        fn = pci_function(d.PCI_DEVICES)
        d.RGBREC.start_live()
        live = d.RGBREC.proc
        (fn / "config").write_bytes(struct.pack("<HHH", 0x1de4, 1, 0))
        d.RP1_CACHE = (time.monotonic() - 6, d.RP1_CACHE[1])
        code, body = self.request("/api/settings?rgb_size=507x380", post=True)
        self.assertEqual((code, json.loads(body)["rgb_size"]), (200, "507x380"))
        live.send_signal.assert_called_once_with(signal.SIGINT)
        self.assertEqual(d.RGBREC._spawn.call_count, 1)
        (fn / "config").unlink()
        d.RP1_CACHE = (time.monotonic() - 6, d.RP1_CACHE[1])
        d.RGBREC.retry_at = 0
        self.watch_once(d.RGBREC)
        self.assertEqual(d.RGBREC._spawn.call_count, 1)
        self.assertEqual(d.rp1_health()["state"], "unknown")
        (fn / "config").write_bytes(struct.pack("<HHH", 0x1de4, 1, 6))
        d.RP1_CACHE = (time.monotonic() - 6, d.RP1_CACHE[1])
        d.RGBREC.retry_at = 0
        self.watch_once(d.RGBREC)
        self.assertEqual(d.RGBREC._spawn.call_count, 2)
        self.assertIn("507x380", d.RGBREC.command())

    def test_fault_during_capture_is_latched_without_interrupting_or_overriding_exit(self):
        d = self.d
        fn = pci_function(d.PCI_DEVICES)
        group = self.start()
        evt, rgb, thermal = d.REC.proc, d.RGBREC.proc, d.THERMREC.proc
        (fn / "config").write_bytes(struct.pack("<HHH", 0x1de4, 1, 0))
        d.RP1_CACHE = (time.monotonic() - 6, d.RP1_CACHE[1])
        self.watch_once(d.REC)
        status = json.loads(self.request("/api/status")[1])
        fault = status["rp1"]
        self.assertEqual((status["mode"], fault["state"], status["run_rp1_fault"]), ("recording", "disabled", fault))
        code, body = self.request("/api/start", post=True)
        self.assertEqual((code, json.loads(body)["group"]), (200, group))
        for proc in (evt, rgb, thermal):
            proc.send_signal.assert_not_called()
        rgb.returncode = 7
        self.watch_once(d.RGBREC)
        self.assertEqual(d.RGBREC._spawn.call_count, 1)
        code, body = self.request("/api/stop", post=True)
        self.assertEqual((code, json.loads(body)["group"]), (200, group))
        run = self.run_metadata(group)
        self.assertEqual((run["sync_state"], run["stop_reason"], run["rp1_fault"]),
                         ("complete", "stop click", fault))
        self.assertEqual((run["evtget_exit_code"], run["rgbget_exit_code"], run["mlxget_exit_code"]), (0, 7, 0))
        self.assertEqual(set(run["sensor_errors"]), {"rgb"})
        self.assertEqual(self.request(f"/download/{group}.tar")[0], 200)

    def test_telemetry_age_controls_staleness_in_live_and_recording_modes(self):
        d = self.d
        d.REC.start_live()
        d.RGBREC.start_live()
        event, rgb = Path(d.STATUS), Path(d.RGBREC.STATUS)
        status = json.loads(self.request("/api/status")[1])
        self.assertEqual((status["evt_mode"], status["rgb"]["mode"], status["rgb"]["status"]),
                         ("starting", "starting", {}))
        with patch.multiple(d, EVT_DEVICE="simulated", RGB_ARGS="--fake"):
            status = json.loads(self.request("/api/status")[1])
            self.assertEqual((status["evt_mode"], status["rgb"]["mode"]), ("live", "live"))
        event.write_text('{"recording":false,"events_per_s":0}')
        rgb.write_text('{"mode":"live","capture_fps":4}')
        old = time.time() - 80 * 60
        os.utime(rgb, (old, old))
        status = json.loads(self.request("/api/status")[1])
        self.assertEqual((status["evt_mode"], status["evt"]["events_per_s"]), ("live", 0))
        self.assertEqual((status["rgb"]["mode"], status["rgb"]["status"]), ("stale", {}))
        os.utime(rgb, None)
        self.assertEqual(json.loads(self.request("/api/status")[1])["rgb"]["mode"], "live")

        group = self.start(thermal=False)
        event.write_text('{"recording":true,"events_per_s":0}')
        for p in (event, rgb):
            os.utime(p, (old, old))
        status = json.loads(self.request("/api/status")[1])
        self.assertEqual((status["mode"], status["evt_mode"], status["rgb"]["mode"]),
                         ("recording", "stale", "stale"))
        self.assertEqual((status["evt"], status["rgb"]["status"]), ({}, {}))
        self.assertEqual(status["sensor_errors"], {})
        rows = json.loads(self.request("/api/recordings")[1])
        self.assertEqual({r["state"] for r in rows if r["name"] in ("evt-" + group, "rgb-" + group)},
                         {"telemetry stale"})
        os.utime(event, None)
        status = json.loads(self.request("/api/status")[1])
        self.assertEqual((status["evt_mode"], status["evt"]["events_per_s"]), ("recording", 0))
        self.assertEqual(self.request("/api/stop", post=True)[0], 200)
        self.assertEqual(self.run_metadata(group)["sensor_errors"], {})

    def test_download_stays_gated_if_live_event_process_exits_during_sync(self):
        d = self.d
        d.REC.start_live()
        live = d.REC.proc
        group = self.start(evt=False, thermal=False)
        path = f"/download/{group}.tar"
        snapshots = []
        sync = d.write_sync

        def held_sync(gdir):
            for exit_code in (None, 7):
                live.returncode = exit_code
                self.watch_once(d.REC)
                code, rows = self.request("/api/recordings")
                snapshots.append((code, {row["session_state"] for row in json.loads(rows)},
                                  self.request(path)[0], self.request("/download/latest.tar")[0]))
            return sync(gdir)

        self.assertEqual(self.request(path)[0], 409)
        with patch.object(d, "write_sync", side_effect=held_sync):
            code, body = self.request("/api/stop", post=True)
        self.assertEqual((code, json.loads(body)["group"]), (200, group))
        self.assertEqual(snapshots, [(200, {"finalizing"}, 409, 404)] * 2)
        self.assertEqual((self.request(path)[0], self.request("/download/latest.tar")[0]), (200, 200))
        run = self.run_metadata(group)
        self.assertEqual(run["sync_state"], "complete")
        self.assertIsNone(run["evtget_exit_code"])
        self.assertNotIn("evt", run["sensor_errors"])

    def test_sole_rgb_recorder_death_finalizes_without_stop_click(self):
        d = self.d
        group = self.start(evt=False, thermal=False)
        d.RGBREC.proc.returncode = 7
        self.watch_once(d.RGBREC)
        self.watch_once(d.REC)
        run = self.run_metadata(group)
        self.assertEqual((run["stop_reason"], run["rgbget_exit_code"]), ("all recorders stopped", 7))
        self.assertIn("rgb", run["sensor_errors"])
        self.assertEqual(self.request(f"/download/{group}.tar")[0], 200)

    def test_event_recorder_death_leaves_rgb_and_thermal_recording(self):
        d = self.d
        group = self.start()
        rgb, thermal = d.RGBREC.proc, d.THERMREC.proc
        d.REC.proc.returncode = 7
        self.watch_once(d.REC)
        code, body = self.request("/api/status")
        status = json.loads(body)
        self.assertEqual((code, status["group"], status["mode"]), (200, group, "recording"))
        self.assertIn("evt", status["sensor_errors"])
        for side, proc in ((d.RGBREC, rgb), (d.THERMREC, thermal)):
            self.assertIs(side.proc, proc)
            self.assertEqual(status[side.SENSOR]["mode"], "recording")
            proc.send_signal.assert_not_called()
        self.assertEqual(self.request("/api/stop", post=True)[0], 200)
        run = self.run_metadata(group)
        self.assertEqual((run["evtget_exit_code"], run["rgbget_exit_code"], run["mlxget_exit_code"]), (7, 0, 0))

    def test_async_stop_keeps_slow_recording_gated_through_shutdown(self):
        d = self.d
        group = self.start(imu=True)
        event = d.REC.proc
        procs = (event, d.RGBREC.proc, d.THERMREC.proc, d.IMUREC.proc)
        waiting, release = threading.Event(), threading.Event()
        shutdown_waiting, stop_waiting = threading.Event(), threading.Event()
        stop_result = []
        payload = d.DATA / group / ("evt-" + group) / "events.raw"
        payload.write_bytes(b"captured")

        def flush(timeout=None):
            waiting.set()
            if timeout is not None:
                raise subprocess.TimeoutExpired("evtget", timeout)
            if release.wait(3):
                with payload.open("ab") as f:
                    f.write(b" pending flush")
                event.returncode = 0
            return event.returncode

        def wait_for_finalization():
            waiting_thread = shutdown_waiting if threading.current_thread() is shutdown else stop_waiting
            waiting_thread.set()
            return finished_wait()

        event.send_signal.side_effect = None
        event.wait.side_effect = flush
        shutdown = threading.Thread(target=d.shutdown_recorders, daemon=True)
        stop = threading.Thread(target=lambda: stop_result.append(self.request("/api/stop", post=True)), daemon=True)
        finished_wait = None
        clock = Mock(wraps=d.time)
        clock.monotonic.return_value = d.time.monotonic()
        with patch.object(d, "time", clock), patch.object(d, "SHUTDOWN_SECONDS", 0):
            try:
                code, body = self.request("/api/stop?wait=0", post=True)
                self.assertEqual((code, json.loads(body)["group"]), (202, group))
                self.assertTrue(waiting.wait(3))
                finished = d.REC.finished
                finished_wait = finished.wait
                self.enterContext(patch.object(finished, "wait", side_effect=wait_for_finalization))
                for proc in procs:
                    proc.send_signal.assert_called_once_with(signal.SIGINT)
                event.wait.assert_called_once_with()
                clock.monotonic.return_value += 100
                code, body = self.request("/api/stop?wait=0", post=True)
                self.assertEqual((code, json.loads(body)["group"]), (202, group))
                status = json.loads(self.request("/api/status")[1])
                self.assertEqual((status["mode"], status["group"]), ("finalizing", group))
                self.assertEqual(self.request("/api/start", post=True)[0], 400)
                self.assertEqual(self.request("/api/settings?record_imu=0", post=True)[0], 409)
                self.assertEqual(self.request(f"/download/{group}.tar")[0], 409)
                self.assertEqual(self.request("/download/latest.tar")[0], 404)

                stop.start()
                self.assertTrue(stop_waiting.wait(3))
                self.assertTrue(stop.is_alive())
                d.CLOSING.set()
                shutdown.start()
                self.assertTrue(shutdown_waiting.wait(3))
                self.assertTrue(shutdown.is_alive())
                self.assertFalse(finished.is_set())
            finally:
                release.set()
                if finished_wait is not None:
                    self.assertTrue(finished_wait(3))
                for thread in (stop, shutdown):
                    if thread.ident is not None:
                        thread.join(3)

        self.assertFalse(stop.is_alive())
        self.assertFalse(shutdown.is_alive())
        code, body = stop_result[0]
        self.assertEqual((code, json.loads(body)["group"]), (200, group))
        for proc in procs:
            proc.send_signal.assert_called_once_with(signal.SIGINT)
            proc.wait.assert_called_once_with()
            proc.kill.assert_not_called()
        run = self.run_metadata(group)
        self.assertEqual((run["stop_reason"], run["sync_state"], run["imuget_exit_code"]), ("stop click", "complete", 0))
        self.assertEqual(self.request(f"/download/{group}.tar")[0], 200)
        self.assertEqual(payload.read_bytes(), b"captured pending flush")

    def test_flush_failure_is_not_published_as_a_completed_recording(self):
        d = self.d
        group = self.start()
        gdir = d.DATA / group
        flushing, release, waiting = threading.Event(), threading.Event(), threading.Event()
        stop_result = []

        def fail_flush(path):
            self.assertEqual(path, gdir)
            self.assertEqual(self.run_metadata(group)["sync_state"], "finalizing")
            self.assertTrue((gdir / f"sync-{group}" / "sync.csv").is_file())
            self.assertEqual(self.request(f"/download/{group}.tar")[0], 409)
            flushing.set()
            release.wait(3)
            raise OSError("injected storage writeback failure")

        def wait_for_finalization():
            waiting.set()
            return finished_wait()

        with patch.object(d, "flush_recording", side_effect=fail_flush):
            stop = threading.Thread(target=lambda: stop_result.append(self.request("/api/stop", post=True)), daemon=True)
            try:
                self.assertEqual(self.request("/api/stop?wait=0", post=True)[0], 202)
                self.assertTrue(flushing.wait(3))
                finished = d.REC.finished
                finished_wait = finished.wait
                with patch.object(finished, "wait", side_effect=wait_for_finalization):
                    stop.start()
                    self.assertTrue(waiting.wait(3))
            finally:
                release.set()
                if stop.ident is not None:
                    stop.join(3)
        self.assertFalse(stop.is_alive())
        code, body = stop_result[0]
        self.assertEqual(code, 500)
        self.assertEqual(group, json.loads(body)["group"])
        self.assertIn("injected storage writeback failure", json.loads(body)["error"])
        self.assertEqual(self.run_metadata(group)["sync_state"], "finalizing")
        self.assertIn("injected storage writeback failure", self.request("/api/recordings")[1].decode())

    def test_shutdown_during_recording_finalizes_and_stops_pipelines(self):
        d = self.d
        handlers, session = {}, {}
        server = Mock()

        def shutdown_during_request():
            session["group"] = self.start(imu=True)
            session["procs"] = [rec.proc for rec in (d.REC, d.RGBREC, d.THERMREC, d.IMUREC)]
            event = session["procs"][0]

            def wait_during_shutdown():
                handlers[signal.SIGINT](signal.SIGINT, None)
                handlers[signal.SIGTERM](signal.SIGTERM, None)
                return event.returncode

            event.wait.side_effect = wait_during_shutdown
            handlers[signal.SIGTERM](signal.SIGTERM, None)

        server.handle_request.side_effect = shutdown_during_request
        for view in (d.VIEW, d.RGBVIEW, d.THERMALVIEW):
            self.enterContext(patch.object(view, "run", return_value=None))
        for rec in (d.REC, d.RGBREC, d.THERMREC, d.IMUREC):
            self.enterContext(patch.object(rec, "watch", return_value=None))
        with patch.object(d, "Server", return_value=server), patch.object(d, "SHUTDOWN_SECONDS", 5), \
                patch.object(d.signal, "signal", side_effect=handlers.__setitem__):
            d.main()
        server.handle_request.assert_called_once()
        server.server_close.assert_called_once()
        run = self.run_metadata(session["group"])
        self.assertEqual((run["stop_reason"], run["sync_state"]), ("dashboard stopped", "complete"))
        self.assertEqual((run["evtget_exit_code"], run["rgbget_exit_code"], run["mlxget_exit_code"], run["imuget_exit_code"]), (0, 0, 0, 0))
        for rec, proc in zip((d.REC, d.RGBREC, d.THERMREC, d.IMUREC), session["procs"]):
            proc.send_signal.assert_called_once_with(signal.SIGINT)
            proc.wait.assert_called_once()
            self.assertIsNone(rec.proc)
            self.assertEqual(rec._spawn.call_count, 2)  # one live process and one recording process


class Shutdown(unittest.TestCase):
    def test_no_recorder_is_started_again_while_closing(self):
        """The watcher brings a stopped live view back within a second; after stop_all it must not."""
        code = ("import threading, time, dashboard as d\n"
                "for r in (d.RGBREC, d.THERMREC, d.IMUREC):\n"
                "    r.start_live(); assert r.proc\n"
                "    threading.Thread(target=r.watch, daemon=True).start()\n"
                "    r.stop_all()\n"
                "time.sleep(2.5)\n"
                "back = [r.NAME for r in (d.RGBREC, d.THERMREC, d.IMUREC) if r.proc]\n"
                "for r in (d.RGBREC, d.THERMREC, d.IMUREC): r._stop_proc(10)\n"
                "print('started again:', back)")
        tmp = Path(TMP.name) / "shutdown"
        tmp.mkdir()
        env = dict(os.environ, DALIL_RGB_ARGS="--fake", DALIL_IMU_ARGS="--fake", DALIL_MLXGET=str(MLXGET / "mlxget_sim"), DALIL_SETTINGS=str(tmp / "s.json"),
                   **{"DALIL_" + k: str(tmp / k) for k in ("STATUS", "RGB_STATUS", "RGB_PREVIEW", "THERMAL_STATUS", "THERMAL_VIEW", "IMU_STATUS")})
        r = subprocess.run([sys.executable, "-c", code], cwd=HERE, env=env, preexec_fn=heed_ctrl_c, capture_output=True, text=True, timeout=40)
        self.assertEqual(r.stdout.strip(), "started again: []", r.stderr)


if __name__ == "__main__":
    subprocess.run(["make", "-s", "-C", str(MLXGET), "mlxget_sim"], check=True)
    unittest.main()
