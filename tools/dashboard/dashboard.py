#!/usr/bin/env python3
"""DalilSENSE Pi 5 dashboard: record the event camera (and, if ticked, the RGB camera) and watch
them live from a phone.

    python3 ~/tools/dashboard/dashboard.py          # then open http://<pi-address>:8080

What it does
  * Live view of both cameras, about 30 frames a second (works also while recording). evtget paints
    a picture of the events 30 times a second into a RAM file (--view); rgbget_pi puts a small JPEG
    of every camera frame into another. This server waits for each new file and sends it on with
    the time the camera took it (newest frame only, so a slow phone never builds up delay). The
    page draws the frames on a steady clock, a moment behind, so uneven Wi-Fi does not show and
    both views stay in step.
  * Start / Stop: runs evtget into ~/data/<group>/ ; group = time of the Start click.
    ~/data/<group>/run.json keeps both click times (wall clock ms + monotonic ns).
  * RGB camera (Raspberry Pi AI Camera): tools/rgbget/rgbget_pi.py shows it live and, when
    "RGB camera" is ticked, saves images into ~/data/<group>/rgb-<group>/ during the
    same Start..Stop. Both recorders stamp their data on the same kernel clock.
  * Status: recording time, events/s, MB/s, dropped buffers, power (under-voltage flags,
    input voltage when readable), temperature, disk space, Wi-Fi.
  * After Stop: sync-<group>/sync.csv pairs every RGB image with the event data of that moment,
    in the Jetson dashboard's format (see pisync.py).
  * Recordings list with one-click download (one .tar per recording). Folder names follow the
    Jetson: ~/data/<group>/evt-<group>/, rgb-<group>/, sync-<group>/sync.csv, run.json.
  * The page looks like the Jetson's "Wearable sensor recorder" (white), with the RGB images per
    second and image size under "Show settings" in the Record box; logos and colours follow the ImpactLab project
    page (cmu-impactlab.org/projects/dalilsense): ImpactLab logo at the top, CMU-Q, CS and S3D
    logos at the bottom (files in logos/).

Only Python's standard library + numpy + Pillow. Settings can be changed with
environment variables (DALIL_PORT, DALIL_DATA, DALIL_EVTGET, DALIL_FORMAT, DALIL_ERC, DALIL_VIEW_FPS; for the
RGB camera DALIL_RGB=0 to hide it, DALIL_RGB_SIZE, DALIL_RGB_FPS, DALIL_RGB_FORMAT, DALIL_RGB_ROTATE).
"""
import ctypes
import glob
import html
import http.server
import io
import json
import os
import re
import select
import shlex
import shutil
import signal
import socket
import socketserver
import struct
import subprocess
import sys
import tarfile
import threading
import time
import urllib.parse
from pathlib import Path

import numpy as np
from PIL import Image

HOME = Path.home()
HERE = Path(__file__).resolve().parent
PORT = int(os.environ.get("DALIL_PORT", "8080"))
DATA = Path(os.environ.get("DALIL_DATA", HOME / "data"))
EVTGET = os.environ.get("DALIL_EVTGET", str(HOME / "tools/evtget/evtget"))
SETUP = os.environ.get("DALIL_SETUP", str(HOME / "rpi-sensor-drivers/rp5_setup_v4l.sh"))
EVT_DEVICE = os.environ.get("DALIL_EVT_DEVICE", "")      # event camera's /dev/videoN; empty = find it
FORMAT = os.environ.get("DALIL_FORMAT", "evt3")          # camera format: evt3 (default) or evt21
ERC = int(os.environ.get("DALIL_ERC", "2000000"))        # rate cap, events/s (0 = off)
EVT_VIEW = os.environ.get("DALIL_EVT_VIEW", "/dev/shm/dalil_evt_view.bin")   # evtget's picture of the events
STATUS = os.environ.get("DALIL_STATUS", "/dev/shm/dalil_evt_status.json")
W = H = 320
ROTATE = int(os.environ.get("DALIL_ROTATE", "0"))      # live view rotation: 0, 90, 180 or 270 degrees
MIRROR = os.environ.get("DALIL_MIRROR", "0") == "1"     # mirror left-right
VIEW_FPS = os.environ.get("DALIL_VIEW_FPS", "30")       # event pictures per second in the live view
# RGB camera (Raspberry Pi AI Camera), recorded by tools/rgbget/rgbget_pi.py
RGB = os.environ.get("DALIL_RGB", "1") == "1"            # 0 = this device has no RGB camera
RGBGET = os.environ.get("DALIL_RGBGET", str(HERE.parent / "rgbget" / "rgbget_pi.py"))
RGB_SIZE = os.environ.get("DALIL_RGB_SIZE", "1014x760")  # saved image size, until changed on the page
RGB_FPS = os.environ.get("DALIL_RGB_FPS", "4")           # images saved per second, until changed on the page
RGB_SIZES = ("507x380", "1014x760", "2028x1520")         # choices on the page (all the sensor's full 4:3 view)
SYNC_MAX_GAP_MS = int(os.environ.get("DALIL_SYNC_MAX_GAP_MS", "250"))   # as on the Jetson
RGB_FORMAT = os.environ.get("DALIL_RGB_FORMAT", "jpg")   # jpg (default) or png (about 6x larger files)
RGB_ROTATE = os.environ.get("DALIL_RGB_ROTATE", "0")     # 0: upright as mounted (checked on the device); 180 to turn it
RGB_ARGS = os.environ.get("DALIL_RGB_ARGS", "")          # extra rgbget_pi options, e.g. --fake
RGB_PREVIEW = os.environ.get("DALIL_RGB_PREVIEW", "/dev/shm/dalil_rgb_preview.jpg")
RGB_STATUS = os.environ.get("DALIL_RGB_STATUS", "/dev/shm/dalil_rgb_status.json")
SETTINGS = Path(os.environ.get("DALIL_SETTINGS", HOME / ".config" / "dalil" / "dashboard.json"))
LOGOS = HERE / "logos"                                   # ImpactLab and CMU-Q logos for the page (served, so it works offline)

import pisync     # noqa: E402  (sync.csv after each recording)


def now_wall_ms():
    return int(time.time() * 1000)


# ---------------------------------------------------------------- recorder
EVT_DEV = {"path": EVT_DEVICE}
EVT_PAINTS = {"ok": True}        # False: this evtget has no --view (built before the dashboard was updated)
VIEW_OFF_NOTE = "Event live view is off: evtget is older than this dashboard. Rebuild it: cd ~/tools/evtget && make"


def evtget_paints():
    """True if this evtget can paint the live picture (--view). Recording never depends on it."""
    try:
        r = subprocess.run([EVTGET, "--help"], capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return False
    return "--view" in r.stdout + r.stderr


def write_sync(gdir):
    """After Stop: sync-<group>/sync.csv (which event data belongs to each RGB image); result into run.json."""
    try:
        info = pisync.write_sync(gdir, SYNC_MAX_GAP_MS)
    except Exception as e:                               # never let a sync problem touch the recording
        info = {"written": False, "note": "sync failed: %s" % e}
    try:
        run = json.loads((gdir / "run.json").read_text())
        run["sync"] = info
        (gdir / "run.json").write_text(json.dumps(run, indent=2))
    except (OSError, ValueError):
        pass


def find_evt_device():
    """The GenX320's capture node. It is /dev/video0 while it is the only camera; with the RGB camera
    plugged in the numbers can move, so look it up the way rp5_setup_v4l.sh does. Empty = evtget's default."""
    if EVT_DEVICE:
        return EVT_DEVICE
    for media in sorted(glob.glob("/dev/media*")):
        if "genx320" in read_cmd(["media-ctl", "-d", media, "-p"], timeout=5):
            dev = read_cmd(["media-ctl", "-d", media, "-e", "rp1-cfe-csi2_ch0"], timeout=5)
            if dev.startswith("/dev/video"):
                return dev
    return ""


class Recorder:
    """Owns the one evtget process: live-only when idle, recording when started."""

    def __init__(self):
        self.lock = threading.Lock()
        self.proc = None
        self.mode = "off"            # off | live | recording
        self.group = None
        self.started_mono = None
        self.error = ""

    def _spawn(self, args, log_path=None):
        cmd = [EVTGET, "--set-format", FORMAT, "--status", STATUS, "-q"]
        if EVT_PAINTS["ok"]:
            cmd += ["--view", EVT_VIEW, "--view-fps", VIEW_FPS]
        if ERC > 0:
            cmd += ["--erc", str(ERC)]
        if EVT_DEV["path"]:
            cmd += ["-d", EVT_DEV["path"]]
        cmd += args
        log = open(log_path, "ab") if log_path else subprocess.DEVNULL
        return subprocess.Popen(cmd, stdout=log, stderr=log if log_path else subprocess.DEVNULL)

    def _stop_proc(self, timeout):
        p = self.proc
        self.proc = None
        if p and p.poll() is None:
            p.send_signal(signal.SIGINT)                 # evtget closes its files cleanly
            try:
                p.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        return p.returncode if p else None

    def start_live(self):
        with self.lock:
            if self.mode == "recording":
                return
            self._stop_proc(5)
            try:
                os.remove(STATUS)
            except OSError:
                pass
            self.proc = self._spawn(["-l"])
            self.mode = "live"

    def start_recording(self):
        with self.lock:
            if self.mode == "recording":
                return self.group
            click_wall, click_mono = now_wall_ms(), time.monotonic_ns()
            self._stop_proc(5)
            group = time.strftime("g%Y%m%dT%H%M%S", time.localtime(click_wall / 1000))
            gdir = DATA / group
            gdir.mkdir(parents=True, exist_ok=True)
            run = {"group": group, "start_click_wall_ms": click_wall, "start_click_mono_ns": click_mono,
                   "camera_format": FORMAT, "erc_events_per_s": ERC, "recorder": "evtget",
                   "rgb": RGBREC.settings() if RGBREC.will_record() else None}
            (gdir / "run.json").write_text(json.dumps(run, indent=2))
            self.proc = self._spawn(["-o", str(gdir / ("evt-" + group)), "--min-free-gb", "2"], gdir / "evtget.log")
            self.mode, self.group, self.started_mono, self.error = "recording", group, time.monotonic(), ""
            RGBREC.start_recording(gdir)                 # after evtget, so the events never wait for it
            return group

    def stop_recording(self, reason="stop click"):
        with self.lock:
            if self.mode != "recording":
                return None
            click_wall, click_mono = now_wall_ms(), time.monotonic_ns()
            code = self._stop_proc(60)
            rgb_code = RGBREC.stop_recording()
            gdir = DATA / self.group
            try:
                run = json.loads((gdir / "run.json").read_text())
            except (OSError, ValueError):
                run = {}
            run.update({"stop_click_wall_ms": click_wall, "stop_click_mono_ns": click_mono,
                        "stop_reason": reason, "evtget_exit_code": code, "rgbget_exit_code": rgb_code})
            (gdir / "run.json").write_text(json.dumps(run, indent=2))
            group = self.group
            self.mode, self.group, self.started_mono = "off", None, None
        self.start_live()
        RGBREC.start_live()
        threading.Thread(target=write_sync, args=(gdir,), daemon=True).start()
        return group

    def watch(self):
        """Restart the live view if evtget dies; close a recording that ended by itself."""
        while True:
            time.sleep(1)
            p = self.proc
            if p is None or p.poll() is None:
                continue
            if self.mode == "recording":
                self.error = "recording ended by itself (exit %s): see evtget.log" % p.returncode
                self.stop_recording(reason="evtget exited %s" % p.returncode)
            elif self.mode == "live":
                self.error = "live view stopped (exit %s); restarting" % p.returncode
                time.sleep(2)
                self.start_live()


class RgbRecorder:
    """Owns the one rgbget_pi process (RGB camera): live-only when idle, recording when ticked."""

    def __init__(self):
        self.lock = threading.RLock()
        self.proc = None
        self.mode = "off"            # off | live | recording
        self.error = ""
        self.retry_at = 0.0
        self.rec_code = None         # exit code of a recording that ended by itself
        self.want = True             # the "RGB camera" tick box
        self.fps, self.size = RGB_FPS, RGB_SIZE
        try:
            saved = json.loads(SETTINGS.read_text())
            self.want = bool(saved.get("record_rgb", True))
            self.fps = self._check_fps(saved.get("rgb_fps", self.fps))
            self.size = self._check_size(saved.get("rgb_size", self.size))
        except (OSError, ValueError, AttributeError):
            pass

    @staticmethod
    def _check_fps(v):
        try:
            f = float(v)
        except (TypeError, ValueError):
            f = 0
        if not 1 <= f <= 30:
            raise ValueError("images per second must be a number from 1 to 30")
        return "%g" % f

    @staticmethod
    def _check_size(v):
        if v not in RGB_SIZES and v != RGB_SIZE:
            raise ValueError("image size must be one of %s" % ", ".join(RGB_SIZES))
        return v

    def public(self):
        return {"record_rgb": self.want, "rgb_fps": float(self.fps), "rgb_size": self.size}

    def change(self, want=None, fps=None, size=None):
        """Settings from the page; raises ValueError with a sentence for the user. Restarts the live view
        when the picture size changed."""
        with self.lock:
            new_fps = self._check_fps(fps) if fps not in (None, "") else self.fps
            new_size = self._check_size(size) if size not in (None, "") else self.size
            resized = new_size != self.size
            self.fps, self.size = new_fps, new_size
            if want is not None:
                self.want = bool(want)
            try:
                SETTINGS.parent.mkdir(parents=True, exist_ok=True)
                SETTINGS.write_text(json.dumps(self.public()))
            except OSError:
                pass
        if resized:
            self.start_live()

    def available(self):
        return RGB and os.path.exists(RGBGET)

    def will_record(self):
        return self.available() and self.want

    def settings(self):
        return {"recorder": "rgbget_pi", "size": self.size, "save_fps": float(self.fps), "format": RGB_FORMAT,
                "rotate_deg": int(RGB_ROTATE)}

    def _spawn(self, args, log_path=None):
        cmd = [sys.executable, "-u", RGBGET, "--size", self.size, "--save-fps", self.fps, "--format", RGB_FORMAT,
               "--rotate", RGB_ROTATE, "--preview", RGB_PREVIEW, "--status", RGB_STATUS] + shlex.split(RGB_ARGS) + args
        log = open(log_path, "ab") if log_path else subprocess.DEVNULL
        return subprocess.Popen(cmd, stdout=log, stderr=log if log_path else subprocess.DEVNULL)

    def _stop_proc(self, timeout):
        p = self.proc
        self.proc = None
        if p and p.poll() is None:
            p.send_signal(signal.SIGINT)                 # rgbget_pi finishes its files cleanly
            try:
                p.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        return p.returncode if p else None

    def start_live(self):
        with self.lock:
            if not self.available() or self.mode == "recording":
                return
            self._stop_proc(10)
            try:
                os.remove(RGB_STATUS)
            except OSError:
                pass
            self.proc = self._spawn(["-l"])
            self.mode = "live"

    def start_recording(self, gdir):
        with self.lock:
            if not self.will_record():
                return False
            self._stop_proc(10)
            self.proc = self._spawn(["-o", str(gdir / ("rgb-" + gdir.name)), "--min-free-gb", "2"], gdir / "rgbget.log")
            self.mode, self.error, self.rec_code = "recording", "", None
            return True

    def stop_recording(self):
        with self.lock:
            if self.mode != "recording":
                code, self.rec_code = self.rec_code, None
                return code
            code = self._stop_proc(30)
            self.mode = "off"
            return code

    def stop_all(self):
        with self.lock:
            self._stop_proc(10)
            self.mode = "off"

    def watch(self):
        """Bring the RGB live view back if rgbget_pi stops; say why if the camera is missing."""
        while True:
            time.sleep(1)
            with self.lock:
                p = self.proc
                if p is not None and p.poll() is None and self.mode == "live" and self.error \
                        and rgb_status().get("mode") == "live":
                    self.error = ""                      # the camera is back
                if p is not None and p.poll() is not None:
                    self.proc = None
                    missing = p.returncode == 4
                    if self.mode == "recording":
                        self.rec_code = p.returncode
                        self.error = "RGB recording ended by itself (exit %s): see rgbget.log" % p.returncode
                    elif missing:
                        self.error = rgb_status().get("error") or "RGB camera not found"
                    else:
                        self.error = "RGB live view stopped (exit %s); restarting" % p.returncode
                    self.mode = "off"
                    self.retry_at = time.monotonic() + (30 if missing else 3)
                    continue
                retry = self.proc is None and self.mode == "off" and self.available() and time.monotonic() >= self.retry_at
            if retry:
                self.start_live()


REC = Recorder()
RGBREC = RgbRecorder()


# ---------------------------------------------------------------- live view
class FileWatch:
    """Waits for a file that its writer replaces by renaming a finished temporary file onto it.
    On Linux the kernel reports each rename (inotify): nothing is polled and a new frame is picked up
    at once. Elsewhere (the Mac, for tests) the file is checked every 4 ms."""
    IN_MOVED_TO = 0x80

    def __init__(self, path):
        self.path = str(path)
        self.name = os.fsencode(os.path.basename(self.path))
        self.key = None
        self.fd = -1
        try:
            libc = ctypes.CDLL(None, use_errno=True)
            fd = libc.inotify_init1(os.O_CLOEXEC)
            if fd >= 0 and libc.inotify_add_watch(fd, os.fsencode(os.path.dirname(self.path) or "."), self.IN_MOVED_TO) >= 0:
                self.fd = fd
            elif fd >= 0:
                os.close(fd)
        except (OSError, AttributeError):
            pass

    def _wait(self, timeout):
        """Return when the file was renamed into place, or after `timeout` seconds."""
        if self.fd < 0:
            time.sleep(0.004)
            return
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0 or not select.select([self.fd], [], [], left)[0]:
                return
            buf, i, mine = os.read(self.fd, 4096), 0, False
            while i + 16 <= len(buf):                    # struct inotify_event: wd, mask, cookie, len, name[len]
                n = struct.unpack_from("I", buf, i + 12)[0]
                mine = mine or buf[i + 16:i + 16 + n].rstrip(b"\0") == self.name
                i += 16 + n
            if mine:
                return

    def read(self):
        """Wait for the file to be replaced and return its bytes; None if it did not change (after a
        second at most, so a missed report cannot stall the view)."""
        self._wait(1.0)
        try:
            st = os.stat(self.path)
            key = (st.st_ino, st.st_mtime_ns)
            if key == self.key:
                return None
            self.key = key
            with open(self.path, "rb") as f:
                return f.read()
        except OSError:
            return None


class View:
    """The newest frame of one live view: a JPEG and the time the camera took it (seconds on the Pi's
    CLOCK_MONOTONIC, the clock of both recorders). Stream handlers wait on `cond` for the next one."""

    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg = b""
        self.t = 0.0
        self.count = 0

    def put(self, jpeg, t):
        with self.cond:
            self.jpeg, self.t, self.count = jpeg, t, self.count + 1
            self.cond.notify_all()


class EventView(View):
    """Event camera. evtget paints the picture (--view: 32-byte header, then one byte per pixel) and replaces
    a RAM file VIEW_FPS times a second; here it is only turned (ROTATE, MIRROR) and made into a JPEG."""

    def __init__(self):
        super().__init__()
        self.events_in_view = 0

    def run(self):
        self.put(self._encode(np.full((H, W), 128, np.uint8)), time.monotonic())
        watch = FileWatch(EVT_VIEW)
        while True:
            data = watch.read()
            if not data or len(data) < 32 or data[:4] != b"EVV1":
                continue
            w, h, mono_ns, events = struct.unpack_from("<HHQI", data, 4)
            if not w * h or len(data) < 32 + w * h:
                continue
            self.events_in_view = events
            self.put(self._encode(np.frombuffer(data, np.uint8, w * h, 32).reshape(h, w)), mono_ns / 1e9)

    @staticmethod
    def _encode(img):
        img = np.rot90(img, -(ROTATE // 90) % 4)
        if MIRROR:
            img = img[:, ::-1]
        img = np.ascontiguousarray(img)
        out = io.BytesIO()
        Image.fromarray(img).save(out, "JPEG", quality=70)
        return out.getvalue()


VIEW = EventView()


class RgbView(View):
    """RGB camera. rgbget_pi replaces a small JPEG in a RAM file at every camera frame; the frame's time is in
    the JPEG's first comment ("t_mono_ns=...")."""

    def __init__(self, path):
        super().__init__()
        self.path = path

    def run(self):
        watch = FileWatch(self.path)
        while True:
            data = watch.read()
            if not data or data[:2] != b"\xff\xd8":
                continue
            m = re.match(rb"\xff\xd8\xff\xfe..t_mono_ns=(\d+)", data[:64], re.S)
            self.put(data, int(m.group(1)) / 1e9 if m else time.monotonic())


RGBVIEW = RgbView(RGB_PREVIEW)


# ---------------------------------------------------------------- status
def read_cmd(cmd, timeout=2):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout).stdout.strip()
    except (OSError, subprocess.TimeoutExpired):
        return ""


THROTTLE_BITS = {0: "under-voltage now", 1: "CPU speed capped", 2: "throttled now", 3: "temperature limit now",
                 16: "under-voltage happened", 17: "speed cap happened", 18: "throttling happened",
                 19: "temperature limit happened"}


UV_SEEN = {"now": False, "ever": False}


def rpi_volt_alarm():
    """Pi 5 'rpi_volt' sensor: 1 while the supply is under-voltage. Readable without root."""
    for name_file in glob.glob("/sys/class/hwmon/hwmon*/name"):
        try:
            if Path(name_file).read_text().strip() == "rpi_volt":
                return Path(name_file).with_name("in0_lcrit_alarm").read_text().strip() == "1"
        except OSError:
            pass
    return None


def power_status():
    """Under-voltage from rpi_volt (always readable); flags + input voltage from vcgencmd when allowed
    (needs read access to /dev/vcio)."""
    alarm = rpi_volt_alarm()
    if alarm is not None:
        UV_SEEN["now"] = alarm
        UV_SEEN["ever"] = UV_SEEN["ever"] or alarm
    raw, flags = "", []
    m = re.search(r"throttled=0x([0-9a-fA-F]+)", read_cmd(["vcgencmd", "get_throttled"]))
    if m:
        raw = m.group(1)
        v = int(raw, 16)
        flags = [txt for bit, txt in THROTTLE_BITS.items() if v >> bit & 1]
    elif alarm is not None:
        flags = (["under-voltage now"] if UV_SEEN["now"] else []) + \
                (["under-voltage happened"] if UV_SEEN["ever"] and not UV_SEEN["now"] else [])
    volts = None
    m = re.search(r"EXT5V_V volt\(\d+\)=([\d.]+)V", read_cmd(["vcgencmd", "pmic_read_adc", "EXT5V_V"]))
    if m:
        volts = float(m.group(1))
    return {"throttled": ("0x" + raw) if raw else None, "flags": flags, "input_volts": volts,
            "readable": bool(raw) or alarm is not None}


def system_status():
    temp = None
    try:
        temp = int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000
    except (OSError, ValueError):
        pass
    du = shutil.disk_usage(DATA if DATA.exists() else HOME)
    ssid = ""
    for line in read_cmd(["nmcli", "-t", "-f", "active,ssid", "dev", "wifi"]).splitlines():
        if line.startswith("yes:"):
            ssid = line[4:]
    ips = read_cmd(["hostname", "-I"]).split()
    return {"temp_c": temp, "disk_free_gb": round(du.free / 1e9, 1), "wifi": ssid, "ip": ips[0] if ips else ""}


def evt_status():
    try:
        return json.loads(Path(STATUS).read_text())
    except (OSError, ValueError):
        return {}


def rgb_status():
    try:
        return json.loads(Path(RGB_STATUS).read_text())
    except (OSError, ValueError):
        return {}


def read_json(path):
    try:
        v = json.loads(Path(path).read_text())
        return v if isinstance(v, dict) else {}
    except (OSError, ValueError):
        return {}


def dir_stats(d):
    n = size = 0
    try:
        for f in d.iterdir():
            if f.is_file():
                n, size = n + 1, size + f.stat().st_size
    except OSError:
        pass
    return n, size


def groups():
    return sorted((g for g in DATA.glob("g*") if g.is_dir()), reverse=True) if DATA.exists() else []


def recordings():
    """One row per sensor folder (evt-<group>, rgb-<group>, sync-<group>), newest recording first."""
    out = []
    for g in groups():
        run = read_json(g / "run.json")
        active = REC.mode == "recording" and REC.group == g.name
        start, stop = run.get("start_click_wall_ms"), run.get("stop_click_wall_ms")
        base = {"group": g.name, "started_ms": start, "finished_ms": stop}
        clicks_s = (stop - start) / 1000 if start and stop else None
        for sensor in ("evt", "rgb"):
            d = pisync.sensor_dir(g, sensor)
            if d is None:
                continue
            r = read_json(d / "run.json")
            if sensor == "rgb" and r.get("frames_saved") is not None:      # thousands of images: don't walk them
                files, size = r["frames_saved"] + 2, (r.get("mb_written") or 0) * 1e6
                dropped = r.get("frames_dropped_queue_full") or 0
            elif sensor == "rgb" and active:
                q = rgb_status()
                files, size, dropped = q.get("saved"), (q.get("mb_written") or 0) * 1e6, q.get("dropped") or 0
            else:
                files, size = dir_stats(d)
                dropped = (r.get("buffers_dropped_by_driver") or 0) + (r.get("buffers_dropped_queue_full") or 0)
            state = "recording" if active else ("done" if r else "stopped early (no summary)")
            if dropped:
                state += ", %d dropped" % dropped
            out.append(dict(base, name="%s-%s" % (sensor, g.name), duration_s=r.get("duration_s") or clicks_s,
                            files=files, size_mb=round(size / 1e6, 1), state=state))
        sync = run.get("sync") or {}
        if sync.get("written"):
            n, size = dir_stats(g / ("sync-" + g.name))
            out.append(dict(base, name="sync-" + g.name, duration_s=None, files=n, size_mb=round(size / 1e6, 2),
                            state="%s of %s images paired" % (sync.get("paired"), sync.get("rows"))))
    return out


# ---------------------------------------------------------------- web
PAGE = """<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>DalilSENSE Pi recorder</title>
<style>
/* same layout as the Jetson's "Wearable sensor recorder" page. Only four colours, nothing in between (no tints,
   no opacity): white #ffffff (background), gray #4d4d4d (all text, lines), green #377e22 (Start, live, links),
   red #de1a1a (Stop, recording, warnings). Text contrast on white (WCAG 2.2): gray 8.5:1 (AAA), green 5.0:1 and
   red 4.9:1 (AA), white on green 5.0:1 and on red 4.9:1 (AA). Colour never carries a state alone: each state is
   also written. Text levels differ by size and weight, not by lighter grays (which would lose contrast). Lines and fills are
   quiet, Notion-like: the palette gray made transparent (--line, --fill), never a new hue, and never under text
   so far that it drops below 4.5:1 (tags: green 4.6:1, red 4.5:1, gray 7.7:1).
   Fonts installed on the device only (Avenir Next on Apple devices), works offline */
body{font-family:"Avenir Next",Avenir,-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,Ubuntu,"Helvetica Neue",Arial,sans-serif;
 max-width:1100px;margin:0 auto;padding:0 1em 2em;color:#4d4d4d;line-height:1.5;background:#fff;
 --line:rgba(77,77,77,.12);--line-strong:rgba(77,77,77,.3);--fill:rgba(77,77,77,.04);--fill-hover:rgba(77,77,77,.07)}
:focus-visible{outline:2px solid #377e22;outline-offset:2px}
a{color:#377e22;text-underline-offset:2px}
input[type=checkbox]{accent-color:#377e22}
[hidden]{display:none!important}
h2{font-size:1.3em;font-weight:650;letter-spacing:-.01em;line-height:1.25;margin:1.8em 0 .55em;color:#4d4d4d}
.topbar+h2{margin-top:.7em}
h3{font-size:.95em;color:#4d4d4d;font-weight:600;margin:1em 0 .3em}
section{margin-bottom:1.5em}
label{display:inline-flex;gap:.4em;align-items:center}
input,select,button{font:inherit;padding:.25em .5em;border-radius:6px}
input,select{border:1px solid var(--line-strong);background:#fff;color:#4d4d4d}
button{cursor:pointer}
button[disabled],#btn-start[disabled],#btn-stop[disabled]{background:var(--fill-hover);color:#4d4d4d;cursor:not-allowed}
code,#sessions td:first-child{font-family:ui-monospace,Menlo,Consolas,monospace;font-size:.9em}
.topbar{position:sticky;top:0;z-index:10;display:flex;align-items:center;justify-content:space-between;gap:.5em 1em;
 flex-wrap:wrap;margin:0 -1em 1em;padding:.8em 1em .7em;background:#fff;border-bottom:1px solid var(--line)}
.topbar h1{font-size:1.15em;margin:0;white-space:nowrap;font-weight:500;color:#4d4d4d}
.brand{display:flex;align-items:center;gap:.8em}
.brand-logo{display:block;height:40px;width:auto}
.brand h1{border-left:1px solid var(--line);padding-left:.8em}
.pills{display:flex;align-items:center;gap:.4em .6em;flex-wrap:wrap;justify-content:flex-end}
.pill{display:inline-flex;align-items:center;height:2.1em;font-weight:600;font-size:.82em;line-height:1;padding:0 .75em;border:0;border-radius:4px;
 text-box:trim-both cap alphabetic;   /* centre the letters themselves, not the font's line box (Avenir sits high) */
 background:rgba(77,77,77,.06);color:#4d4d4d;white-space:nowrap}
.pill.rec{color:#fff;background:#de1a1a}
.pill.live{color:#377e22;background:rgba(55,126,34,.07)}
.pill.warn{color:#de1a1a;background:rgba(222,26,26,.05)}
/* the recorder's state: first, larger, with a dot, so it is found before anything else */
#p-state{gap:.45em;font-size:.95em;padding:0 .8em;margin-right:.4em;font-variant-numeric:tabular-nums}
/* Wi-Fi, power and temperature: light green while all is well (a warning turns them red) */
#p-wifi:not(.warn):not(.rec),#p-power:not(.warn):not(.rec),#p-temp:not(.warn):not(.rec){background:rgba(55,126,34,.1)}
#p-state::before{content:"";width:.55em;height:.55em;border-radius:50%;background:currentColor;flex:none}
@media(max-width:640px){.topbar{padding:.6em 1em .55em}.brand{width:100%}.brand-logo{height:32px}.topbar h1{font-size:1.05em}
 .pills{width:100%;justify-content:flex-start}.pill{font-size:.78em;padding:.3em .7em}}
.intro{color:#4d4d4d;margin:0 0 1.2em;font-size:.92em}
.muted{color:#4d4d4d}
#control-bar{padding:.7em .9em;background:var(--fill);border:1px solid var(--line);border-radius:8px}
.step{font-weight:500;color:#4d4d4d;margin:-.25em 0 .6em}
.control-row{display:flex;flex-wrap:wrap;gap:.8em;align-items:center}
.svc-toggle{font-weight:bold;color:#4d4d4d}
#btn-start,#btn-stop{min-height:44px;padding:0 1.3em;font-weight:600}
#btn-start{background:#377e22;color:#fff;border:0}
#btn-stop{background:#de1a1a;color:#fff;border:0}
#banner{color:#de1a1a;font-weight:600;padding:.5em .7em;border-radius:6px;margin:.6em 0 0;background:rgba(222,26,26,.05)}
.feeds{display:grid;grid-template-columns:3fr 4fr;gap:.8em;align-items:start}   /* 1:1 next to 4:3 = the same height */
.feeds:has(#card-rgb[hidden]){grid-template-columns:minmax(0,560px)}
@media(max-width:640px){.feeds{grid-template-columns:1fr}}
.feed-card{margin:0;padding:.6em;background:var(--fill);border:1px solid var(--line);border-radius:8px}
.feed-card figcaption{display:flex;justify-content:space-between;align-items:center;gap:.5em;font-weight:600;font-size:.95em;color:#4d4d4d;margin-bottom:.5em}
.feed-card img,.feed-card canvas{display:block;width:100%;border-radius:6px;background:var(--fill-hover)}
#feed-evt{aspect-ratio:1;image-rendering:pixelated}
#feed-rgb{aspect-ratio:4/3}
.feed-note{font-size:.85em;color:#4d4d4d;margin:.4em 0 0;min-height:1.3em}
.st{font-size:.85em;font-weight:600;padding:.2em .6em;border-radius:4px;color:#4d4d4d;background:rgba(77,77,77,.07)}
.st.running{color:#fff;background:#de1a1a}.st.live{color:#377e22;background:linear-gradient(rgba(55,126,34,.07),rgba(55,126,34,.07)) #fff}   /* tint over white, not over the card, so it stays above 4.5:1 */
.feed-placeholder{color:#4d4d4d;margin:0;padding:2.5em .5em;text-align:center;background:var(--fill-hover);border-radius:6px}
/* the settings decide what the next recording saves, so they sit in the Record box, under the sensors */
#sensor-settings{margin-top:.7em;padding-top:.6em;border-top:1px solid var(--line)}
#sensor-settings>summary{cursor:pointer;color:#4d4d4d;min-height:28px;display:list-item}
#sensor-settings>:last-child{margin-bottom:0}
.svc-config{display:flex;flex-wrap:wrap;gap:.6em 1em;align-items:center;color:#4d4d4d;margin-top:.2em}
#set-fps{width:4.5em}
.hint{font-size:.85em;color:#4d4d4d;margin:.3em 0 0}
/* recordings table, Notion-like: white sheet, faint grid, header on a light gray band, a firmer line between runs */
table{border-collapse:separate;border-spacing:0;width:100%;background:#fff;border:1px solid var(--line);border-radius:8px;overflow:hidden}
th,td{padding:.5em .6em;text-align:left;vertical-align:middle}
#sessions{font-size:.92em}
th+th,td+td{border-left:1px solid var(--line)}
thead th{background:rgba(77,77,77,.06);color:#4d4d4d;font-weight:600;font-size:.86em}
tbody td{border-top:1px solid var(--line)}
tbody tr.run td{border-top-color:rgba(77,77,77,.28)}   /* a run = its evt, rgb and sync rows */
tbody tr:hover td{background:var(--fill)}
#sessions .num{text-align:right}
.table-wrap{overflow-x:auto;border-radius:8px}#sessions td{white-space:nowrap}
.tag{display:inline-flex;align-items:center;height:1.75em;padding:0 .55em;border-radius:4px;font-size:.86em;font-weight:600;line-height:1;
 text-box:trim-both cap alphabetic;color:#4d4d4d;background:linear-gradient(rgba(77,77,77,.07),rgba(77,77,77,.07)) #fff}
/* tints painted over white, not over the row, so the letters stay above 4.5:1 also when a row is hovered */
.tag.ok{color:#377e22;background:linear-gradient(rgba(55,126,34,.07),rgba(55,126,34,.07)) #fff}
.tag.warn{color:#de1a1a;background:linear-gradient(rgba(222,26,26,.05),rgba(222,26,26,.05)) #fff}
.tag.rec{color:#fff;background:#de1a1a}
.sessions-bar{margin:.3em 0 .6em}
.dl-latest{display:inline-block;background:#377e22;color:#fff;border:0;padding:.3em .8em;border-radius:6px;
 text-decoration:none;font-size:.9em}
.dl-latest:hover{background:#4d4d4d}
.partners{display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:1.2em 2em;margin-top:2.5em;
 padding:1.4em .2em;border-top:1px solid var(--line);border-bottom:1px solid var(--line)}
.partners img{display:block;height:30px;width:auto;max-width:100%}
.partners .logo-cs{height:48px}.partners .logo-s3d{height:38px}   /* same visual size: the logos have different shapes */
@media(max-width:640px){.partners{justify-content:center}.partners img{height:24px}.partners .logo-cs{height:40px}.partners .logo-s3d{height:30px}}
</style></head><body>
<header class="topbar"><div class="brand"><img class="brand-logo" src="/logos/impactlab.png" alt="ImpactLab" width="158" height="40"><h1>DalilSENSE Pi recorder</h1></div>
<div class="pills">
<div id="p-state" class="pill" role="status">Checking cameras&hellip;</div>
<div id="p-wifi" class="pill" title="Wi-Fi network the Pi is on, and its address there">Wi-Fi: checking&hellip;</div>
<div id="p-power" class="pill" title="Power supply: under-voltage warnings and input voltage">Power: checking&hellip;</div>
<div id="p-temp" class="pill" title="Processor temperature">&hellip;</div>
<div id="p-disk" class="pill" title="Free space for recordings">&hellip;</div>
</div></header>

<h2>Record</h2>
<p class="step" id="step">Choose sensors, then press Start recording</p>
<section id="control-bar">
<div class="control-row">
<label class="svc-toggle" title="The event camera is always recorded"><input type="checkbox" checked disabled> Event camera</label>
<label class="svc-toggle" id="rgb-toggle" hidden><input type="checkbox" id="sel-rgb"> RGB camera</label>
<button id="btn-start" type="button">Start recording</button>
<button id="btn-stop" type="button" disabled hidden>Stop recording</button>
<span id="rec-time" class="muted"></span>
</div>
<p id="banner" hidden></p>
<details id="sensor-settings">
<summary id="set-summary">Show settings</summary>
<div id="rgb-settings" hidden>
<h3>RGB camera</h3>
<form class="svc-config" onsubmit="return false">
<label>Images saved per second <input id="set-fps" type="number" min="1" max="30" step="1"></label>
<label>Image size <select id="set-size">
<option value="507x380">507 &times; 380 (small files)</option>
<option value="1014x760">1014 &times; 760 (default)</option>
<option value="2028x1520">2028 &times; 1520 (most detail, large files)</option>
</select></label>
<span id="set-msg" class="muted"></span>
</form>
<p class="hint">The camera itself always runs at 30 frames per second; this sets how many of them are saved (1 to 30). A change applies to the next recording and cannot be made while recording.</p>
</div>
<h3>Event camera</h3>
<p class="hint">The event camera has no frames per second: it reports every brightness change as it happens, up to <span id="erc">&hellip;</span> events per second. After each recording, <code>sync.csv</code> lists for every RGB image the event data recorded at that moment.</p>
</details>
</section>

<section id="live-views">
<h2>Live view</h2>
<div class="feeds">
<figure class="feed-card">
<figcaption>Event camera <span id="st-evt" class="st">&hellip;</span></figcaption>
<canvas id="feed-evt" role="img" aria-label="event camera live view"></canvas>
<p id="note-evt" class="feed-note"></p>
</figure>
<figure class="feed-card" id="card-rgb" hidden>
<figcaption>RGB camera <span id="st-rgb" class="st">&hellip;</span></figcaption>
<canvas id="feed-rgb" role="img" aria-label="RGB camera live view" hidden></canvas>
<p id="ph-rgb" class="feed-placeholder">not running</p>
<p id="note-rgb" class="feed-note"></p>
</figure>
</div>
</section>

<section>
<h2>Recordings</h2>
<p class="intro">Each sensor's data from one Start is stored as its own row (evt-&hellip;, rgb-&hellip;, sync-&hellip;); rows from the same Start share the same time and download together.</p>
<div class="sessions-bar"><a id="dl-latest" class="dl-latest" href="/download/latest.tar" hidden>&#x2B07;&#xFE0E; Download latest run</a></div>
<div class="table-wrap">
<table id="sessions"><thead><tr><th>Recording</th><th>Started</th><th>Finished</th><th class="num">Duration</th><th class="num">Files</th><th class="num">Size</th><th>State</th><th><span hidden>Download</span></th></tr></thead><tbody></tbody></table>
</div>
<p id="sessions-empty" class="muted" hidden>No recordings yet. Press Start recording to make the first one.</p>
</section>

<footer class="partners">
<img src="/logos/cmu-qatar.webp" alt="Carnegie Mellon University Qatar">
<img class="logo-cs" src="/logos/cs-cmu-qatar.webp" alt="Computer Science, Carnegie Mellon University in Qatar">
<img class="logo-s3d" src="/logos/s3d.png" alt="Software and Societal Systems Department">
</footer>

<script>
const $=id=>document.getElementById(id);let recording=false,lastSet='';
// Live views. Every frame comes with the time the camera took it (the Pi's clock). Frames wait a moment
// (LIVE.delay) and are drawn on a steady clock, so uneven arrival over Wi-Fi does not show; both views use
// the same clock, so they stay in step. LIVE.base = smallest (arrival time - camera time) seen = the fastest trip.
const OLD=!(window.ReadableStream&&window.createImageBitmap&&window.AbortController);   // then: plain MJPEG in an <img>
const LIVE={base:null,delay:.12,last:0,views:{}};
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
function mkView(name,id){const v={name,el:$(id),on:false,q:[],late:[],shown:0,fps:0,ctl:null,ctx:null,seen:0};LIVE.views[name]=v;
 if(OLD){const im=document.createElement('img');im.id=id;im.alt=v.el.getAttribute('aria-label');im.hidden=v.el.hidden;v.el.replaceWith(im);v.el=im;}
 else{v.ctx=v.el.getContext('2d');pump(v);}}
function setView(name,on){const v=LIVE.views[name];if(v.on===on)return;v.on=on;
 if(OLD){if(on)v.el.src='/stream/'+name+'?'+Date.now();else v.el.removeAttribute('src');}
 else if(!on&&v.ctl)v.ctl.abort();}
function drop(v){for(const f of v.q)f.bmp.close();v.q=[];v.late=[];}
function arrive(v,t,a,bmp){const d=a-t;   // t: camera time, a: arrival time (both seconds, different clocks)
 LIVE.base=LIVE.base===null?d:Math.min(d,LIVE.base+Math.min(1,a-LIVE.last)*5e-4);LIVE.last=a;   // creeps up 0.5 ms/s: follows clock drift
 v.late.push(d-LIVE.base);if(v.late.length>150)v.late.shift();
 v.q.push({t,bmp});while(v.q.length>90)v.q.shift().bmp.close();}
async function pump(v){for(;;){
 if(!v.on||document.hidden){await sleep(250);continue;}
 v.ctl=new AbortController();v.seen=performance.now();   // seen: when data last came (ms)
 if(!Object.values(LIVE.views).some(o=>o!==v&&o.on&&performance.now()-o.seen<3000))LIVE.base=null;   // no view running: the Pi's clock may have restarted
 try{const r=await fetch('/frames/'+v.name,{signal:v.ctl.signal,cache:'no-store'});if(!r.ok)throw 0;
  const rd=r.body.getReader();let buf=new Uint8Array(0);
  for(;;){const {done,value}=await rd.read();if(done)break;const a=performance.now()/1000;v.seen=a*1000;
   const nb=new Uint8Array(buf.length+value.length);nb.set(buf);nb.set(value,buf.length);buf=nb;
   while(buf.length>=12){const dv=new DataView(buf.buffer,buf.byteOffset,12),t=dv.getFloat64(0,true),n=dv.getUint32(8,true);
    if(buf.length<12+n)break;
    const jpg=buf.slice(12,12+n);buf=buf.subarray(12+n);
    if(n)arrive(v,t,a,await createImageBitmap(new Blob([jpg],{type:'image/jpeg'})));}}
 }catch(x){}
 drop(v);await sleep(1000);}}
function draw(){const T=LIVE.base===null?-1:performance.now()/1000-LIVE.base-LIVE.delay;   // camera time to show now
 for(const v of Object.values(LIVE.views)){let f=null;
  while(v.q.length&&v.q[0].t<=T){if(f)f.bmp.close();f=v.q.shift();}
  if(f){const c=v.el;if(c.width!==f.bmp.width||c.height!==f.bmp.height){c.width=f.bmp.width;c.height=f.bmp.height;}
   v.ctx.drawImage(f.bmp,0,0);f.bmp.close();v.shown++;}}
 requestAnimationFrame(draw);}
function tune(){let want=0;   // once a second: frames shown per second; delay = how late frames arrive (95 % of them) + 40 ms
 for(const v of Object.values(LIVE.views)){v.fps=v.shown;v.shown=0;
  if(v.on&&v.ctl&&performance.now()-v.seen>5000)v.ctl.abort();   // silent for 5 s (the server sends something every 2 s): connect again
  const l=v.late.filter(x=>x<.5).sort((x,y)=>x-y);   // half a second late is a break in the link, not unevenness
  if(l.length>20)want=Math.max(want,l[Math.floor(l.length*.95)]);}
 if(want){want=Math.min(.5,want+.04);LIVE.delay=want>LIVE.delay?want:LIVE.delay+(want-LIVE.delay)*.1;}}
function viewNote(name){const v=LIVE.views[name];return OLD||!v.on?'':' · view '+v.fps+'/s, buffer '+Math.round(LIVE.delay*1000)+' ms';}
mkView('event','feed-evt');mkView('rgb','feed-rgb');setView('event',true);
if(!OLD){requestAnimationFrame(draw);setInterval(tune,1000);
 document.addEventListener('visibilitychange',()=>{if(document.hidden)for(const v of Object.values(LIVE.views))if(v.ctl)v.ctl.abort();});}   // nobody looking: stop the streams
function esc(t){return String(t??'').replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));}
function fmtS(s){if(s==null)return'';s=Math.round(s);const h=Math.floor(s/3600),m=Math.floor(s%3600/60);
 return (h?h+':'+String(m).padStart(2,'0'):m)+':'+String(s%60).padStart(2,'0');}
function fmtT(ms){if(!ms)return'';const d=new Date(ms),p=n=>String(n).padStart(2,'0');
 return d.getFullYear()+'-'+p(d.getMonth()+1)+'-'+p(d.getDate())+' '+p(d.getHours())+':'+p(d.getMinutes())+':'+p(d.getSeconds());}
function pill(id,text,cls){const e=$(id);e.textContent=text;e.hidden=!text;e.className='pill'+(cls?' '+cls:'');}   // no text: no pill
function stat(id,text,cls){const e=$(id);e.textContent=text;e.className='st'+(cls?' '+cls:'');}
async function post(u){try{return await fetch(u,{method:'POST'});}catch(x){return {ok:false,json:async()=>({})};}}
$('btn-start').onclick=async()=>{$('btn-start').disabled=true;await post('/api/start');await poll();loadRecs();};
$('btn-stop').onclick=async()=>{$('btn-stop').disabled=true;pill('p-state','Stopping…','warn');await post('/api/stop');await poll();loadRecs();setTimeout(loadRecs,4000);};
async function saveSettings(){const q=new URLSearchParams({record_rgb:$('sel-rgb').checked?1:0,rgb_fps:$('set-fps').value,rgb_size:$('set-size').value});
 const r=await post('/api/settings?'+q);let m='saved';if(!r.ok){m='not saved';try{m=(await r.json()).error||m;}catch(x){}}
 $('set-msg').textContent=m;lastSet='';poll();}
['sel-rgb','set-fps','set-size'].forEach(i=>$(i).onchange=saveSettings);
function showSettings(s,rgbOk){const key=JSON.stringify(s)+rgbOk+recording;if(key===lastSet)return;lastSet=key;
 $('sel-rgb').checked=s.record_rgb&&rgbOk;$('sel-rgb').disabled=recording||!rgbOk;
 $('set-fps').value=s.rgb_fps;$('set-size').value=s.rgb_size;$('set-fps').disabled=$('set-size').disabled=recording;
 $('set-summary').textContent=rgbOk?('Show settings (RGB: '+s.rgb_fps+' images/s at '+s.rgb_size.replace('x',' × ')+')'):'Show settings';}
async function poll(){let s;try{s=await (await fetch('/api/status')).json();}catch(x){pill('p-state','No connection','warn');return;}
 recording=s.mode==='recording';const r=s.rgb,e=s.evt||{},q=r.status||{};
 pill('p-state',recording?('Recording '+fmtS(s.elapsed_s)):(s.mode==='live'?'':'Event camera off'),recording?'rec':(s.mode==='live'?'live':'warn'));
 const p=s.power;pill('p-power',p.readable?('Power: '+(p.input_volts?p.input_volts.toFixed(2)+' V ':'')+(p.flags.length?p.flags.join(', '):'ok')):'Power: unknown',
  !p.readable?'warn':(p.flags.some(f=>f.includes('now'))?'rec':(p.flags.length?'warn':'')));
 pill('p-temp',s.sys.temp_c!=null?s.sys.temp_c.toFixed(0)+' °C':'temp ?',s.sys.temp_c>=80?'warn':'');
 pill('p-wifi','Wi-Fi: '+(s.sys.wifi||'?')+(s.sys.ip?' · '+s.sys.ip:''),s.sys.wifi?'':'warn');
 pill('p-disk',s.sys.disk_free_gb+' GB free',s.sys.disk_free_gb<5?'warn':'');
 $('btn-start').disabled=recording;$('btn-stop').disabled=!recording;$('btn-start').hidden=recording;$('btn-stop').hidden=!recording;   // one button, in one place
 $('step').textContent=recording?'Recording. Press Stop recording to finish and save it.':'Choose sensors, then press Start recording';
 $('rec-time').textContent=recording?('recording '+s.group):'';
 const errs=[s.error,s.view_error,r.available&&r.mode!=='off'?r.error:''].filter(Boolean);$('banner').hidden=!errs.length;$('banner').textContent=errs.join(' · ');
 stat('st-evt',recording?'Recording':(s.mode==='live'?'Live':'Off'),recording?'running':(s.mode==='live'?'live':''));
 $('note-evt').textContent=e.events_per_s!=null?((e.events_per_s/1e6).toFixed(2)+' M events/s'+(recording?(' · '+e.mb_per_s.toFixed(1)+' MB/s · '+e.mb_written.toFixed(0)+' MB · dropped '+(e.dropped+e.queue_full)):(' · '+e.format))+viewNote('event')):'waiting for the camera…';
 $('card-rgb').hidden=$('rgb-toggle').hidden=$('rgb-settings').hidden=!r.available;
 if(r.available){const on=r.mode!=='off',im=LIVE.views.rgb.el;im.hidden=!on;$('ph-rgb').hidden=on;setView('rgb',on);
  if(q.size)im.style.aspectRatio=q.size[0]+'/'+q.size[1];
  stat('st-rgb',r.mode==='recording'?'Recording':(r.mode==='live'?(recording?'Live, not recorded':'Live'):'Off'),r.mode==='recording'?'running':(r.mode==='live'?'live':''));
  const exp=q.exposure_ms!=null?' · exposure '+q.exposure_ms.toFixed(1)+' ms':'';
  $('note-rgb').textContent=(r.mode==='recording'?((q.saved??0)+' images · '+(q.save_fps??'')+'/s · '+(q.mb_written??0).toFixed(0)+' MB · dropped '+(q.dropped??0)+exp):
   (r.mode==='live'?((q.size?q.size[0]+' × '+q.size[1]:'')+exp):''))+(on?viewNote('rgb'):'');
  $('ph-rgb').textContent=r.error||'not running';}
 showSettings(s.settings,r.available);$('erc').textContent=s.erc>0?(s.erc/1e6)+' million':'an unlimited number of';}
function stateTag(t){t=String(t??'');   // done: green; recording: solid red; stopped early or dropped data: red; sync counts: gray
 const c=t==='done'?'ok':(t==='recording'?'rec':(/stopped|dropped|failed/.test(t)?'warn':''));return '<span class="tag'+(c?' '+c:'')+'">'+esc(t)+'</span>';}
async function loadRecs(){let r;try{r=await (await fetch('/api/recordings')).json();}catch(x){return;}
 $('sessions-empty').hidden=r.length>0;$('dl-latest').hidden=!r.some(x=>x.state!=='recording');
 $('sessions').querySelector('tbody').innerHTML=r.map((x,i)=>{const first=!i||r[i-1].group!==x.group;   // rows of one run share a group
  return '<tr'+(first?' class="run"':'')+'><td>'+esc(x.name)+'</td><td>'+fmtT(x.started_ms)+'</td><td>'+(fmtT(x.finished_ms).slice(0,10)===fmtT(x.started_ms).slice(0,10)?fmtT(x.finished_ms).slice(11):fmtT(x.finished_ms))+'</td><td class="num">'+fmtS(x.duration_s)+'</td><td class="num">'+(x.files??'')+'</td><td class="num">'+(x.size_mb??'')+' MB</td><td>'+stateTag(x.state)+'</td><td>'+
  (x.state==='recording'||!first?'':'<a href="/download/'+encodeURIComponent(x.group)+'.tar">Download</a>')+'</td></tr>';}).join('');}
setInterval(poll,1000);setInterval(loadRecs,10000);poll();loadRecs();
</script></body></html>"""


class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json"):
        if isinstance(body, (dict, list)):
            body = json.dumps(body).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            return self._send(200, PAGE, "text/html; charset=utf-8")
        if self.path == "/api/status":
            el = time.monotonic() - REC.started_mono if REC.started_mono else None
            return self._send(200, {"mode": REC.mode, "group": REC.group, "elapsed_s": el, "error": REC.error,
                                    "evt": evt_status(), "power": power_status(), "sys": system_status(),
                                    "events_in_view": VIEW.events_in_view,
                                    "view_error": "" if EVT_PAINTS["ok"] else VIEW_OFF_NOTE,
                                    "settings": RGBREC.public(), "erc": ERC,
                                    "rgb": {"available": RGBREC.available(), "want": RGBREC.want, "mode": RGBREC.mode,
                                            "error": RGBREC.error,
                                            "status": rgb_status() if RGBREC.mode != "off" else {}}})
        if self.path == "/api/recordings":
            return self._send(200, recordings())
        m = re.fullmatch(r"/logos/([a-z0-9-]+)\.(png|webp)", self.path)
        if m and (LOGOS / (m.group(1) + "." + m.group(2))).is_file():
            return self._send(200, (LOGOS / (m.group(1) + "." + m.group(2))).read_bytes(), "image/" + m.group(2))
        if self.path == "/frames/event":                   # the page's player: frames with their time
            return self._frames(VIEW)
        if self.path == "/frames/rgb":
            return self._frames(RGBVIEW)
        if self.path.split("?")[0] == "/stream/event":      # plain MJPEG, for a browser too old for the player
            return self._stream(VIEW)
        if self.path.split("?")[0] == "/stream/rgb":
            return self._stream(RGBVIEW)
        if self.path == "/download/latest.tar":
            done = [g.name for g in groups() if not (REC.mode == "recording" and REC.group == g.name)]
            return self._download(done[0]) if done else self._send(404, {"error": "no recordings yet"})
        m = re.fullmatch(r"/download/(g[0-9T]+Z?)\.tar", self.path)
        if m:
            return self._download(m.group(1))
        return self._send(404, {"error": "not found"})

    def do_POST(self):
        if self.path == "/api/start":
            return self._send(200, {"group": REC.start_recording()})
        if self.path == "/api/stop":
            return self._send(200, {"group": REC.stop_recording()})
        url = urllib.parse.urlsplit(self.path)
        if url.path == "/api/settings":
            if REC.mode == "recording":
                return self._send(409, {"error": "stop the recording first"})
            q = {k: v[0] for k, v in urllib.parse.parse_qs(url.query).items()}
            try:
                RGBREC.change(want=(q["record_rgb"] == "1") if "record_rgb" in q else None,
                              fps=q.get("rgb_fps"), size=q.get("rgb_size"))
            except ValueError as e:
                return self._send(400, {"error": str(e)})
            return self._send(200, RGBREC.public())
        return self._send(404, {"error": "not found"})

    def _open_stream(self, ctype):
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Connection", "close")
        self.end_headers()
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)   # each frame leaves at once
        self.connection.settimeout(15)                                          # a viewer that vanished

    def _frames(self, view):
        """A live view for the page's player. Each frame: its time (8 bytes, float64, seconds on the Pi's
        monotonic clock), the JPEG's length (4 bytes), the JPEG; little-endian. Length 0 = nothing new
        for 2 s (keeps the connection checked). One write per frame; a slow viewer just misses frames."""
        self._open_stream("application/octet-stream")
        seen = 0
        try:
            while True:
                with view.cond:                       # wait for a newer frame; never queue old ones
                    new = view.cond.wait_for(lambda: view.count != seen, timeout=2.0)
                    jpg, t, seen = view.jpeg, view.t, view.count
                self.wfile.write(struct.pack("<dI", t, len(jpg)) + jpg if new and jpg else struct.pack("<dI", 0.0, 0))
        except OSError:                               # viewer gone (also a timed-out or reset connection)
            pass
        self.close_connection = True

    def _stream(self, view):
        self._open_stream("multipart/x-mixed-replace; boundary=f")
        seen = 0
        try:
            while True:
                with view.cond:                       # wait for a newer frame; never queue old ones
                    view.cond.wait_for(lambda: view.count != seen, timeout=2.0)
                    jpg, seen = view.jpeg, view.count
                if not jpg:
                    continue
                self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n%s\r\n" % (len(jpg), jpg))
        except OSError:
            pass
        self.close_connection = True

    def _download(self, group):
        gdir = DATA / group
        if not gdir.is_dir() or (REC.mode == "recording" and REC.group == group):
            return self._send(409 if gdir.is_dir() else 404, {"error": "recording in progress" if gdir.is_dir() else "no such recording"})
        self.send_response(200)
        self.send_header("Content-Type", "application/x-tar")
        self.send_header("Content-Disposition", 'attachment; filename="%s.tar"' % html.escape(group))
        self.send_header("Connection", "close")
        self.end_headers()
        try:
            with tarfile.open(fileobj=self.wfile, mode="w|") as tar:
                tar.add(str(gdir), arcname=group)
        except (BrokenPipeError, ConnectionResetError):
            pass
        self.close_connection = True


class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    DATA.mkdir(parents=True, exist_ok=True)
    if os.path.exists(SETUP):
        subprocess.run([SETUP], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
    EVT_DEV["path"] = find_evt_device()
    EVT_PAINTS["ok"] = evtget_paints()
    if not EVT_PAINTS["ok"]:
        print(VIEW_OFF_NOTE, flush=True)
    threading.Thread(target=VIEW.run, daemon=True).start()
    threading.Thread(target=REC.watch, daemon=True).start()
    threading.Thread(target=RGBVIEW.run, daemon=True).start()
    threading.Thread(target=RGBREC.watch, daemon=True).start()
    REC.start_live()
    RGBREC.start_live()

    def shutdown(*_):
        REC.stop_recording(reason="dashboard stopped")
        REC._stop_proc(5)
        RGBREC.stop_all()
        os._exit(0)

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    print("DalilSENSE dashboard on port %d (data in %s, event camera %s format %s, RGB camera %s)" % (
        PORT, DATA, EVT_DEV["path"] or "/dev/video0 (default)", FORMAT, ("%s at %s images/s" % (RGBREC.size, RGBREC.fps)) if RGBREC.available() else "off"), flush=True)
    Server(("0.0.0.0", PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
