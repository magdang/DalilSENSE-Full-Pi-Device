#!/usr/bin/env python3
"""DalilSENSE Pi 5 dashboard: record the event camera (and, if ticked, the RGB and thermal cameras) and
watch them live from a phone.

    python3 ~/tools/dashboard/dashboard.py          # then open http://<pi-address>:8080

What it does
  * Live view of the event and RGB cameras, about 30 frames a second (works also while recording). evtget paints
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
  * Thermal cameras (three MLX90640 behind a mux, wired as on the Jetson): tools/mlxget/mlxget_pi shows
    them live, side by side and turned upright, and, when "Thermal cameras" is ticked, saves their
    images into ~/data/<group>/thermal-<group>/ in the Jetson's files. If one camera is missing, the
    others go on and the page says which one it is. Without the program (not built) the page has no
    thermal part.
  * Status: recording time, events/s, MB/s, dropped buffers, power (under-voltage flags,
    input voltage when readable), temperature, disk space, Wi-Fi.
  * After Stop: sync-<group>/sync.csv pairs every RGB image with the event data and the thermal images
    of that moment, in the Jetson dashboard's format (see pisync.py).
  * A recording can be given a name on the page ("Name" / "Rename" in the list). The name is kept in
    <group>/run.json ("name"), shown in the list and put into the download's file name
    (<group>_<name>.tar). Folder names never change, so the data keeps the Jetson's layout.
  * Recordings list with one-click download (one .tar per recording). Folder names follow the
    Jetson: ~/data/<group>/evt-<group>/, rgb-<group>/, thermal-<group>/, sync-<group>/sync.csv, run.json.
  * Camera settings on the page ("Show settings" in the Record box), no code to change: for the event
    camera the rate cap, the six biases, the data format and the live view's rotation; for the RGB
    camera images per second, size, file format, exposure, white balance, the picture's look and object
    detection (run by the AI Camera's own chip; the page draws the boxes, the Pi draws nothing); for the
    thermal cameras the mux ports, the file format and the live view's rotation.
    A change is kept on the Pi (~/.config/dalil/dashboard.json), restarts that camera's live view so it
    shows at once, and is written into every recording: <group>/run.json ("settings"), the event
    recorder's run.json (the values read back from the camera) and the RGB recorder's run.json.
  * The page looks like the Jetson's "Wearable sensor recorder" (white), with the RGB images per
    second and image size under "Show settings" in the Record box; logos and colours follow the ImpactLab project
    page (cmu-impactlab.org/projects/dalilsense): ImpactLab logo at the top, CMU-Q, CS and S3D
    logos at the bottom (files in logos/).

Only Python's standard library + numpy + Pillow. Settings can be changed with
environment variables (DALIL_PORT, DALIL_DATA, DALIL_EVTGET; DALIL_RGB=0 or DALIL_THERMAL=0 to hide
the RGB or the thermal cameras). The camera settings' first values can be given the same way
(DALIL_FORMAT, DALIL_ERC, DALIL_VIEW_FPS, DALIL_ROTATE, DALIL_MIRROR, DALIL_RGB_SIZE, DALIL_RGB_FPS,
DALIL_RGB_FORMAT, DALIL_RGB_ROTATE, DALIL_THERMAL_PORTS, DALIL_THERMAL_ROTATE); what is chosen on the
page replaces them.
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
# The camera settings below (to SETTINGS) are only the first values: the page changes them (class Settings)
FORMAT = os.environ.get("DALIL_FORMAT", "evt3")          # camera format: evt3 (default), evt21 or evt2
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
DETECT_DIR = Path(os.environ.get("DALIL_DETECT_DIR", "/usr/share/imx500-models"))   # the AI Camera's ready-made models
RGB_PREVIEW = os.environ.get("DALIL_RGB_PREVIEW", "/dev/shm/dalil_rgb_preview.jpg")
RGB_STATUS = os.environ.get("DALIL_RGB_STATUS", "/dev/shm/dalil_rgb_status.json")
# Thermal cameras (MLX90640 behind a TCA9548A mux, as on the Jetson), recorded by tools/mlxget/mlxget_pi
THERMAL = os.environ.get("DALIL_THERMAL", "1") == "1"    # 0 = this device has no thermal cameras
MLXGET = os.environ.get("DALIL_MLXGET", str(HERE.parent / "mlxget" / "mlxget_pi"))
THERMAL_PORTS = os.environ.get("DALIL_THERMAL_PORTS", "2,5,4")      # mux ports from left to right (the Jetson's: 2, 5, 4)
THERMAL_ROTATE = os.environ.get("DALIL_THERMAL_ROTATE", "90")       # live view only: the head holds the boards upright
THERMAL_VIEW = os.environ.get("DALIL_THERMAL_VIEW", "/dev/shm/dalil_thermal_view.bin")
THERMAL_STATUS = os.environ.get("DALIL_THERMAL_STATUS", "/dev/shm/dalil_thermal_status.json")
SETTINGS = Path(os.environ.get("DALIL_SETTINGS", HOME / ".config" / "dalil" / "dashboard.json"))
LOGOS = HERE / "logos"                                   # ImpactLab and CMU-Q logos for the page (served, so it works offline)

import pisync     # noqa: E402  (sync.csv after each recording)


def now_wall_ms():
    return int(time.time() * 1000)


# ---------------------------------------------------------------- settings
# The event camera's biases: name, lowest, highest, default, as noted in tools/evtget/README.md. When the
# camera can be asked (v4l2-ctl on the Pi), its own numbers replace these (Settings.ask_camera).
EVT_BIASES = (("bias_diff_on", 24, 78, 25), ("bias_diff_off", 19, 127, 28), ("bias_refr", 0, 127, 10),
              ("bias_hpf", 0, 127, 40), ("bias_fo", 19, 50, 34), ("bias_diff", 41, 51, 51))
AWB_MODES = ("auto", "incandescent", "tungsten", "fluorescent", "indoor", "daylight", "cloudy", "manual")


def detect_models():
    """Object-detection models the AI Camera can run by itself, finished on its own chip so the Pi does no
    picture work: the "_pp" files of the imx500-models package, without those that still need work on the
    Pi. With the test pattern (--fake) there is one made-up model."""
    found = sorted(f.name for f in DETECT_DIR.glob("*_pp.rpk")
                   if re.search(r"ssd|efficientdet", f.name) and not re.search(r"nanodet|yolo", f.name))
    return (["fake"] if "--fake" in RGB_ARGS else []) + found


def _first(value, choices, fallback):
    return value if value in choices else fallback


def mux_ports(text):
    """"2,5,4" or "2 5 4" -> "2,5,4"; ValueError if these are not different numbers from 0 to 7."""
    ports = [t for t in re.split(r"[,\s]+", str(text)) if t]
    if not ports or len(set(ports)) != len(ports) or not all(re.fullmatch("[0-7]", t) for t in ports):
        raise ValueError("mux ports must be different numbers from 0 to 7, from the left camera to the right one, like 2,5,4")
    return ",".join(ports)


def _spec():
    """Every setting of the page: kind, default, range or choices, the words used in an error, and which
    camera's live view must restart to show a change ("evt", "rgb", "thermal" or none)."""
    def num(name, default, lo, hi, cam, kind="num"):
        return {"kind": kind, "default": default, "lo": lo, "hi": hi, "name": name, "cam": cam}

    def pick(name, default, choices, cam):
        return {"kind": "choice", "default": default, "choices": tuple(choices), "name": name, "cam": cam}

    def flag(name, default, cam):
        return {"kind": "bool", "default": default, "name": name, "cam": cam}

    try:
        fps = min(max(float(RGB_FPS), 1.0), 30.0)
    except ValueError:
        fps = 4.0
    try:
        view_fps = min(max(int(float(VIEW_FPS)), 5), 60)
    except ValueError:
        view_fps = 30
    sizes = RGB_SIZES if RGB_SIZE in RGB_SIZES else RGB_SIZES + (RGB_SIZE,)
    sp = {
        "record_rgb": flag("RGB camera", True, None),
        # RGB camera: what is saved
        "rgb_fps": num("images per second", fps, 1, 30, None),
        "rgb_size": pick("image size", RGB_SIZE, sizes, "rgb"),
        "rgb_format": pick("file format", _first(RGB_FORMAT, ("jpg", "png"), "jpg"), ("jpg", "png"), None),
        "rgb_quality": num("JPEG quality", 90, 50, 100, None, "int"),
        "rgb_rotate": pick("rotation", _first(RGB_ROTATE, ("0", "180"), "0"), ("0", "180"), "rgb"),
        "rgb_view_fps": num("RGB live view pictures per second", 30, 5, 30, "rgb", "int"),   # view only, not the files
        # RGB camera: exposure
        "rgb_exposure": pick("exposure", "auto", ("auto", "manual"), "rgb"),
        "rgb_exposure_mode": pick("automatic exposure", "short", ("short", "normal"), "rgb"),
        "rgb_ev": num("exposure compensation", 0.0, -4, 4, "rgb"),
        "rgb_exposure_ms": num("exposure time", 8.0, 0.05, 35, "rgb"),
        "rgb_gain": num("gain", 2.0, 1, 32, "rgb"),
        # RGB camera: colour and look
        "rgb_awb": pick("white balance", "auto", AWB_MODES, "rgb"),
        "rgb_red_gain": num("red gain", 1.5, 0.1, 8, "rgb"),
        "rgb_blue_gain": num("blue gain", 1.5, 0.1, 8, "rgb"),
        "rgb_brightness": num("brightness", 0.0, -1, 1, "rgb"),
        "rgb_contrast": num("contrast", 1.0, 0, 4, "rgb"),
        "rgb_saturation": num("saturation", 1.0, 0, 4, "rgb"),
        "rgb_sharpness": num("sharpness", 1.0, 0, 8, "rgb"),
        # RGB camera: object detection on the camera's own chip (off unless chosen)
        "rgb_detect": pick("object detection", "off", ["off"] + detect_models(), "rgb"),
        "rgb_detect_min": num("lowest confidence", 0.5, 0.05, 0.95, "rgb"),
        "rgb_detect_max": num("most objects per image", 10, 1, 20, "rgb", "int"),
        "rgb_detect_show": flag("show detections in the live view", True, None),
        # event camera
        "evt_erc": num("rate cap", max(0, ERC), 0, 200_000_000, "evt", "int"),
        "evt_format": pick("data format", _first(FORMAT, ("evt3", "evt21", "evt2"), "evt3"), ("evt3", "evt21", "evt2"), "evt"),
        "evt_view_rotate": pick("live view rotation", _first(str(ROTATE), ("0", "90", "180", "270"), "0"),
                                ("0", "90", "180", "270"), None),
        "evt_view_mirror": flag("live view mirror", MIRROR, None),
        "evt_view_fps": num("live view pictures per second", view_fps, 5, 60, "evt", "int"),
    }
    # thermal cameras
    try:
        ports = mux_ports(THERMAL_PORTS)
    except ValueError:
        ports = "2,5,4"
    sp["record_thermal"] = flag("thermal cameras", True, None)
    sp["thermal_ports"] = {"kind": "ports", "default": ports, "name": "mux ports", "cam": "thermal"}
    sp["thermal_format"] = pick("file format", "json", ("json", "tif"), None)
    sp["thermal_rotate"] = pick("live view rotation", _first(THERMAL_ROTATE, ("0", "90", "180", "270"), "90"),
                                ("0", "90", "180", "270"), None)
    for name, lo, hi, default in EVT_BIASES:
        sp["evt_" + name] = num(name, default, lo, hi, "evt", "int")
    # region of interest: one window; the driver wants left + width and top + height at most 319
    sp["evt_roi"] = pick("region of interest", "off", ("off", "inside", "outside"), "evt")
    sp["evt_roi_x"] = num("window left", 80, 0, W - 2, "evt", "int")
    sp["evt_roi_y"] = num("window top", 80, 0, H - 2, "evt", "int")
    sp["evt_roi_w"] = num("window width", 160, 1, W - 1, "evt", "int")
    sp["evt_roi_h"] = num("window height", 160, 1, H - 1, "evt", "int")
    return sp


class Settings:
    """The camera settings chosen on the page. Kept in SETTINGS (a small JSON file) so they survive a restart;
    every recording gets a copy in its run.json."""

    def __init__(self):
        self.lock = threading.Lock()
        self.spec = _spec()
        self.v = {k: sp["default"] for k, sp in self.spec.items()}
        self.limits_from = "the project's notes"       # or "the camera", once it could be asked
        try:
            saved = json.loads(SETTINGS.read_text())
        except (OSError, ValueError):
            saved = {}
        for k, val in (saved.items() if isinstance(saved, dict) else ()):
            try:
                self.v[k] = self.check(k, val)
            except (ValueError, KeyError):
                pass                                    # a value from an older version: keep the default

    def check(self, k, val):
        """The value in its proper type, or ValueError with a sentence for the user."""
        sp = self.spec[k]
        if sp["kind"] == "bool":
            return val in (True, 1, "1", "true", "on")
        if sp["kind"] == "ports":
            return mux_ports(val)
        if sp["kind"] == "choice":
            if str(val) not in sp["choices"]:
                raise ValueError("%s must be one of %s" % (sp["name"], ", ".join(sp["choices"])))
            return str(val)
        try:
            f = float(val)
        except (TypeError, ValueError):
            f = float("nan")
        if not sp["lo"] <= f <= sp["hi"]:               # also false for "not a number"
            raise ValueError("%s must be a number from %g to %g" % (sp["name"], sp["lo"], sp["hi"]))
        if sp["kind"] == "int":
            if f != int(f):
                raise ValueError("%s must be a whole number" % sp["name"])
            return int(f)
        return f

    def get(self):
        with self.lock:
            return dict(self.v)

    def __getitem__(self, k):
        return self.v[k]

    def public_spec(self):
        return {k: ({"lo": sp["lo"], "hi": sp["hi"], "default": sp["default"]} if "lo" in sp else
                    {"default": sp["default"], "choices": sp.get("choices")})
                for k, sp in self.spec.items()}

    def _save(self):
        try:
            SETTINGS.parent.mkdir(parents=True, exist_ok=True)
            tmp = SETTINGS.with_name(SETTINGS.name + ".tmp")
            tmp.write_text(json.dumps(self.v, indent=1))
            os.replace(tmp, SETTINGS)
        except OSError:
            pass

    def change(self, asked, reset=None):
        """Values from the page ({key: text}); reset = "evt", "rgb" or "thermal" puts that camera back to its defaults.
        Nothing changes if one value is wrong (ValueError). Returns the cameras whose live view must restart."""
        new = {}
        if reset in ("evt", "rgb", "thermal"):
            new.update({k: sp["default"] for k, sp in self.spec.items() if k.startswith(reset + "_")})
        for k, val in asked.items():
            if k not in self.spec:
                raise ValueError("unknown setting: %s" % k)
            new[k] = self.check(k, val)
        after = dict(self.v, **new)
        if after["evt_roi_x"] + after["evt_roi_w"] > W - 1 or after["evt_roi_y"] + after["evt_roi_h"] > H - 1:
            raise ValueError("the window does not fit: left + width and top + height can be at most %d" % (W - 1))
        with self.lock:
            changed = {k for k, val in new.items() if self.v[k] != val}
            self.v.update(new)
            if changed:
                self._save()
        return {self.spec[k]["cam"] for k in changed} - {None}

    def ask_camera(self):
        """Take the biases' and the rate cap's ranges and defaults from the event camera itself. Without
        v4l2-ctl or the camera (the Mac, a test) the project's notes stay."""
        ctl = {}
        for dev in sorted(glob.glob("/dev/v4l-subdev*")):
            text = read_cmd(["v4l2-ctl", "-d", dev, "-l"], timeout=5)
            if "evt_format" in text:
                for m in re.finditer(r"^\s*(\w+)\s+0x[0-9a-f]+\s+\(\w+\)\s*:(.*)$", text, re.M):
                    ctl[m.group(1)] = {a: int(b) for a, b in re.findall(r"(min|max|default)=(-?\d+)", m.group(2))}
                break
        seen = False
        with self.lock:
            for name, key in [(b[0], "evt_" + b[0]) for b in EVT_BIASES] + [("erc_rate", "evt_erc")]:
                c = ctl.get(name) or {}
                if not ("min" in c and "max" in c and c["min"] < c["max"]):
                    continue
                seen = True
                sp = self.spec[key]
                if key == "evt_erc":
                    sp["hi"] = c["max"]                 # 0 stays allowed (no cap); the default stays the project's
                else:
                    sp["lo"], sp["hi"] = c["min"], c["max"]
                    if "default" in c and c["min"] <= c["default"] <= c["max"]:
                        if self.v[key] == sp["default"]:
                            self.v[key] = c["default"]
                        sp["default"] = c["default"]
                self.v[key] = int(min(max(self.v[key], sp["lo"]), sp["hi"]))
            if seen:
                self.limits_from = "the camera"
        return seen


# ---------------------------------------------------------------- recorder
EVT_DEV = {"path": EVT_DEVICE}
EVT_PAINTS = {"ok": True}        # False: this evtget has no --view (built before the dashboard was updated)
VIEW_OFF_NOTE = "Event live view is off: evtget is older than this dashboard. Rebuild it: cd ~/tools/evtget && make"


EVT_ROI = {"ok": True}           # False: this evtget has no --roi (built before the settings were added)
ROI_OFF_NOTE = "Region of interest is not used: evtget is older than this dashboard. Rebuild it: cd ~/tools/evtget && make"


def evtget_can():
    """What this evtget can do, from its --help: paint the live picture (--view), set a region of interest
    (--roi). Recording never depends on either."""
    try:
        r = subprocess.run([EVTGET, "--help"], capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return False, False
    return "--view" in r.stdout + r.stderr, "--roi" in r.stdout + r.stderr


def write_sync(gdir):
    """After Stop: sync-<group>/sync.csv (which event data belongs to each RGB image); result into run.json."""
    try:
        info = pisync.write_sync(gdir, SYNC_MAX_GAP_MS)
    except Exception as e:                               # never let a sync problem touch the recording
        info = {"written": False, "note": "sync failed: %s" % e}
    with RUN_JSON:
        try:
            run = json.loads((gdir / "run.json").read_text())
            run["sync"] = info
            (gdir / "run.json").write_text(json.dumps(run, indent=2))
        except (OSError, ValueError):
            pass


RUN_JSON = threading.Lock()      # one writer of a finished recording's run.json at a time (sync result, name)
NAME_OK = re.compile(r"[A-Za-z0-9][A-Za-z0-9 ._-]{0,39}")


def rename_recording(group, name):
    """Give a finished recording a name (or take it away with an empty one). The name lives in the
    recording's run.json; no folder is renamed. Returns the name kept; ValueError has a sentence for the user."""
    gdir = DATA / group
    if not re.fullmatch(r"g[0-9T]+Z?", group) or not gdir.is_dir():
        raise ValueError("no such recording")
    if REC.mode == "recording" and REC.group == group:
        raise ValueError("this recording is still running: name it after Stop")
    name = " ".join(name.split())
    if name and not NAME_OK.fullmatch(name):
        raise ValueError("a name has 1 to 40 letters, digits, spaces, dots, dashes or underscores, and starts with a letter or digit")
    with RUN_JSON:
        run = read_json(gdir / "run.json")
        run.setdefault("group", group)
        if name:
            run["name"] = name
        else:
            run.pop("name", None)
        tmp = gdir / "run.json.tmp"
        tmp.write_text(json.dumps(run, indent=2))
        os.replace(tmp, gdir / "run.json")
    return name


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
        c = CFG.get()
        cmd = [EVTGET, "--set-format", c["evt_format"], "--status", STATUS, "-q", "--erc", str(c["evt_erc"])]
        for name, _lo, _hi, _default in EVT_BIASES:      # always all six: the camera keeps a bias until the Pi restarts
            cmd += ["--ctrl", "%s=%d" % (name, c["evt_" + name])]
        if EVT_ROI["ok"]:                                # always sent: the camera keeps a window until the Pi restarts
            cmd += ["--roi", "off" if c["evt_roi"] == "off" else "%d,%d,%d,%d" % tuple(c["evt_roi_" + a] for a in "xywh")]
            if c["evt_roi"] == "outside":
                cmd += ["--roni"]
        if EVT_PAINTS["ok"]:
            cmd += ["--view", EVT_VIEW, "--view-fps", str(c["evt_view_fps"])]
        if EVT_DEV["path"]:
            cmd += ["-d", EVT_DEV["path"]]
        cmd += args
        if log_path:
            log = open(log_path, "ab")
        else:                                            # live view: keep what evtget says, to show why it stopped
            log = open(LIVE_LOG, "wb")
        try:
            return subprocess.Popen(cmd, stdout=log, stderr=log)
        finally:
            log.close()

    @staticmethod
    def _why():
        """evtget's last error line from the live view's log, as a sentence for the page."""
        try:
            lines = [ln.strip() for ln in Path(LIVE_LOG).read_text(errors="replace").splitlines() if ln.strip()]
        except OSError:
            return ""
        errs = [ln for ln in lines if ln.startswith("error")]
        return (errs or lines or [""])[-1][:200]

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
            c = CFG.get()
            run = {"group": group, "start_click_wall_ms": click_wall, "start_click_mono_ns": click_mono,
                   "camera_format": c["evt_format"], "erc_events_per_s": c["evt_erc"], "recorder": "evtget",
                   "event_camera": {"data_format": c["evt_format"], "rate_cap_events_per_s": c["evt_erc"],
                                    "biases": {b[0]: c["evt_" + b[0]] for b in EVT_BIASES},
                                    "region_of_interest": None if c["evt_roi"] == "off" or not EVT_ROI["ok"] else {
                                        "keeps_events": c["evt_roi"] + " the window", "left": c["evt_roi_x"],
                                        "top": c["evt_roi_y"], "width": c["evt_roi_w"], "height": c["evt_roi_h"]},
                                    "ranges_from": CFG.limits_from},
                   "rgb": RGBREC.settings() if RGBREC.will_record() else None,
                   "thermal": THERMREC.settings() if THERMREC.will_record() else None,
                   "settings": c,                        # everything chosen on the page for this recording
                   "settings_note": "settings = the page's values at Start. What the cameras really used: "
                                    "evt-<group>/run.json camera_controls (read back from the event camera) and "
                                    "rgb-<group>/run.json picture, controls_sent, camera_reported. Thermal cameras found: "
                                    "thermal-<group>/run.json cameras."}
            (gdir / "run.json").write_text(json.dumps(run, indent=2))
            self.proc = self._spawn(["-o", str(gdir / ("evt-" + group)), "--min-free-gb", "2"], gdir / "evtget.log")
            self.mode, self.group, self.started_mono, self.error = "recording", group, time.monotonic(), ""
            RGBREC.start_recording(gdir)                 # after evtget, so the events never wait for it
            THERMREC.start_recording(gdir)
            return group

    def stop_recording(self, reason="stop click"):
        with self.lock:
            if self.mode != "recording":
                return None
            click_wall, click_mono = now_wall_ms(), time.monotonic_ns()
            code = self._stop_proc(60)
            rgb_code = RGBREC.stop_recording()
            thermal_code = THERMREC.stop_recording()
            gdir = DATA / self.group
            try:
                run = json.loads((gdir / "run.json").read_text())
            except (OSError, ValueError):
                run = {}
            run.update({"stop_click_wall_ms": click_wall, "stop_click_mono_ns": click_mono,
                        "stop_reason": reason, "evtget_exit_code": code, "rgbget_exit_code": rgb_code,
                        "mlxget_exit_code": thermal_code})
            (gdir / "run.json").write_text(json.dumps(run, indent=2))
            group = self.group
            self.mode, self.group, self.started_mono = "off", None, None
        self.start_live()
        RGBREC.start_live()
        THERMREC.start_live()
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
                why = self._why()
                self.error = "live view stopped (exit %s)%s; restarting" % (p.returncode, ": " + why if why else "")
                time.sleep(2)
                self.start_live()


class SideRecorder:
    """Owns the one recorder process of a camera that records next to the event camera: live-only when idle,
    recording when ticked. The class of each camera says which program it is and how to call it."""
    SENSOR = NAME = LOG = STATUS = WANT = ""             # folder name, name in messages, log file, status file, setting

    def __init__(self):
        self.lock = threading.RLock()
        self.proc = None
        self.mode = "off"            # off | live | recording
        self.error = ""
        self.retry_at = 0.0
        self.rec_code = None         # exit code of a recording that ended by itself

    def available(self):
        raise NotImplementedError

    def command(self):
        raise NotImplementedError

    def will_record(self):
        return self.available() and CFG[self.WANT]

    def status(self):
        return read_json(self.STATUS)

    def _spawn(self, args, log_path=None):
        log = open(log_path, "ab") if log_path else subprocess.DEVNULL
        try:
            return subprocess.Popen(self.command() + args, stdout=log, stderr=log)
        finally:
            if log_path:
                log.close()

    def _stop_proc(self, timeout):
        p = self.proc
        self.proc = None
        if p and p.poll() is None:
            p.send_signal(signal.SIGINT)                 # the recorder finishes its files cleanly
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
                os.remove(self.STATUS)
            except OSError:
                pass
            self.proc = self._spawn(["-l"])
            self.mode = "live"

    def start_recording(self, gdir):
        with self.lock:
            if not self.will_record():
                return False
            self._stop_proc(10)
            self.proc = self._spawn(["-o", str(gdir / ("%s-%s" % (self.SENSOR, gdir.name))), "--min-free-gb", "2"], gdir / self.LOG)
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
        """The dashboard is closing: stop, and keep watch() from bringing the live view back."""
        with self.lock:
            self.retry_at = float("inf")
            self._stop_proc(10)
            self.mode = "off"

    def watch(self):
        """Bring the live view back if the recorder stops; say why if the camera is missing."""
        while True:
            time.sleep(1)
            with self.lock:
                p = self.proc
                if p is not None and p.poll() is None and self.mode == "live" and self.error \
                        and self.status().get("mode") == "live":
                    self.error = ""                      # the camera is back
                if p is not None and p.poll() is not None:
                    self.proc = None
                    missing = p.returncode == 4
                    why = self.status().get("error") or ""
                    if self.mode == "recording":
                        self.rec_code = p.returncode
                        self.error = "%s recording ended by itself (exit %s): %s" % (self.NAME, p.returncode, why or "see " + self.LOG)
                    elif missing:
                        self.error = why or "%s camera not found" % self.NAME
                    else:
                        self.error = "%s live view stopped (exit %s); restarting" % (self.NAME, p.returncode)
                    self.mode = "off"
                    self.retry_at = time.monotonic() + (30 if missing else 3)
                    continue
                retry = self.proc is None and self.mode == "off" and self.available() and time.monotonic() >= self.retry_at
            if retry:
                self.start_live()


class RgbRecorder(SideRecorder):
    """The RGB camera: rgbget_pi."""
    SENSOR, NAME, LOG, STATUS, WANT = "rgb", "RGB", "rgbget.log", RGB_STATUS, "record_rgb"

    def available(self):
        return RGB and os.path.exists(RGBGET)

    def settings(self):
        c = CFG.get()
        manual = c["rgb_exposure"] == "manual"
        return {"recorder": "rgbget_pi", "size": c["rgb_size"], "save_fps": c["rgb_fps"], "format": c["rgb_format"],
                "jpeg_quality": c["rgb_quality"] if c["rgb_format"] == "jpg" else None,
                "rotate_deg": int(c["rgb_rotate"]), "exposure": c["rgb_exposure"],
                "exposure_mode": None if manual else c["rgb_exposure_mode"],
                "exposure_compensation_ev": None if manual else c["rgb_ev"],
                "exposure_ms": c["rgb_exposure_ms"] if manual else None, "gain": c["rgb_gain"] if manual else None,
                "white_balance": c["rgb_awb"],
                "red_gain": c["rgb_red_gain"] if c["rgb_awb"] == "manual" else None,
                "blue_gain": c["rgb_blue_gain"] if c["rgb_awb"] == "manual" else None,
                "brightness": c["rgb_brightness"], "contrast": c["rgb_contrast"],
                "saturation": c["rgb_saturation"], "sharpness": c["rgb_sharpness"],
                "object_detection": None if c["rgb_detect"] == "off" else {
                    "model": c["rgb_detect"], "min_score": c["rgb_detect_min"], "max_objects_per_image": c["rgb_detect_max"]}}

    def command(self):
        c = CFG.get()
        cmd = [sys.executable, "-u", RGBGET, "--size", c["rgb_size"], "--save-fps", "%g" % c["rgb_fps"],
               "--format", c["rgb_format"], "--quality", str(c["rgb_quality"]), "--rotate", c["rgb_rotate"],
               "--exposure", c["rgb_exposure_mode"], "--awb", c["rgb_awb"],
               "--red-gain=%g" % c["rgb_red_gain"], "--blue-gain=%g" % c["rgb_blue_gain"],
               "--brightness=%g" % c["rgb_brightness"], "--contrast=%g" % c["rgb_contrast"],
               "--saturation=%g" % c["rgb_saturation"], "--sharpness=%g" % c["rgb_sharpness"]]
        if c["rgb_exposure"] == "manual":
            cmd += ["--exposure-ms=%g" % c["rgb_exposure_ms"], "--gain=%g" % c["rgb_gain"]]
        else:
            cmd += ["--ev=%g" % c["rgb_ev"]]
        if c["rgb_detect"] != "off":
            cmd += ["--detect", c["rgb_detect"] if c["rgb_detect"] == "fake" else str(DETECT_DIR / c["rgb_detect"]),
                    "--detect-min=%g" % c["rgb_detect_min"], "--detect-max=%d" % c["rgb_detect_max"]]
        return cmd + ["--preview", RGB_PREVIEW, "--preview-fps", str(c["rgb_view_fps"]), "--status", RGB_STATUS] + shlex.split(RGB_ARGS)


class ThermalRecorder(SideRecorder):
    """The thermal cameras behind the mux: mlxget_pi."""
    SENSOR, NAME, LOG, STATUS, WANT = "thermal", "Thermal", "mlxget.log", THERMAL_STATUS, "record_thermal"

    def available(self):
        return THERMAL and os.path.exists(MLXGET)

    def settings(self):
        c = CFG.get()
        return {"recorder": "mlxget_pi", "mux_ports_left_to_right": [int(p) for p in c["thermal_ports"].split(",")],
                "images_per_s": 4, "format": c["thermal_format"]}

    def command(self):
        c = CFG.get()
        return [MLXGET, "--ports", c["thermal_ports"], "--format", c["thermal_format"], "--view", THERMAL_VIEW, "--status", THERMAL_STATUS]


CFG = Settings()
LIVE_LOG = STATUS + ".log"       # what evtget printed in the live view (why it stopped, if it did)
REC = Recorder()
RGBREC = RgbRecorder()
THERMREC = ThermalRecorder()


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
    a RAM file some 30 times a second; here it is only turned (the page's rotation and mirror) and made into a JPEG."""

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
        img = np.rot90(img, -(int(CFG["evt_view_rotate"]) // 90) % 4)
        if CFG["evt_view_mirror"]:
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


class ThermalView(View):
    """Thermal cameras. mlxget_pi replaces a RAM file after every round (--view: a 32-byte header, then per camera
    12 bytes and 32 x 24 painted pixels). Here they are turned upright, enlarged and put side by side, from left to
    right; a camera without an image keeps its place as a gray tile."""
    SCALE, GAP, GRAY = 10, 8, (230, 230, 230)

    def run(self):
        watch = FileWatch(THERMAL_VIEW)
        while True:
            data = watch.read()
            if not data or len(data) < 32 or data[:4] != b"THV1":
                continue
            n, w, h, _, mono_ns = struct.unpack_from("<HHHHQ", data, 4)
            if n and len(data) >= 32 + n * (12 + w * h * 3):
                self.put(self._encode(data, n, w, h), mono_ns / 1e9)

    def _encode(self, data, n, w, h):
        quarter = int(CFG["thermal_rotate"]) // 90
        tw, th = (h * self.SCALE, w * self.SCALE) if quarter % 2 else (w * self.SCALE, h * self.SCALE)
        out = Image.new("RGB", (n * tw + (n - 1) * self.GAP, th), "white")
        for k in range(n):
            at = 32 + k * (12 + w * h * 3)
            tile = Image.new("RGB", (tw, th), self.GRAY)
            if data[at + 1] == 1:
                px = np.rot90(np.frombuffer(data, np.uint8, w * h * 3, at + 12).reshape(h, w, 3), -quarter % 4)
                tile = Image.fromarray(np.ascontiguousarray(px)).resize((tw, th), Image.BICUBIC)
            out.paste(tile, (k * (tw + self.GAP), 0))
        jpeg = io.BytesIO()
        out.save(jpeg, "JPEG", quality=80)
        return jpeg.getvalue()


THERMALVIEW = ThermalView()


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
    """One row per sensor folder (evt-, rgb-, thermal-, sync-<group>), newest recording first."""
    out = []
    for g in groups():
        run = read_json(g / "run.json")
        active = REC.mode == "recording" and REC.group == g.name
        start, stop = run.get("start_click_wall_ms"), run.get("stop_click_wall_ms")
        base = {"group": g.name, "label": run.get("name") or "", "started_ms": start, "finished_ms": stop}
        clicks_s = (stop - start) / 1000 if start and stop else None
        for sensor, side in (("evt", None), ("rgb", RGBREC), ("thermal", THERMREC)):
            d = pisync.sensor_dir(g, sensor)
            if d is None:
                continue
            r = read_json(d / "run.json")
            if side and r.get("frames_saved") is not None:      # thousands of images: don't walk them
                files, size = r["frames_saved"] + 2, (r.get("mb_written") or 0) * 1e6
                dropped = r.get("frames_dropped_queue_full") or 0
            elif side and active:
                q = side.status()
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
#card-thermal{grid-column:1/-1}
#card-thermal>div{max-width:736px;margin:0 auto}      /* the three pictures and, under each, its camera's name */
#feed-thermal{background:none!important}
#cams-thermal{display:grid;grid-auto-flow:column;grid-auto-columns:1fr;gap:8px;margin:.4em 0 0;padding:0;list-style:none;font-size:.85em;text-align:center}
#cams-thermal strong{display:block;font-weight:600}#cams-thermal .gone{color:#de1a1a;font-weight:600}
.feed-note{font-size:.85em;color:#4d4d4d;margin:.4em 0 0;min-height:1.3em}
.st{font-size:.85em;font-weight:600;padding:.2em .6em;border-radius:4px;color:#4d4d4d;background:rgba(77,77,77,.07)}
.st.running{color:#fff;background:#de1a1a}.st.live{color:#377e22;background:linear-gradient(rgba(55,126,34,.07),rgba(55,126,34,.07)) #fff}   /* tint over white, not over the card, so it stays above 4.5:1 */
.feed-placeholder{color:#4d4d4d;margin:0;padding:2.5em .5em;text-align:center;background:var(--fill-hover);border-radius:6px}
/* the settings decide what the next recording saves, so they sit in the Record box, under the sensors */
#sensor-settings{margin-top:.7em;padding-top:.6em;border-top:1px solid var(--line)}
#sensor-settings>summary{cursor:pointer;color:#4d4d4d;min-height:28px;display:list-item}
#sensor-settings>:last-child{margin-bottom:0}
.svc-config{display:flex;flex-wrap:wrap;gap:.6em 1em;align-items:center;color:#4d4d4d;margin-top:.2em}
.fields{display:grid;grid-template-columns:repeat(auto-fill,minmax(15.5em,1fr));gap:.45em 1.2em;align-items:end;color:#4d4d4d;margin-top:.2em}
.fields h4{grid-column:1/-1;margin:.6em 0 0;font-size:.86em;font-weight:600;color:#4d4d4d}
.fld{display:flex;flex-direction:column;align-items:stretch;gap:.15em;font-size:.9em}
.fld>span::after{content:"";display:inline-block;width:.5em;height:.5em;margin-left:.4em;border-radius:50%}
.fld.chg>span::after{background:#377e22}      /* not at its default; the hint above says what the dot means */
.fld.chg>span{font-weight:600}
.fld input,.fld select{width:100%;box-sizing:border-box;min-height:32px}
.fld.chk{flex-direction:row;align-items:center;gap:.4em;min-height:32px}
.fld.chk input{width:auto;min-height:0}
.set-row{margin:.6em 0 0;display:flex;flex-wrap:wrap;gap:.4em .8em;align-items:center;font-size:.9em}
.reset{background:#fff;color:#4d4d4d;border:1px solid var(--line-strong);min-height:32px}
.hint{font-size:.85em;color:#4d4d4d;margin:.3em 0 0}
/* recordings table, Notion-like: white sheet, faint grid, header on a light gray band, a firmer line between runs */
table{border-collapse:separate;border-spacing:0;width:100%;background:#fff;border:1px solid var(--line);border-radius:8px;overflow:hidden}
th,td{padding:.5em .6em;text-align:left;vertical-align:middle}
#sessions{font-size:.92em}
th+th,td+td{border-left:1px solid var(--line)}
thead th{background:rgba(77,77,77,.06);color:#4d4d4d;font-weight:600;font-size:.86em}
tbody td{border-top:1px solid var(--line)}
tbody tr.run td{border-top-color:rgba(77,77,77,.28)}   /* a run = its evt, rgb, thermal and sync rows */
tbody tr:hover td{background:var(--fill)}
#sessions .num{text-align:right}
#sessions .rec-name{font-family:"Avenir Next",Avenir,-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,Arial,sans-serif;font-size:1.1em;font-weight:600}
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
<label class="svc-toggle" id="thermal-toggle" hidden><input type="checkbox" id="sel-thermal"> Thermal cameras</label>
<button id="btn-start" type="button">Start recording</button>
<button id="btn-stop" type="button" disabled hidden>Stop recording</button>
<span id="rec-time" class="muted"></span>
</div>
<p id="banner" hidden></p>
<details id="sensor-settings">
<summary id="set-summary">Show settings</summary>
<p class="hint">A change is kept on the Pi, shows in the live view within a few seconds (that camera's view restarts) and is used by the next recording, which saves it in its <code>run.json</code>. Settings cannot be changed while recording. A dot marks a setting that is not at its default.</p>
<div id="rgb-settings" hidden>
<h3>RGB camera</h3>
<form id="f-rgb" class="fields" onsubmit="return false"></form>
<p class="set-row"><button type="button" id="reset-rgb" class="reset">RGB camera back to defaults</button> <span id="msg-rgb" class="muted" role="status"></span></p>
<p class="hint" id="detect-hint">Object detection runs on the camera's own chip and finds everyday things (person, car, chair, bottle and so on). The Pi only reads the short list of objects, so it adds almost no work or heat to the Pi. The boxes are drawn here in the page; saved images stay clean, and the objects of each saved image go to <code>detections.csv</code>. The camera loads the model each time its view starts, which takes longer than a normal start.</p>
<p class="hint">"Live view pictures per second" (here and under the event camera) only changes what this page shows, not what is saved: a lower number sends less data over Wi-Fi, which helps where the signal is weak.</p>
<p class="hint">The camera itself always runs at about 30 frames per second; "images saved per second" sets how many of them are saved (1 to 30). Manual exposure fixes the exposure time and the gain: a short time gives less blur while walking, more gain gives a brighter and noisier picture. The exposure time cannot be longer than one camera frame.</p>
</div>
<div id="thermal-settings" hidden>
<h3>Thermal cameras</h3>
<form id="f-thermal" class="fields" onsubmit="return false"></form>
<p class="set-row"><button type="button" id="reset-thermal" class="reset">Thermal cameras back to defaults</button> <span id="msg-thermal" class="muted" role="status"></span></p>
<p class="hint">Each camera saves 4 images per second of 32 &times; 24 temperatures, in the Jetson's files. "Mux ports" are the numbers printed next to the mux sockets the cameras are plugged into, from the left camera to the right one. Temperatures (JSON) are the data for measuring and training; color images (TIFF) only show the picture and cannot be turned back into temperatures.</p>
<p class="hint">In the live view each camera's colors run from its own coldest point (blue) to its warmest (red), so the same color can mean different temperatures in two pictures. The rotation only turns the live view, not the saved files. The first images of a recording come after about 1.5 seconds, when the cameras have settled.</p>
</div>
<h3>Event camera</h3>
<form id="f-evt" class="fields" onsubmit="return false"></form>
<p class="set-row"><button type="button" id="reset-evt" class="reset">Event camera back to defaults</button> <span id="msg-evt" class="muted" role="status"></span></p>
<p class="hint">Biases are the sensor's own tuning numbers (ranges from <span id="limits-from">&hellip;</span>). Raising <code>bias_diff_on</code> or <code>bias_diff_off</code> needs a larger brightness change for an event (fewer events, less noise); raising <code>bias_refr</code> changes how soon a pixel can fire again; <code>bias_hpf</code> and <code>bias_fo</code> filter slow drift and fast noise; <code>bias_diff</code> is the reference level and is normally left alone. Keep one set of biases for a whole study. A region of interest makes the camera report only the events inside (or outside) one window. The data format changes the files: use EVT3 unless the software reading them needs another.</p>
<p class="hint">The event camera has no frames per second: it reports every brightness change as it happens, up to <span id="erc">&hellip;</span> events per second. After each recording, <code>sync.csv</code> lists for every RGB image the event data (and the thermal images) recorded at that moment.</p>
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
<figure class="feed-card" id="card-thermal" hidden>
<figcaption>Thermal cameras <span id="st-thermal" class="st">&hellip;</span></figcaption>
<div><canvas id="feed-thermal" role="img" aria-label="thermal cameras live view, from left to right" hidden></canvas>
<ul id="cams-thermal"></ul></div>
<p id="ph-thermal" class="feed-placeholder">not running</p>
<p id="note-thermal" class="feed-note"></p>
</figure>
</div>
</section>

<section>
<h2>Recordings</h2>
<p class="intro">Each sensor's data from one Start is stored as its own row (evt-&hellip;, rgb-&hellip;, thermal-&hellip;, sync-&hellip;); rows from the same Start share the same time and download together.</p>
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
const LIVE={base:null,delay:.12,last:0,views:{},showDet:true};
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
function mkView(name,id){const v={name,el:$(id),on:false,q:[],late:[],shown:0,fps:0,ctl:null,ctx:null,seen:0};LIVE.views[name]=v;
 if(OLD){const im=document.createElement('img');im.id=id;im.alt=v.el.getAttribute('aria-label');im.hidden=v.el.hidden;v.el.replaceWith(im);v.el=im;}
 else{v.ctx=v.el.getContext('2d');pump(v);}}
function setView(name,on){const v=LIVE.views[name];if(v.on===on)return;v.on=on;
 if(OLD){if(on)v.el.src='/stream/'+name+'?'+Date.now();else v.el.removeAttribute('src');}
 else if(!on&&v.ctl)v.ctl.abort();}
function drop(v){for(const f of v.q)f.bmp.close();v.q=[];v.late=[];}
function dets(j){   // the objects found in a frame: in the JPEG's first comment, after the frame's time (see rgbget_pi)
 if(j.length<8||j[2]!==0xFF||j[3]!==0xFE)return null;const n=(j[4]<<8)|j[5],txt=new TextDecoder().decode(j.subarray(6,4+n)),i=txt.indexOf(' det=');
 if(i<0)return null;try{return JSON.parse(txt.slice(i+5));}catch(x){return null;}}
function drawDets(ctx,c,list){const lw=Math.max(2,c.width/220),fs=Math.max(12,Math.round(c.width/30));
 ctx.save();ctx.lineWidth=lw;ctx.font='600 '+fs+'px "Avenir Next",Avenir,-apple-system,"Segoe UI",Roboto,Arial,sans-serif';ctx.textBaseline='top';
 for(const [label,score,x,y,w,h] of list){const X=x*c.width,Y=y*c.height,Wd=w*c.width,Hd=h*c.height,t=label+' '+Math.round(score*100)+'%';
  ctx.strokeStyle='#fff';ctx.lineWidth=lw*2;ctx.strokeRect(X,Y,Wd,Hd);ctx.strokeStyle='#377e22';ctx.lineWidth=lw;ctx.strokeRect(X,Y,Wd,Hd);   // green on a white edge: seen on any picture
  const tw=ctx.measureText(t).width+fs*.6,ty=Y>=fs*1.4?Y-fs*1.4:Y;ctx.fillStyle='#377e22';ctx.fillRect(X-lw/2,ty,tw,fs*1.4);
  ctx.fillStyle='#fff';ctx.fillText(t,X-lw/2+fs*.3,ty+fs*.2);}
 ctx.restore();}
function arrive(v,t,a,bmp,det){const d=a-t;   // t: camera time, a: arrival time (both seconds, different clocks)
 LIVE.base=LIVE.base===null?d:Math.min(d,LIVE.base+Math.min(1,a-LIVE.last)*5e-4);LIVE.last=a;   // creeps up 0.5 ms/s: follows clock drift
 v.late.push(d-LIVE.base);if(v.late.length>150)v.late.shift();
 v.q.push({t,bmp,det});while(v.q.length>90)v.q.shift().bmp.close();}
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
    if(n)arrive(v,t,a,await createImageBitmap(new Blob([jpg],{type:'image/jpeg'})),v.name==='rgb'?dets(jpg):null);}}
 }catch(x){}
 drop(v);await sleep(1000);}}
function draw(){const T=LIVE.base===null?-1:performance.now()/1000-LIVE.base-LIVE.delay;   // camera time to show now
 for(const v of Object.values(LIVE.views)){let f=null;
  while(v.q.length&&v.q[0].t<=T){if(f)f.bmp.close();f=v.q.shift();}
  if(f){const c=v.el;if(c.width!==f.bmp.width||c.height!==f.bmp.height){c.width=f.bmp.width;c.height=f.bmp.height;}
   v.ctx.drawImage(f.bmp,0,0);f.bmp.close();v.shown++;if(f.det&&f.det.length&&LIVE.showDet)drawDets(v.ctx,c,f.det);}}
 requestAnimationFrame(draw);}
function tune(){let want=0;   // once a second: frames shown per second; delay = how late frames arrive (95 % of them) + 40 ms
 for(const v of Object.values(LIVE.views)){v.fps=v.shown;v.shown=0;
  if(v.on&&v.ctl&&performance.now()-v.seen>5000)v.ctl.abort();   // silent for 5 s (the server sends something every 2 s): connect again
  const l=v.late.filter(x=>x<.5).sort((x,y)=>x-y);   // half a second late is a break in the link, not unevenness
  if(l.length>20)want=Math.max(want,l[Math.floor(l.length*.95)]);}
 if(want){want=Math.min(.5,want+.04);LIVE.delay=want>LIVE.delay?want:LIVE.delay+(want-LIVE.delay)*.1;}}
function viewNote(name){const v=LIVE.views[name];return OLD||!v.on?'':' · view '+v.fps+'/s, buffer '+Math.round(LIVE.delay*1000)+' ms';}
mkView('event','feed-evt');mkView('rgb','feed-rgb');mkView('thermal','feed-thermal');setView('event',true);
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
// Camera settings. One entry per setting: g = camera, k = the server's key, l = label, t = kind (num, sel, chk, txt),
// o = choices [value, text], u = unit, step, mul = shown value x mul is what is sent, show = when it is offered.
// An entry with h is a sub-heading.
const AUTO=s=>s.rgb_exposure==='auto',MAN=s=>s.rgb_exposure==='manual',WB=s=>s.rgb_awb==='manual',ROI=s=>s.evt_roi!=='off';
const CAMS=['rgb','thermal','evt'];
const FIELDS=[
 {g:'rgb',h:'What is saved'},
 {g:'rgb',k:'rgb_fps',l:'Images saved per second',t:'num',step:1},
 {g:'rgb',k:'rgb_size',l:'Image size',t:'sel',o:[['507x380','507 × 380 (small files)'],['1014x760','1014 × 760'],['2028x1520','2028 × 1520 (most detail, large files)']]},
 {g:'rgb',k:'rgb_format',l:'File format',t:'sel',o:[['jpg','JPG'],['png','PNG (no loss, about 6 times larger)']]},
 {g:'rgb',k:'rgb_quality',l:'JPG quality (50 to 100)',t:'num',step:1,show:s=>s.rgb_format==='jpg'},
 {g:'rgb',k:'rgb_rotate',l:'Rotation',t:'sel',o:[['0','0° (as mounted)'],['180','180° (upside down)']]},
 {g:'rgb',k:'rgb_view_fps',l:'Live view pictures per second',t:'num',step:1},
 {g:'rgb',h:'Exposure'},
 {g:'rgb',k:'rgb_exposure',l:'Exposure',t:'sel',o:[['auto','Automatic'],['manual','Manual (fixed time and gain)']]},
 {g:'rgb',k:'rgb_exposure_mode',l:'Automatic prefers',t:'sel',o:[['short','Short times (less blur)'],['normal',"The camera's normal choice"]],show:AUTO},
 {g:'rgb',k:'rgb_ev',l:'Brighter or darker (stops)',t:'num',step:.25,show:AUTO},
 {g:'rgb',k:'rgb_exposure_ms',l:'Exposure time (ms)',t:'num',step:.1,show:MAN},
 {g:'rgb',k:'rgb_gain',l:'Gain',t:'num',step:.1,show:MAN},
 {g:'rgb',h:'Colour and look'},
 {g:'rgb',k:'rgb_awb',l:'White balance',t:'sel',o:[['auto','Automatic'],['daylight','Daylight'],['cloudy','Cloudy'],['indoor','Indoor'],['fluorescent','Fluorescent light'],['tungsten','Tungsten light'],['incandescent','Incandescent light'],['manual','Manual (red and blue gain)']]},
 {g:'rgb',k:'rgb_red_gain',l:'Red gain',t:'num',step:.05,show:WB},
 {g:'rgb',k:'rgb_blue_gain',l:'Blue gain',t:'num',step:.05,show:WB},
 {g:'rgb',k:'rgb_brightness',l:'Brightness (-1 to 1)',t:'num',step:.05},
 {g:'rgb',k:'rgb_contrast',l:'Contrast (1 = unchanged)',t:'num',step:.1},
 {g:'rgb',k:'rgb_saturation',l:'Saturation (1 = unchanged)',t:'num',step:.1},
 {g:'rgb',k:'rgb_sharpness',l:'Sharpness (1 = unchanged)',t:'num',step:.1},
 {g:'rgb',h:'Object detection (run by the camera itself)'},
 {g:'rgb',k:'rgb_detect',l:'Detection',t:'sel',dyn:1},
 {g:'rgb',k:'rgb_detect_min',l:'Lowest confidence (0.05 to 0.95)',t:'num',step:.05,show:s=>s.rgb_detect!=='off'},
 {g:'rgb',k:'rgb_detect_max',l:'Most objects per image',t:'num',step:1,show:s=>s.rgb_detect!=='off'},
 {g:'rgb',k:'rgb_detect_show',l:'Show detections in the live view',t:'chk',show:s=>s.rgb_detect!=='off'},
 {g:'thermal',k:'thermal_ports',l:'Mux ports, left to right',t:'txt'},
 {g:'thermal',k:'thermal_format',l:'What is saved',t:'sel',o:[['json','Temperatures (JSON)'],['tif','Color images only (TIFF)']]},
 {g:'thermal',k:'thermal_rotate',l:'Live view rotation',t:'sel',o:[['0','0° (as the sensor sends it)'],['90','90°'],['180','180°'],['270','270°']]},
 {g:'evt',h:'Event rate'},
 {g:'evt',k:'evt_erc',l:'Rate cap (million events/s, 0 = none)',t:'num',step:.1,mul:1e6},
 {g:'evt',h:'Biases'},
 {g:'evt',k:'evt_bias_diff_on',l:'bias_diff_on (brighter)',t:'num',step:1},
 {g:'evt',k:'evt_bias_diff_off',l:'bias_diff_off (darker)',t:'num',step:1},
 {g:'evt',k:'evt_bias_refr',l:'bias_refr (fire again)',t:'num',step:1},
 {g:'evt',k:'evt_bias_hpf',l:'bias_hpf (slow drift)',t:'num',step:1},
 {g:'evt',k:'evt_bias_fo',l:'bias_fo (fast noise)',t:'num',step:1},
 {g:'evt',k:'evt_bias_diff',l:'bias_diff (reference)',t:'num',step:1},
 {g:'evt',h:'Region of interest'},
 {g:'evt',k:'evt_roi',l:'Events kept',t:'sel',o:[['off','From the whole sensor'],['inside','Only inside a window'],['outside','Only outside a window']]},
 {g:'evt',k:'evt_roi_x',l:'Window left (pixels)',t:'num',step:1,show:ROI},
 {g:'evt',k:'evt_roi_y',l:'Window top (pixels)',t:'num',step:1,show:ROI},
 {g:'evt',k:'evt_roi_w',l:'Window width (pixels)',t:'num',step:1,show:ROI},
 {g:'evt',k:'evt_roi_h',l:'Window height (pixels)',t:'num',step:1,show:ROI},
 {g:'evt',h:'Data and live view'},
 {g:'evt',k:'evt_format',l:'Data format',t:'sel',o:[['evt3','EVT3 (default, smallest)'],['evt21','EVT2.1'],['evt2','EVT2']]},
 {g:'evt',k:'evt_view_rotate',l:'Live view rotation',t:'sel',o:[['0','0°'],['90','90°'],['180','180°'],['270','270°']]},
 {g:'evt',k:'evt_view_fps',l:'Live view pictures per second',t:'num',step:1},
 {g:'evt',k:'evt_view_mirror',l:'Mirror the live view',t:'chk'}];
for(const g of CAMS)$('f-'+g).innerHTML=FIELDS.filter(f=>f.g===g).map(f=>f.h?'<h4>'+esc(f.h)+'</h4>':
 f.t==='chk'?'<label class="fld chk" id="w-'+f.k+'"><input type="checkbox" id="s-'+f.k+'"><span>'+esc(f.l)+'</span></label>':
 '<label class="fld" id="w-'+f.k+'"><span>'+esc(f.l)+'</span>'+(f.t==='sel'?'<select id="s-'+f.k+'">'+(f.o||[]).map(o=>'<option value="'+esc(o[0])+'">'+esc(o[1])+'</option>').join('')+'</select>':
 f.t==='txt'?'<input id="s-'+f.k+'" type="text" autocomplete="off">':
 '<input id="s-'+f.k+'" type="number" inputmode="decimal" step="'+f.step+'">')+'</label>').join('');
function shown(f,v){return f.t==='chk'?!!v:(f.t==='num'?String(+(v/(f.mul||1)).toFixed(4)):String(v));}
async function saveSettings(q,g){const r=await post('/api/settings?'+new URLSearchParams(q));let m='Saved. The live view shows it in a few seconds.';
 if(!r.ok){m='Not saved';try{m='Not saved: '+((await r.json()).error||'no connection');}catch(x){}}
 if(g)$('msg-'+g).textContent=m;lastSet='';poll();}
for(const g of ['rgb','thermal'])$('sel-'+g).onchange=()=>saveSettings({['record_'+g]:$('sel-'+g).checked?1:0});
for(const f of FIELDS)if(f.k)$('s-'+f.k).onchange=e=>{const el=e.target;
 saveSettings({[f.k]:f.t==='chk'?(el.checked?1:0):(f.t==='num'?(el.value===''?'':+(el.value*(f.mul||1)).toFixed(6)):el.value)},f.g);};
for(const g of CAMS)$('reset-'+g).onclick=()=>saveSettings({reset:g},g);
function showSettings(s,spec,lim,has){const key=JSON.stringify([s,spec,lim,has,recording]);if(key===lastSet)return;lastSet=key;   // has: which cameras this Pi has
 for(const g of ['rgb','thermal']){$('sel-'+g).checked=s['record_'+g]&&has[g];$('sel-'+g).disabled=recording||!has[g];}let n=0;
 for(const f of FIELDS){if(!f.k)continue;const el=$('s-'+f.k),w=$('w-'+f.k),sp=Object.assign({},spec[f.k]),on=!f.show||f.show(s);
  if(f.k==='rgb_exposure_ms'&&lim.exposure_ms)[sp.lo,sp.hi]=lim.exposure_ms;      // the camera's own range, once it runs
  if(f.k==='rgb_gain'&&lim.gain)[sp.lo,sp.hi]=lim.gain;
  if(f.dyn&&el.dataset.o!==String(sp.choices)){el.dataset.o=String(sp.choices);   // choices from the Pi: the models found there
   el.innerHTML=sp.choices.map(o=>'<option value="'+esc(o)+'">'+esc(o==='off'?'Off':o==='fake'?'Made-up objects (test)':o.replace(/^imx500_network_|_pp[.]rpk$/g,'').replace(/_/g,' '))+'</option>').join('');}
  if(f.t==='num'&&sp.lo!=null){el.min=sp.lo/(f.mul||1);el.max=sp.hi/(f.mul||1);el.title=(sp.lo/(f.mul||1))+' to '+(sp.hi/(f.mul||1))+', default '+shown(f,sp.default);}
  if(document.activeElement!==el){if(f.t==='chk')el.checked=!!s[f.k];else el.value=shown(f,s[f.k]);}
  el.disabled=recording;w.hidden=!on;const chg=shown(f,s[f.k])!==shown(f,sp.default);w.classList.toggle('chg',chg);
  if(chg&&on&&has[f.g])n++;}
 for(const g of CAMS)$('reset-'+g).disabled=recording;
 $('set-summary').textContent='Show settings ('+(has.rgb?'RGB: '+s.rgb_fps+' images/s at '+s.rgb_size.replace('x',' × ')+' · ':'')+(has.thermal?'Thermal: mux ports '+s.thermal_ports.replace(/,/g,', ')+' · ':'')+(n?n+(n>1?' settings':' setting')+' changed from default':'all at default')+')';}
const placeOf=(i,n)=>n===1?'Camera':n===3?['Left','Centre','Right'][i]:(i===0?'Left':i===n-1?'Right':'Camera '+(i+1));
function showThermal(t){const q=t.status||{},cams=q.cameras||[],on=t.mode!=='off',gone=cams.filter(c=>c.state==='no camera');
 $('card-thermal').hidden=$('thermal-toggle').hidden=$('thermal-settings').hidden=!t.available;if(!t.available)return'';
 LIVE.views.thermal.el.hidden=$('cams-thermal').hidden=!on;$('ph-thermal').hidden=on;setView('thermal',on);
 stat('st-thermal',t.mode==='recording'?'Recording':(t.mode==='live'?(recording?'Live, not recorded':'Live'):'Off'),t.mode==='recording'?'running':(t.mode==='live'?'live':''));
 $('cams-thermal').innerHTML=cams.map((c,i)=>'<li><strong>'+placeOf(i,cams.length)+'</strong>'+
  (c.state==='ok'?c.min_c.toFixed(1)+' to '+c.max_c.toFixed(1)+' °C':'<span'+(c.state==='starting'?'':' class="gone"')+'>'+({'no camera':'no camera on port '+c.port,'no image':'no image',starting:'starting…'}[c.state]||'')+'</span>')+'</li>').join('');
 $('note-thermal').textContent=!on?'':(t.mode==='recording'?(q.saved??0)+' images · '+(q.format==='tif'?'colors only':'temperatures')+' · '+(q.mb_written??0).toFixed(1)+' MB · dropped '+(q.dropped??0):'32 × 24 each')+(q.fps?' · '+q.fps.toFixed(1)+' images/s per camera':'')+
  (q.not_plausible?' · '+q.not_plausible+' unreadable images skipped':'')+viewNote('thermal');
 $('ph-thermal').textContent=t.error||'not running';
 if(!on)return t.want&&recording?t.error:'';                     // a camera chosen for this recording is not in it: say so at the top
 if(!gone.length)return t.error||'';
 const used=cams.map(c=>c.port),other=(q.ports_with_a_camera||[]).filter(p=>!used.includes(p));
 return 'Thermal: no camera on mux port '+gone.map(c=>c.port).join(', ')+(other.length?' (found one on port '+other.join(', ')+': set "Mux ports" under Show settings)':': check its cable');}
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
 const errs=[s.error,s.view_error,r.available&&r.mode!=='off'?r.error:'',showThermal(s.thermal)].filter(Boolean);$('banner').hidden=!errs.length;$('banner').textContent=errs.join(' · ');
 stat('st-evt',recording?'Recording':(s.mode==='live'?'Live':'Off'),recording?'running':(s.mode==='live'?'live':''));
 $('note-evt').textContent=e.events_per_s!=null?((e.events_per_s/1e6).toFixed(2)+' M events/s'+(recording?(' · '+e.mb_per_s.toFixed(1)+' MB/s · '+e.mb_written.toFixed(0)+' MB · dropped '+(e.dropped+e.queue_full)):(' · '+e.format))+viewNote('event')):'waiting for the camera…';
 $('card-rgb').hidden=$('rgb-toggle').hidden=$('rgb-settings').hidden=!r.available;
 if(r.available){const on=r.mode!=='off',im=LIVE.views.rgb.el;im.hidden=!on;$('ph-rgb').hidden=on;setView('rgb',on);
  if(q.size)im.style.aspectRatio=q.size[0]+'/'+q.size[1];
  stat('st-rgb',r.mode==='recording'?'Recording':(r.mode==='live'?(recording?'Live, not recorded':'Live'):'Off'),r.mode==='recording'?'running':(r.mode==='live'?'live':''));
  const exp=(q.exposure_ms!=null?' · exposure '+q.exposure_ms.toFixed(1)+' ms':'')+(q.gain!=null?' · gain '+q.gain.toFixed(1):'')+(q.detect?(q.detect.on?' · detection: '+q.detect.objects+(q.detect.objects===1?' object':' objects'):' · detection not running'):'')+((q.notes||[]).length?' · note: '+q.notes.join('; '):'');
  $('note-rgb').textContent=(r.mode==='recording'?((q.saved??0)+' images · '+(q.save_fps??'')+'/s · '+(q.mb_written??0).toFixed(0)+' MB · dropped '+(q.dropped??0)+exp):
   (r.mode==='live'?((q.size?q.size[0]+' × '+q.size[1]:'')+exp):''))+(on?viewNote('rgb'):'');
  $('ph-rgb').textContent=r.error||'not running';}
 LIVE.showDet=!!s.settings.rgb_detect_show;showSettings(s.settings,s.spec,q.limits||{},{rgb:r.available,thermal:s.thermal.available,evt:true});$('limits-from').textContent=s.limits_from;$('erc').textContent=s.erc>0?(s.erc/1e6)+' million':'an unlimited number of';}
function stateTag(t){t=String(t??'');   // done: green; recording: solid red; stopped early or dropped data: red; sync counts: gray
 const c=t==='done'?'ok':(t==='recording'?'rec':(/stopped|dropped|failed/.test(t)?'warn':''));return '<span class="tag'+(c?' '+c:'')+'">'+esc(t)+'</span>';}
async function loadRecs(){let r;try{r=await (await fetch('/api/recordings')).json();}catch(x){return;}
 $('sessions-empty').hidden=r.length>0;$('dl-latest').hidden=!r.some(x=>x.state!=='recording');
 $('sessions').querySelector('tbody').innerHTML=r.map((x,i)=>{const first=!i||r[i-1].group!==x.group;   // rows of one run share a group
  return '<tr'+(first?' class="run"':'')+'><td>'+(first&&x.label?'<strong class="rec-name">'+esc(x.label)+'</strong><br>':'')+esc(x.name)+'</td><td>'+fmtT(x.started_ms)+'</td><td>'+(fmtT(x.finished_ms).slice(0,10)===fmtT(x.started_ms).slice(0,10)?fmtT(x.finished_ms).slice(11):fmtT(x.finished_ms))+'</td><td class="num">'+fmtS(x.duration_s)+'</td><td class="num">'+(x.files??'')+'</td><td class="num">'+(x.size_mb??'')+' MB</td><td>'+stateTag(x.state)+'</td><td>'+
  (x.state==='recording'||!first?'':'<a href="/download/'+encodeURIComponent(x.group)+'.tar">Download</a> · <a href="/api/run/'+encodeURIComponent(x.group)+'" target="_blank" rel="noopener" title="The settings this recording was made with (its run.json files)">Settings</a> · <a href="#" class="rename" data-group="'+esc(x.group)+'" data-label="'+esc(x.label)+'" title="Give this recording a name; its folders keep their names">'+(x.label?'Rename':'Name')+'</a>')+'</td></tr>';}).join('');}
$('sessions').addEventListener('click',async e=>{const a=e.target.closest('a.rename');if(!a)return;e.preventDefault();
 const name=prompt('Name for this recording (letters, digits, spaces, . - _, up to 40). Leave empty to remove the name.',a.dataset.label);if(name===null)return;
 const r=await post('/api/rename?'+new URLSearchParams({group:a.dataset.group,name}));
 if(!r.ok){let m='no connection';try{m=(await r.json()).error||m;}catch(x){}alert('Not renamed: '+m);}loadRecs();});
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
                                    "view_error": " · ".join(n for n in (
                                        "" if EVT_PAINTS["ok"] else VIEW_OFF_NOTE,
                                        ROI_OFF_NOTE if CFG["evt_roi"] != "off" and not EVT_ROI["ok"] else "") if n),
                                    "settings": CFG.get(), "spec": CFG.public_spec(), "erc": CFG["evt_erc"],
                                    "limits_from": CFG.limits_from,
                                    "rgb": {"available": RGBREC.available(), "want": CFG["record_rgb"], "mode": RGBREC.mode,
                                            "error": RGBREC.error,
                                            "status": RGBREC.status() if RGBREC.mode != "off" else {}},
                                    "thermal": {"available": THERMREC.available(), "want": CFG["record_thermal"],
                                                "mode": THERMREC.mode, "error": THERMREC.error,
                                                "status": THERMREC.status() if THERMREC.mode != "off" else {}}})
        if self.path == "/api/recordings":
            return self._send(200, recordings())
        m = re.fullmatch(r"/logos/([a-z0-9-]+)\.(png|webp)", self.path)
        if m and (LOGOS / (m.group(1) + "." + m.group(2))).is_file():
            return self._send(200, (LOGOS / (m.group(1) + "." + m.group(2))).read_bytes(), "image/" + m.group(2))
        if self.path == "/frames/event":                   # the page's player: frames with their time
            return self._frames(VIEW)
        if self.path == "/frames/rgb":
            return self._frames(RGBVIEW)
        if self.path == "/frames/thermal":
            return self._frames(THERMALVIEW)
        if self.path.split("?")[0] == "/stream/event":      # plain MJPEG, for a browser too old for the player
            return self._stream(VIEW)
        if self.path.split("?")[0] == "/stream/rgb":
            return self._stream(RGBVIEW)
        if self.path.split("?")[0] == "/stream/thermal":
            return self._stream(THERMALVIEW)
        m = re.fullmatch(r"/api/run/(g[0-9T]+Z?)", self.path)
        if m:                                              # what one recording was made with (its run.json files)
            g = DATA / m.group(1)
            if not g.is_dir():
                return self._send(404, {"error": "no such recording"})
            out = {"run.json": read_json(g / "run.json")}
            for sensor in ("evt", "rgb", "thermal"):
                d = pisync.sensor_dir(g, sensor)
                if d is not None:
                    out["%s/run.json" % d.name] = read_json(d / "run.json")
            return self._send(200, json.dumps(out, indent=2))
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
        if url.path == "/api/rename":
            q = {k: v[0] for k, v in urllib.parse.parse_qs(url.query, keep_blank_values=True).items()}
            try:
                return self._send(200, {"name": rename_recording(q.get("group", ""), q.get("name", ""))})
            except (ValueError, OSError) as e:
                return self._send(400, {"error": str(e)})
        if url.path == "/api/settings":
            if REC.mode == "recording":
                return self._send(409, {"error": "stop the recording first"})
            q = {k: v[0] for k, v in urllib.parse.parse_qs(url.query, keep_blank_values=True).items()}
            try:
                restart = CFG.change(q, reset=q.pop("reset", None))
            except ValueError as e:
                return self._send(400, {"error": str(e)})
            if "evt" in restart:                          # the live views show the new settings at once
                REC.start_live()
            if "rgb" in restart:
                RGBREC.start_live()
            if "thermal" in restart:
                THERMREC.start_live()
            return self._send(200, CFG.get())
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
        label = str(read_json(gdir / "run.json").get("name") or "")
        fname = group + ("_" + label.replace(" ", "_") if NAME_OK.fullmatch(label) else "")
        self.send_header("Content-Disposition", 'attachment; filename="%s.tar"' % fname)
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
    EVT_PAINTS["ok"], EVT_ROI["ok"] = evtget_can()
    CFG.ask_camera()
    if not EVT_PAINTS["ok"]:
        print(VIEW_OFF_NOTE, flush=True)
    threading.Thread(target=VIEW.run, daemon=True).start()
    threading.Thread(target=REC.watch, daemon=True).start()
    threading.Thread(target=RGBVIEW.run, daemon=True).start()
    threading.Thread(target=RGBREC.watch, daemon=True).start()
    threading.Thread(target=THERMALVIEW.run, daemon=True).start()
    threading.Thread(target=THERMREC.watch, daemon=True).start()
    REC.start_live()
    RGBREC.start_live()
    THERMREC.start_live()

    def shutdown(*_):
        REC.stop_recording(reason="dashboard stopped")
        REC._stop_proc(5)
        RGBREC.stop_all()
        THERMREC.stop_all()
        os._exit(0)

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    print("DalilSENSE dashboard on port %d (data in %s, event camera %s format %s, RGB camera %s, thermal cameras %s)" % (
        PORT, DATA, EVT_DEV["path"] or "/dev/video0 (default)", CFG["evt_format"], ("%s at %g images/s" % (CFG["rgb_size"], CFG["rgb_fps"])) if RGBREC.available() else "off",
        ("on mux ports " + CFG["thermal_ports"]) if THERMREC.available() else "off"), flush=True)
    Server(("0.0.0.0", PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
