#!/usr/bin/env python3
"""DalilSENSE Pi 5 dashboard: preview and record selected event, RGB, and thermal cameras.

    python3 ~/tools/dashboard/dashboard.py          # then open http://<pi-address>:8080

What it does
  * Live view of the event and RGB cameras, about 30 frames a second (works also while recording). evtget paints
    a picture of the events 30 times a second into a RAM file (--view); rgbget_pi puts a small JPEG
    of every camera frame into another. This server waits for each new file and sends it on with
    the time the camera took it (newest frame only, so a slow phone never builds up delay). The
    page draws the frames on a steady clock, a moment behind, so uneven Wi-Fi does not show and
    both views stay in step.
  * Start / Stop: records the selected sensors into ~/data/<group>/; group = time of the Start click.
    ~/data/<group>/run.json keeps both click times (wall clock ms + monotonic ns).
  * RGB camera (Raspberry Pi AI Camera): tools/rgbget/rgbget_pi.py shows it live and, when
    "RGB camera" is ticked, saves images into ~/data/<group>/rgb-<group>/ during the
    same Start..Stop. Both recorders stamp their data on the same kernel clock.
  * Thermal cameras (three MLX90640 behind a mux, wired as on the Jetson): tools/mlxget/mlxget_pi shows
    them live, side by side and turned upright, and, when "Thermal cameras" is ticked, saves their
    images into ~/data/<group>/thermal-<group>/ in the Jetson's files. If one camera is missing, the
    others go on and the page says which one it is. Without the program (not built) the page has no
    thermal part.
  * IMU (Adafruit 9-DOF on a socket of the same mux): tools/imuget/imuget_pi.py shows its numbers live and,
    when "IMU" is ticked, saves them into ~/data/<group>/imu-<group>/ (accel.csv, gyro.csv, mag.csv) with the
    same kernel clock. It is not in sync.csv: match it by mono_ns.
  * Status: recording time, events/s, MB/s, dropped buffers, power (under-voltage flags,
    input voltage when readable), temperature, disk space, Wi-Fi.
  * After Stop: sync-<group>/sync.csv pairs every RGB image with the event data and the thermal images
    of that moment, in the Jetson dashboard's format (see pisync.py).
  * A recording can be given a name on the page ("Rename" in the list). The name is kept in
    <group>/run.json ("name"), shown in the list and put into the download's file name
    (<group>_<name>.tar). Folder names never change, so the data keeps the Jetson's layout.
  * Recordings list with one-click download (one .tar per recording). Folder names follow the
    Jetson: ~/data/<group>/evt-<group>/, rgb-<group>/, thermal-<group>/, sync-<group>/sync.csv, run.json.
  * Camera settings on the page, no code to change: for the event
    camera the rate cap, the six biases, the data format and the live view's rotation; for the RGB
    camera images per second, size, file format, exposure, white balance, the picture's look and object
    detection (run by the AI Camera's own chip; the page draws the boxes, the Pi draws nothing); for the
    thermal cameras the mux ports, the file format and the live view's rotation.
    A change is kept on the Pi (~/.config/dalil/dashboard.json), restarts that camera's live view so it
    shows at once, and is written into every recording: <group>/run.json ("settings"), the event
    recorder's run.json (the values read back from the camera) and the RGB recorder's run.json.
  * The recordings list groups streams by session; Details shows the files and settings for a run. Preview shows small
    pictures of all cameras with a slider (preview.py), so a recording can be looked through without downloading it.

Only Python's standard library + numpy + Pillow. Settings can be changed with
environment variables (DALIL_PORT, DALIL_DATA, DALIL_EVTGET; DALIL_RGB=0, DALIL_THERMAL=0 or DALIL_IMU=0
to hide the RGB camera, the thermal cameras or the IMU). The camera settings' first values can be given the same way
(DALIL_FORMAT, DALIL_ERC, DALIL_VIEW_FPS, DALIL_ROTATE, DALIL_MIRROR, DALIL_RGB_SIZE, DALIL_RGB_FPS,
DALIL_RGB_FORMAT, DALIL_RGB_ROTATE, DALIL_THERMAL_PORTS, DALIL_THERMAL_ROTATE); what is chosen on the
page replaces them.
"""
import contextlib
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
BIND = os.environ.get("DALIL_BIND", "0.0.0.0")
DATA = Path(os.environ.get("DALIL_DATA", HOME / "data"))
MIN_FREE_GB = 2
LOW_STORAGE_EXIT = 5
SHUTDOWN_SECONDS = 80
CLOSING = threading.Event()
EVENT = os.environ.get("DALIL_EVENT", "1") == "1"
EVTGET = os.environ.get("DALIL_EVTGET", str(HOME / "tools/evtget/evtget"))
SETUP = os.environ.get("DALIL_SETUP", str(HOME / "tools/event-camera/rp5_setup_v4l.sh"))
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
# IMU (Adafruit 9-DOF behind the same mux), recorded by tools/imuget/imuget_pi.py
IMU = os.environ.get("DALIL_IMU", "1") == "1"            # 0 = this device has no IMU
IMUGET = os.environ.get("DALIL_IMUGET", str(HERE.parent / "imuget" / "imuget_pi.py"))
IMU_ARGS = os.environ.get("DALIL_IMU_ARGS", "")          # extra imuget_pi options, e.g. --fake
IMU_STATUS = os.environ.get("DALIL_IMU_STATUS", "/dev/shm/dalil_imu_status.json")
SETTINGS = Path(os.environ.get("DALIL_SETTINGS", HOME / ".config" / "dalil" / "dashboard.json"))
LOGOS = HERE / "logos"                                   # ImpactLab and CMU-Q logos for the page (served, so it works offline)

import pisync     # noqa: E402  (sync.csv after each recording)
import preview    # noqa: E402  (small pictures of a finished recording)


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
    camera's live view must restart to show a change ("evt", "rgb", "thermal", "imu" or none)."""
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
        "record_evt": flag("event camera", EVENT, None),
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
        "rgb_detect_annotated": flag("save annotated RGB frames", True, None),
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
    sp["record_imu"] = flag("IMU", True, None)
    sp["imu_port"] = pick("IMU mux port", "3", tuple("01234567"), "imu")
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

    def change(self, asked, reset=None):
        """Values from the page ({key: text}); reset = "evt", "rgb", "thermal" or "imu" puts that camera back to its defaults.
        Nothing changes if one value is wrong (ValueError). Returns the cameras whose live view must restart."""
        new = {}
        if reset in ("evt", "rgb", "thermal", "imu"):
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
            if changed:
                SETTINGS.parent.mkdir(parents=True, exist_ok=True)
                write_json(SETTINGS, after)
                self.v.update(new)
        return {self.spec[k]["cam"] for k in changed} - {None}

    def ask_camera(self):
        """Take the biases' and the rate cap's ranges and defaults from the event camera itself. Without
        v4l2-ctl or the camera (the Mac, a test) the project's notes stay."""
        ctl = {}
        for dev in sorted(glob.glob("/dev/v4l-subdev*")):
            if CLOSING.is_set():
                break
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
PCI_DEVICES = Path("/sys/bus/pci/devices")
RP1_LOCK = threading.Lock()
RP1_CACHE = (float("-inf"), {})
RP1_FAULT = ("RP1 PCI fault: memory access and bus mastering (DMA) are disabled. "
             "New hardware captures are blocked.")


def probe_rp1(devices):
    sample = {"state": "unknown", "observed_wall_ms": now_wall_ms()}
    try:
        matches = []
        for device in devices.iterdir():
            if ((device / "vendor").read_text().strip() == "0x1de4"
                    and (device / "device").read_text().strip() == "0x0001"):
                matches.append(device)
        if len(matches) != 1:
            return sample
        device = matches[0]
        driver = device / "driver"
        binding = driver.readlink()
        if binding.name != "rp1" or not driver.is_dir() or (device / "power_state").read_text().strip() != "D0":
            return sample
        # Skip a known runtime suspend so a config read does not wake an idle device.
        try:
            if (device / "power/runtime_status").read_text().strip() not in ("active", "unsupported"):
                return sample
        except FileNotFoundError:
            pass
        with (device / "config").open("rb", buffering=0) as config:
            header = config.read(6)
        if len(header) != 6 or driver.readlink() != binding:
            return sample
        vendor, product, command = struct.unpack("<HHH", header)
        if (vendor, product) != (0x1de4, 0x0001) or command == 0xffff:
            return sample
        sample.update(bdf=device.name, command="0x%04x" % command)
        # Only the observed dual-disable signature gates a capture.
        if command & 0x06 == 0:
            sample.update(state="disabled", error=RP1_FAULT)
        elif command & 0x06 == 0x06:
            sample["state"] = "healthy"
    except (OSError, ValueError):
        pass
    return sample


def rp1_health(*, fresh=False):
    global RP1_CACHE
    with RP1_LOCK:
        stamp, sample = RP1_CACHE
        if fresh or time.monotonic() - stamp >= 5:
            was_blocked = sample.get("live_blocked", False)
            sample = probe_rp1(PCI_DEVICES)
            # An inconclusive read is not evidence that a disabled device recovered.
            if sample["state"] == "disabled" or (sample["state"] == "unknown" and was_blocked):
                sample["live_blocked"] = True
            RP1_CACHE = time.monotonic(), sample
        return sample


def uses_rp1(sensor):
    if sensor == "evt":
        return EVT_DEVICE not in ("simulated", "none") and Path(EVTGET).name != "evtget_sim.py"
    if sensor == "thermal":
        return Path(MLXGET).name != "mlxget_sim"
    try:
        return "--fake" not in shlex.split(RGB_ARGS if sensor == "rgb" else IMU_ARGS)
    except ValueError:
        return True


def rp1_blocks_live(sensor):
    return uses_rp1(sensor) and rp1_health().get("live_blocked", False)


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


def fsync_path(path):
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def flush_recording(gdir):
    """Finish data and index writeback before publishing a completed recording."""
    if sys.platform.startswith("linux"):
        syncfs = ctypes.CDLL(None, use_errno=True).syncfs
        fd = os.open(gdir, os.O_RDONLY | os.O_DIRECTORY)
        try:
            if syncfs(fd) != 0:
                error = ctypes.get_errno()
                raise OSError(error, os.strerror(error), str(gdir))
        finally:
            os.close(fd)
        return

    # The simulator also runs on macOS, which has no syncfs.
    for path in gdir.iterdir():
        if not path.is_symlink():
            if path.is_dir():
                flush_recording(path)
            elif path.is_file():
                fsync_path(path)
    fsync_path(gdir)


def write_json(path, data, *, durable=False):
    tmp = path.with_suffix(path.suffix + ".tmp")
    try:
        tmp.write_text(json.dumps(data, indent=2))
        if durable:
            fsync_path(tmp)
        tmp.replace(path)
        if durable:
            fsync_path(path.parent)
    finally:
        with contextlib.suppress(OSError):
            tmp.unlink(missing_ok=True)


def write_sync(gdir):
    """After Stop: sync-<group>/sync.csv (which event data belongs to each RGB image); result into run.json."""
    try:
        info = pisync.write_sync(gdir, SYNC_MAX_GAP_MS)
    except Exception as e:                               # never let a sync problem touch the recording
        info = {"written": False, "note": "sync failed: %s" % e, "error": str(e)}
    flush_recording(gdir)
    if not sys.platform.startswith("linux"):
        fsync_path(gdir.parent)
    with RUN_JSON:
        run = json.loads((gdir / "run.json").read_text())
        run["sync_state"] = "complete" if info.get("written") else "raw-only"
        run["sync"] = info
        write_json(gdir / "run.json", run, durable=True)
    return info


RUN_JSON = threading.Lock()      # one writer of a finished recording's run.json at a time (sync result, name)
NAME_OK = re.compile(r"[A-Za-z0-9][A-Za-z0-9 ._-]{0,39}")


def rename_recording(group, name):
    """Give a finished recording a name (or take it away with an empty one). The name lives in the
    recording's run.json; no folder is renamed. Returns the name kept; ValueError has a sentence for the user."""
    gdir = DATA / group
    if not re.fullmatch(r"g[0-9T]+Z?", group) or not gdir.is_dir():
        raise ValueError("no such recording")
    if REC.busy(group):
        raise ValueError("this recording is still running or being saved")
    name = " ".join(name.split())
    if name and not NAME_OK.fullmatch(name):
        raise ValueError("a name has 1 to 40 letters, digits, spaces, dots, dashes or underscores, and starts with a letter or digit")
    with RUN_JSON:
        try:
            run = json.loads((gdir / "run.json").read_text())
        except FileNotFoundError:
            run = {}
        if not isinstance(run, dict):
            raise ValueError("invalid recording metadata")
        run.setdefault("group", group)
        if name:
            run["name"] = name
        else:
            run.pop("name", None)
        write_json(gdir / "run.json", run)
    return name


def find_evt_device():
    """Resolve a unique GenX320 capture node; never infer it from the video node number."""
    if EVT_DEVICE:
        return EVT_DEVICE, ""
    candidates = set()
    deadline = time.monotonic() + 4
    for media in sorted(glob.glob("/dev/media*")):
        if time.monotonic() >= deadline:
            return "", "Event camera discovery timed out."
        graph = read_cmd(["media-ctl", "-d", media, "-p"], timeout=max(.1, deadline - time.monotonic()))
        if "genx320" in graph.lower():
            dev = read_cmd(["media-ctl", "-d", media, "-e", "rp1-cfe-csi2_ch0"],
                           timeout=max(.1, deadline - time.monotonic()))
            if re.fullmatch(r"/dev/video\d+", dev):
                candidates.add(dev)
    if len(candidates) == 1:
        return candidates.pop(), ""
    if candidates:
        return "", "Multiple GenX320 cameras detected. Configure the event camera device explicitly."
    return "", "GenX320 not detected. Check the event camera driver, overlay and cable."


def interrupt(proc):
    if proc and proc.poll() is None:
        with contextlib.suppress(ProcessLookupError):
            proc.send_signal(signal.SIGINT)


def wait_process(proc, timeout):
    if proc is None:
        return None
    try:
        return proc.wait(timeout=max(0, timeout))
    except subprocess.TimeoutExpired:
        proc.kill()
        return proc.wait(timeout=2)


def stop_live_process(recorder, timeout):
    """Called with the camera's switch lock held."""
    with recorder.lock:
        proc = recorder.proc
    interrupt(proc)
    code = wait_process(proc, timeout)
    with recorder.lock:
        recorder.proc = None
        if recorder.mode == "live":
            recorder.mode = "off"
    return code


class FinalizationError(OSError):
    def __init__(self, group, message):
        super().__init__(message)
        self.group = group


class Recorder:
    """Coordinates recording sessions and owns the event camera's live or recording process."""

    def __init__(self):
        self.lock = threading.RLock()
        self.control = threading.Lock()  # serialize Start and settings, apart from observable state
        self.switch = threading.Lock()
        self.proc = None
        self.mode = "off"            # off | live | starting | recording | finalizing
        self.event_recording = False
        self.event_exit = None
        self.event_retry = 0.0
        self.event_error = ""
        self.setup_error = ""
        self.sensor_errors = {}
        self.group = None
        self.started_mono = None
        self.run_order = 0
        self.error = ""
        self.run = None
        self.finalize_errors = {}
        self.unreaped = {}       # keep files gated if waiting for a writer fails
        self.finished = None

    def _spawn(self, args, log_path=None):
        if not EVT_DEV.get("path"):
            raise OSError("No GenX320 capture device was resolved")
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

    def event_available(self):
        return EVENT and bool(shutil.which(EVTGET))

    def pending_writers(self):
        with self.lock:
            for group, procs in list(self.unreaped.items()):
                if all(proc.poll() is not None for proc in procs):
                    del self.unreaped[group]
            return bool(self.unreaped)

    def busy(self, group):
        with self.lock:
            self.pending_writers()
            return group in self.unreaped or (self.group == group and self.mode in ("starting", "recording", "finalizing"))

    def start_live(self, restart=False):
        if not self.event_available():
            return
        with self.switch:
            with self.lock:
                if (CLOSING.is_set() or self.mode in ("starting", "finalizing") or self.event_recording
                        or (not restart and (self.proc is not None or time.monotonic() < self.event_retry))
                        or self.pending_writers()):
                    return
                self.event_retry = time.monotonic() + 5
            try:
                stop_live_process(self, 5)
                if CLOSING.is_set() or rp1_blocks_live("evt"):
                    return
                device, error = find_evt_device()
                with self.lock:
                    EVT_DEV["path"], self.event_error = device, error
                if device and not CLOSING.is_set():
                    Path(STATUS).unlink(missing_ok=True)
                    proc = self._spawn(["-l"])
                    with self.lock:
                        self.proc = proc
                        if self.mode == "off":
                            self.mode = "live"
            except (OSError, subprocess.SubprocessError) as e:
                with self.lock:
                    self.event_error = "Event camera live view could not start: %s" % e

    def start_recording(self):
        if not self.control.acquire(blocking=False):
            raise ValueError("Another Start or settings change is in progress.")
        try:
            with self.lock:
                if CLOSING.is_set() or self.mode == "finalizing" or self.pending_writers():
                    raise ValueError("The recorder is saving or shutting down. Try again when it is ready.")
                if self.mode == "recording":
                    return self.group
                self.mode = "starting"
                self.sensor_errors, self.error = {}, ""
            return self._start_recording()
        finally:
            with self.lock:
                if self.mode == "starting":
                    self.mode, self.group = ("live" if self.proc else "off"), None
            self.control.release()

    def _start_recording(self):
        c = CFG.get()
        requested = [sensor for sensor, key in (("evt", "record_evt"), ("rgb", "record_rgb"),
                     ("thermal", "record_thermal"), ("imu", "record_imu")) if c[key]]
        errors = {}
        event = "evt" in requested and self.event_available()
        available = {"evt"} if event else set()
        sides = (RGBREC, THERMREC, IMUREC)
        available.update(side.SENSOR for side in sides if side.SENSOR in requested and side.available())
        if any(uses_rp1(sensor) for sensor in available):
            fault = rp1_health(fresh=True).get("error")
            if fault:
                raise ValueError(fault)
        if event:
            with self.switch:
                if not EVT_DEV.get("path") and time.monotonic() >= self.event_retry:
                    device, error = find_evt_device()
                    with self.lock:
                        EVT_DEV["path"], self.event_error = device, error
                        self.event_retry = time.monotonic() + 5
            event = bool(EVT_DEV.get("path"))
        if "evt" in requested and not event:
            errors["evt"] = self.event_error or "Event recorder unavailable."
        for side in sides:
            if side.SENSOR in requested and side.SENSOR not in available:
                errors[side.SENSOR] = "%s recorder unavailable." % side.NAME
        if not requested:
            raise ValueError("Choose at least one sensor to record.")
        if all(sensor in errors for sensor in requested):
            raise ValueError(" ".join(errors.values()))
        if shutil.disk_usage(DATA).free < MIN_FREE_GB * 1e9:
            raise ValueError("Not enough storage to start a recording. Free at least %d GB." % MIN_FREE_GB)
        click_wall, click_mono = now_wall_ms(), time.monotonic_ns()
        group = time.strftime("g%Y%m%dT%H%M%S", time.localtime(click_wall / 1000))
        gdir = DATA / group
        suffix = 0
        while True:
            if not gdir.exists():
                with self.lock:
                    self.group = gdir.name
                try:
                    gdir.mkdir()
                    break
                except FileExistsError:
                    pass
            suffix += 1
            gdir = DATA / ("%s%03d" % (group, suffix))
        group = gdir.name
        if not self.run_order:
            self.run_order = max((recording_order(g) for g in groups()), default=0)
        self.run_order += 1
        run = {"group": group, "start_click_wall_ms": click_wall, "start_click_mono_ns": click_mono,
               "recording_order": self.run_order,
               "camera_format": c["evt_format"] if event else None,
               "erc_events_per_s": c["evt_erc"] if event else None, "recorder": "evtget" if event else None,
               "event_camera": {"data_format": c["evt_format"], "rate_cap_events_per_s": c["evt_erc"],
                                "biases": {b[0]: c["evt_" + b[0]] for b in EVT_BIASES},
                                "region_of_interest": None if c["evt_roi"] == "off" or not EVT_ROI["ok"] else {
                                    "keeps_events": c["evt_roi"] + " the window", "left": c["evt_roi_x"],
                                    "top": c["evt_roi_y"], "width": c["evt_roi_w"], "height": c["evt_roi_h"]},
                                 "ranges_from": CFG.limits_from} if event else None,
               "rgb": RGBREC.settings() if RGBREC.will_record() else None,
               "thermal": THERMREC.settings() if THERMREC.will_record() else None,
               "imu": IMUREC.settings() if IMUREC.will_record() else None,
               "settings": c,                        # everything chosen on the page for this recording
               "settings_note": "settings = the page's values at Start. What the cameras really used: "
                                "evt-<group>/run.json camera_controls (read back from the event camera) and "
                                "rgb-<group>/run.json picture, controls_sent, camera_reported. Thermal cameras found: "
                                "thermal-<group>/run.json cameras."}
        run.update(requested_sensors=requested, sync_state="recording")
        try:
            write_json(gdir / "run.json", run)
        except OSError:
            with contextlib.suppress(OSError):
                gdir.rmdir()
            raise
        started = []
        if event:
            with self.switch:
                try:
                    if CLOSING.is_set():
                        raise OSError("Dashboard is shutting down.")
                    stop_live_process(self, 5)
                    if CLOSING.is_set():
                        raise OSError("Dashboard is shutting down.")
                    Path(STATUS).unlink(missing_ok=True)
                    proc = self._spawn(["-o", str(gdir / ("evt-" + group)), "--min-free-gb", str(MIN_FREE_GB)], gdir / "evtget.log")
                except (OSError, subprocess.SubprocessError) as e:
                    errors["evt"] = "The event recorder could not start: %s" % e
                    with self.lock:
                        self.event_retry = time.monotonic() + 3
                else:
                    with self.lock:
                        self.proc, self.event_recording, self.event_exit = proc, True, None
                        self.event_error = ""
                    started.append("evt")
        for side in sides:
            if side.SENSOR in requested and side.SENSOR not in errors:
                if side.start_recording(gdir):
                    started.append(side.SENSOR)
                else:
                    with side.lock:
                        errors[side.SENSOR] = side.record_error or "%s recorder did not start." % side.NAME
        if not started:
            for side in (RGBREC, THERMREC, IMUREC):
                side.take_recording()
            for path in (gdir / "evtget.log", gdir / RGBREC.LOG, gdir / THERMREC.LOG, gdir / IMUREC.LOG, gdir / "run.json"):
                with contextlib.suppress(OSError):
                    path.unlink()
            with contextlib.suppress(OSError):
                gdir.rmdir()
            raise ValueError(" ".join(errors.values()))
        run.update(started_sensors=started, sensor_errors=dict(errors))
        try:
            write_json(gdir / "run.json", run)
        except OSError as e:
            with self.lock:
                self.error = "Recording started, but its metadata could not be updated: %s" % e
        with self.lock:
            errors.update(self.sensor_errors)
            self.sensor_errors = errors
            self.mode, self.started_mono = "recording", time.monotonic()
            self.run = run
        return group

    def stop_recording(self, reason="stop click", expected_group=None, *, wait=True):
        with self.lock:
            if self.mode == "starting" and reason == "stop click":
                raise ValueError("The recording is still starting. Try again in a moment.")
            if expected_group is not None and self.group != expected_group:
                return None
            group = self.group
            if self.mode == "finalizing":
                if not wait:
                    return group
                existing_save = self.finished
            elif self.mode != "recording":
                return None
            else:
                existing_save = None
                finished = threading.Event()
                run = dict(self.run, stop_click_wall_ms=now_wall_ms(), stop_click_mono_ns=time.monotonic_ns(), stop_reason=reason)
                failures = dict(self.sensor_errors)
                codes = {"evt": self.event_exit}
                processes = {}
                if self.event_recording:
                    processes["evt"], self.proc = self.proc, None
                    self.event_recording = False
                for side in (RGBREC, THERMREC, IMUREC):
                    proc, code, error = side.take_recording()
                    codes[side.SENSOR] = code
                    if error:
                        failures[side.SENSOR] = error
                    if proc is not None:
                        processes[side.SENSOR] = proc
                self.finished, self.mode = finished, "finalizing"

        if existing_save is not None:
            # This event belongs to the original group even if another recording starts.
            existing_save.wait()
            with self.lock:
                error = self.finalize_errors.get(group)
            if error:
                raise FinalizationError(group, error)
            return group

        args = (group, run, failures, codes, processes, finished)
        if not wait:
            try:
                worker = threading.Thread(target=self._finalize_recording, args=args,
                                          kwargs={"background": True}, daemon=False)
                worker.start()
            except Exception:
                # The request still owns the session if the worker could not start.
                pass
            else:
                return group
        self._finalize_recording(*args)
        return group

    def _finalize_recording(self, group, run, failures, codes, processes, finished, *, background=False):
        gdir = DATA / group
        logs = {"evt": "evtget.log", "rgb": RGBREC.LOG, "thermal": THERMREC.LOG, "imu": IMUREC.LOG}
        statuses = {"evt": STATUS, "rgb": RGBREC.STATUS, "thermal": THERMREC.STATUS, "imu": IMUREC.STATUS}
        error = ""
        try:
            early_exits = set()
            for sensor, proc in processes.items():
                try:
                    if proc.poll() is not None:
                        early_exits.add(sensor)
                    else:
                        interrupt(proc)
                except OSError as e:
                    failures.setdefault(sensor, "Could not interrupt %s: %s" % (sensor, e))
            for sensor, proc in processes.items():
                try:
                    codes[sensor] = proc.wait()
                except (OSError, subprocess.SubprocessError) as e:
                    failures.setdefault(sensor, "Could not wait for %s: %s" % (sensor, e))
            for sensor in processes:
                detail = read_json(statuses[sensor]).get("error")
                if sensor in early_exits or codes[sensor] or detail:
                    outcome = "ended by itself" if sensor in early_exits else "stopped"
                    failures.setdefault(sensor, "%s recorder %s (exit %s): %s" %
                                        (sensor, outcome, codes[sensor], detail or "see " + logs[sensor]))
                elif sensor != "evt":
                    summary = read_json(gdir / ("%s-%s" % (sensor, group)) / "run.json")
                    if summary.get("frames_saved") == 0:
                        failures.setdefault(sensor, "No %s images were saved." % sensor)

            run.update({"evtget_exit_code": codes["evt"], "rgbget_exit_code": codes["rgb"],
                        "mlxget_exit_code": codes["thermal"], "imuget_exit_code": codes["imu"], "sensor_errors": failures, "sync_state": "finalizing"})
            with RUN_JSON:
                write_json(gdir / "run.json", run)
            if any(proc.poll() is None for proc in processes.values()):
                raise OSError("A recorder is still exiting. Its files will be available after it stops.")
            info = write_sync(gdir)
            if info.get("error"):
                raise OSError(info["note"])
        except Exception as e:
            error = "Could not finalize recording %s: %s" % (group, e)
        finally:
            with self.lock:
                pending = [proc for proc in processes.values() if proc.poll() is None]
                if pending:
                    self.unreaped[group] = pending
                if error:
                    self.finalize_errors[group] = error
                for side in (RGBREC, THERMREC, IMUREC):
                    side.finish_recording()
                self.sensor_errors, self.error = failures, error
                self.event_exit, self.run = None, None
                self.mode, self.group, self.started_mono = ("live" if self.proc else "off"), None, None
                self.finished = None
                finished.set()
        if error:
            if background:
                print(error, file=sys.stderr, flush=True)
                return
            raise FinalizationError(group, error)

    def recover_recordings(self):
        """Retry sync for runs interrupted by a reboot, leaving legacy completed runs alone."""
        for gdir in groups():
            if CLOSING.is_set():
                break
            run = read_json(gdir / "run.json")
            if run.get("sync_state") not in ("recording", "finalizing"):
                continue
            try:
                run.setdefault("stop_reason", "interrupted before finalization")
                write_json(gdir / "run.json", run)
                write_sync(gdir)
            except OSError as e:
                print("Could not recover %s: %s" % (gdir.name, e), file=sys.stderr)

    def observe_rp1(self):
        with self.lock:
            run = self.run if self.mode == "recording" else None
        available = (("evt", self.event_available), ("rgb", RGBREC.available),
                     ("thermal", THERMREC.available), ("imu", IMUREC.available))
        in_run = run is not None and any(uses_rp1(sensor) for sensor in run["started_sensors"])
        if not in_run and not any(uses_rp1(sensor) and check() for sensor, check in available):
            return {"state": "skipped"}
        sample = rp1_health()
        if in_run and sample["state"] == "disabled":
            with self.lock:
                if self.mode == "recording" and self.run is run:
                    run.setdefault("rp1_fault", sample)
        return sample

    def watch(self):
        while not CLOSING.wait(1):
            self.observe_rp1()
            with self.lock:
                p = self.proc
                live_exit = False
                if p is not None and not self.switch.locked() and p.poll() is not None:
                    self.proc = None
                    self.event_retry = time.monotonic() + 3
                    if self.event_recording:
                        self.event_exit = p.returncode
                        self.event_recording = False
                        self.sensor_errors["evt"] = "Event recording ended (exit %s): see evtget.log" % p.returncode
                        self.event_error = self.sensor_errors["evt"]
                    else:
                        if self.mode == "live":
                            self.mode = "off"
                        live_exit = True
                        self.event_error = "Event camera stopped (exit %s)." % p.returncode
                group = self.group if self.mode == "recording" else None
                recorders_active = self.event_recording
                exits = [self.event_exit]
                if group:
                    for side in (RGBREC, THERMREC, IMUREC):
                        with side.lock:
                            exits.append(side.rec_code)
                            recorders_active = recorders_active or side.mode == "recording"
                            if side.record_error:
                                self.sensor_errors[side.SENSOR] = side.record_error
                retry = self.proc is None and self.mode not in ("starting", "finalizing") and time.monotonic() >= self.event_retry
            if live_exit:
                why = self._why()
                if why:
                    with self.lock:
                        if self.proc is None and not self.switch.locked():
                            self.event_error = why
            elif p is not None and self.event_error and read_telemetry(STATUS)[0]:
                with self.lock:
                    if self.proc is p:
                        self.event_error = ""
            reason = ""
            if group:
                try:
                    low_disk = shutil.disk_usage(DATA).free < MIN_FREE_GB * 1e9
                except OSError:
                    low_disk = True
                if LOW_STORAGE_EXIT in exits or low_disk:
                    reason = "low storage or recording disk unavailable"
                elif not recorders_active:
                    reason = "all recorders stopped"
            if reason:
                try:
                    self.stop_recording(reason=reason, expected_group=group)
                except FinalizationError as e:
                    print(e, file=sys.stderr, flush=True)
            elif retry:
                self.start_live()

    def stop_live_for_shutdown(self):
        with self.switch:
            with self.lock:
                if self.event_recording:
                    return
            stop_live_process(self, 5)


class SideRecorder:
    """Owns the one recorder process of a camera that records next to the event camera: live-only when idle,
    recording when ticked. The class of each camera says which program it is and how to call it."""
    SENSOR = NAME = LOG = STATUS = WANT = ""             # folder name, name in messages, log file, status file, setting

    def __init__(self):
        self.lock = threading.RLock()
        self.switch = threading.Lock()
        self.proc = None
        self.mode = "off"            # off | live | recording
        self.error = ""
        self.record_error = ""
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

    def snapshot(self, group=None):
        with self.lock:
            proc, mode, error, record_error = self.proc, self.mode, self.error, self.record_error
        status, stale = {}, False
        if proc is not None:
            status, stale = (self.status(), False) if proc.poll() is not None else read_telemetry(self.STATUS)
        with self.lock:
            if self.proc is not proc or self.mode != mode:
                proc, mode, error, record_error = self.proc, self.mode, self.error, self.record_error
                status, stale = {}, False
        if mode == "recording":
            record_error = record_error or status.get("error") or ""
            directory = DATA / group / ("%s-%s" % (self.SENSOR, group)) if group else None
            if not record_error and proc is not None and proc.poll() is not None:
                record_error = "%s recording ended (exit %s): see %s" % (self.NAME, proc.returncode, self.LOG)
            if record_error:
                mode, status = "off", {}
            elif stale:
                mode = "stale"
            elif not recording_ready(self.SENSOR, status, directory):
                mode = "starting"
        elif proc is not None and proc.poll() is not None:
            mode = "off"
        elif mode == "live":
            if stale:
                mode = "stale"
            elif not status and uses_rp1(self.SENSOR):
                mode = "starting"
        return mode, record_error or status.get("error") or error, status, record_error

    def _spawn(self, args, log_path=None):
        log = open(log_path, "ab") if log_path else subprocess.DEVNULL
        try:
            return subprocess.Popen(self.command() + args, stdout=log, stderr=log)
        finally:
            if log_path:
                log.close()

    def _stop_proc(self, timeout):
        return stop_live_process(self, timeout)

    def start_live(self, restart=False):
        if REC.pending_writers() or not self.available():
            return
        with self.switch:
            with self.lock:
                if (CLOSING.is_set() or self.mode in ("recording", "finalizing")
                        or (self.proc is not None and not restart)
                        or (not restart and time.monotonic() < self.retry_at)):
                    return
            try:
                self._stop_proc(10)
                if CLOSING.is_set():
                    return
                if rp1_blocks_live(self.SENSOR):
                    with self.lock:
                        self.retry_at = time.monotonic() + 5
                    return
                Path(self.STATUS).unlink(missing_ok=True)
                if CLOSING.is_set():
                    return
                proc = self._spawn(["-l"])
                with self.lock:
                    self.proc, self.mode = proc, "live"
            except (OSError, ValueError, subprocess.SubprocessError) as e:
                with self.lock:
                    self.error = "%s live view could not start: %s" % (self.NAME, e)
                    self.retry_at = time.monotonic() + 5

    def start_recording(self, gdir):
        with self.switch:
            with self.lock:
                self.rec_code, self.record_error = None, ""
            if not self.will_record():
                return False
            try:
                if CLOSING.is_set():
                    raise OSError("Dashboard is shutting down.")
                self._stop_proc(10)
                if CLOSING.is_set():
                    raise OSError("Dashboard is shutting down.")
                Path(self.STATUS).unlink(missing_ok=True)
                proc = self._spawn(["-o", str(gdir / ("%s-%s" % (self.SENSOR, gdir.name))),
                                    "--min-free-gb", str(MIN_FREE_GB)], gdir / self.LOG)
            except (OSError, ValueError, subprocess.SubprocessError) as e:
                with self.lock:
                    self.error = self.record_error = "%s recorder could not start: %s" % (self.NAME, e)
                    self.retry_at = time.monotonic() + 5
                return False
            with self.lock:
                self.proc, self.mode, self.error = proc, "recording", ""
            return True

    def take_recording(self):
        with self.lock:
            code, error = self.rec_code, self.record_error
            self.rec_code, self.record_error = None, ""
            proc = None
            if self.mode == "recording":
                proc, self.proc = self.proc, None
                self.mode = "finalizing"
            return proc, code, error

    def finish_recording(self):
        with self.lock:
            if self.mode == "finalizing":
                self.mode = "off"
                self.retry_at = 0

    def stop_all(self, live_only=False):
        """The dashboard is closing: stop, and keep watch() from bringing the live view back."""
        with self.switch:
            with self.lock:
                self.retry_at = float("inf")
                if live_only and self.mode == "recording":
                    return
            self._stop_proc(10)
            with self.lock:
                if self.mode != "finalizing":
                    self.mode = "off"

    def watch(self):
        """Bring the live view back if the recorder stops; say why if the camera is missing."""
        while not CLOSING.wait(1):
            with self.lock:
                if self.switch.locked():
                    continue
                p = self.proc
                exited = p is not None and p.poll() is not None
                check_status = p is not None and (exited or (self.mode == "live" and self.error))
            status = (self.status() if exited else read_telemetry(self.STATUS)[0]) if check_status else {}
            with self.lock:
                if self.proc is not p or self.switch.locked():
                    continue
                if exited:
                    self.proc = None
                    missing = p.returncode == 4
                    why = status.get("error")
                    if self.mode == "recording":
                        self.rec_code = p.returncode
                        self.record_error = "%s recording ended by itself (exit %s): %s" % (
                            self.NAME, p.returncode, why or "see " + self.LOG)
                        self.error = self.record_error
                    else:
                        self.error = why or ("%s camera not found" % self.NAME if missing else
                                             "%s live view stopped (exit %s)." % (self.NAME, p.returncode))
                    self.mode = "off"
                    self.retry_at = time.monotonic() + (30 if missing else 3)
                elif status.get("mode") == "live":
                    self.error = ""
                retry = self.proc is None and self.mode == "off" and time.monotonic() >= self.retry_at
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
                    "model": c["rgb_detect"], "min_score": c["rgb_detect_min"], "max_objects_per_image": c["rgb_detect_max"],
                    "save_annotated": c["rgb_detect_annotated"]}}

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
            if c["rgb_detect_annotated"]:
                cmd += ["--save-annotated"]
        return cmd + ["--preview", RGB_PREVIEW, "--preview-fps", str(c["rgb_view_fps"]), "--status", RGB_STATUS] + shlex.split(RGB_ARGS)


class ThermalRecorder(SideRecorder):
    """The thermal cameras behind the mux: mlxget_pi."""
    SENSOR, NAME, LOG, STATUS, WANT = "thermal", "Thermal", "mlxget.log", THERMAL_STATUS, "record_thermal"

    def available(self):
        return THERMAL and bool(shutil.which(MLXGET))

    def settings(self):
        c = CFG.get()
        return {"recorder": "mlxget_pi", "mux_ports_left_to_right": [int(p) for p in c["thermal_ports"].split(",")],
                "images_per_s": 4, "format": c["thermal_format"]}

    def command(self):
        c = CFG.get()
        return [MLXGET, "--ports", c["thermal_ports"], "--format", c["thermal_format"], "--view", THERMAL_VIEW, "--status", THERMAL_STATUS]


class ImuRecorder(SideRecorder):
    """The IMU behind the same mux: imuget_pi."""
    SENSOR, NAME, LOG, STATUS, WANT = "imu", "IMU", "imuget.log", IMU_STATUS, "record_imu"

    def available(self):
        return IMU and os.path.exists(IMUGET)

    def settings(self):
        return {"recorder": "imuget_pi", "mux_port": int(CFG["imu_port"])}

    def command(self):
        return [sys.executable, "-u", IMUGET, "--port", CFG["imu_port"], "--status", IMU_STATUS] + shlex.split(IMU_ARGS)


CFG = Settings()
LIVE_LOG = STATUS + ".log"       # what evtget printed in the live view (why it stopped, if it did)
REC = Recorder()
RGBREC = RgbRecorder()
THERMREC = ThermalRecorder()
IMUREC = ImuRecorder()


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
    try:
        free = round(shutil.disk_usage(DATA).free / 1e9, 1)
    except OSError:
        free = None
    ssid = ""
    for line in read_cmd(["nmcli", "-t", "-f", "active,ssid", "dev", "wifi", "list", "--rescan", "no"]).splitlines():
        if line.startswith("yes:"):
            ssid = line[4:]
    ips = read_cmd(["hostname", "-I"]).split()
    return {"temp_c": temp, "disk_free_gb": free, "wifi": ssid, "ip": ips[0] if ips else ""}


STATUS_LOCK = threading.Lock()
STATUS_READINGS = (0, {}, {})


def device_readings():
    global STATUS_READINGS
    with STATUS_LOCK:
        stamp, power, system = STATUS_READINGS
        if not stamp or time.monotonic() - stamp >= 5:
            power, system = power_status(), system_status()
            STATUS_READINGS = time.monotonic(), power, system
        return power, system


def read_telemetry(path):
    # Writers replace the status atomically. Read the mtime from the same inode as the JSON.
    # Live and recording heartbeats normally arrive at least once a second after initialization.
    try:
        with open(path) as f:
            if time.time() - os.fstat(f.fileno()).st_mtime > 10:
                return {}, True
            value = json.load(f)
        return (value if isinstance(value, dict) else {}), False
    except (OSError, ValueError):
        return {}, False


def read_json(path):
    try:
        v = json.loads(Path(path).read_text())
        return v if isinstance(v, dict) else {}
    except (OSError, ValueError):
        return {}


def recording_ready(sensor, status, directory=None):
    if sensor == "evt":
        if status.get("recording") is True or (status.get("recording") is None and "events_per_s" in status):
            return True
        if directory is not None:
            with contextlib.suppress(OSError):
                return (directory / "events.raw").stat().st_size > 0
    elif sensor == "imu":
        return status.get("mode") == "recording" and bool(status.get("samples"))
    else:
        if status.get("mode") == "recording":
            return True
        if directory is not None:
            pattern = pisync.RGB_RE if sensor == "rgb" else pisync.THERMAL_RE
            with contextlib.suppress(OSError):
                with os.scandir(directory) as entries:
                    return any(pattern.fullmatch(f.name) and f.is_file() and f.stat().st_size > 0 for f in entries)
    return False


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
    valid = (g for g in DATA.glob("g*") if re.fullmatch(r"g[0-9T]+Z?", g.name) and g.is_dir())
    return sorted(valid, key=lambda g: (recording_order(g), g.name), reverse=True)


PREVIEWS, PREVIEW_LOCK, PREVIEW_OPEN = preview.Cache(), threading.Lock(), {}


def preview_of(group, what):
    """What the page's preview needs of a finished recording: "info" (JSON), "cover" or "<sensor>-<sheet>" (JPEG).
    One is made at a time, and none during a recording: the cameras come first."""
    look = {"evt_rotate": int(CFG["evt_view_rotate"]), "evt_mirror": bool(CFG["evt_view_mirror"]),
            "thermal_rotate": int(CFG["thermal_rotate"])}
    key = (group, what, *look.values())
    data = PREVIEWS.get(key)
    if data is not None:
        return data
    with PREVIEW_LOCK:
        data = PREVIEWS.get(key)                       # made while this request waited
        if data is not None:
            return data
        with REC.lock:
            if REC.mode in ("starting", "recording", "finalizing") or REC.busy(group):
                raise BlockingIOError("Previews are paused while recording.")
        gdir = DATA / group
        if what == "cover":
            data = preview.cover(gdir, look)
        else:
            if PREVIEW_OPEN.get("key") != (group, look):    # the newest one stays open: its lists of times are read once
                PREVIEW_OPEN.clear()
                PREVIEW_OPEN.update(recording=preview.Recording(gdir, look), key=(group, look))
            rec = PREVIEW_OPEN["recording"]
            data = json.dumps(rec.describe()).encode() if what == "info" else rec.sheet(*what.split("-"))
        PREVIEWS.put(key, data)
        return data


def recording_order(group):
    order = read_json(group / "run.json").get("recording_order")
    return order if type(order) is int else 0


def recordings():
    """One row per sensor folder (evt-, rgb-, thermal-, imu-, sync-<group>), newest recording first."""
    out = []
    for g in groups():
        with REC.lock:
            active = REC.mode in ("starting", "recording") and REC.group == g.name
            finalizing = (REC.mode == "finalizing" and REC.group == g.name
                          or g.name in REC.unreaped and REC.busy(g.name))
            active_errors = dict(REC.sensor_errors) if active else {}
            event_recording = active and REC.event_recording
            finalization_error = REC.finalize_errors.get(g.name)
        run = read_json(g / "run.json")
        errors = active_errors if active else run.get("sensor_errors") or {}
        session_note = finalization_error or (run.get("sync") or {}).get("note", "")
        if not session_note and not active and not finalizing and run.get("sync_state") in ("recording", "finalizing"):
            session_note = "Finalization was interrupted; download contains the available files."
        start, stop = run.get("start_click_wall_ms"), run.get("stop_click_wall_ms")
        base = {"group": g.name, "label": run.get("name") or "", "started_ms": start, "finished_ms": stop,
                 "session_state": "recording" if active else "finalizing" if finalizing else "finished",
                 "session_note": session_note}
        start_mono, stop_mono = run.get("start_click_mono_ns"), run.get("stop_click_mono_ns")
        clicks_s = (stop_mono - start_mono) / 1e9 if start_mono and stop_mono else (stop - start) / 1000 if start and stop else None
        for sensor, side in (("evt", None), ("rgb", RGBREC), ("thermal", THERMREC), ("imu", IMUREC)):
            q = {}
            stale = False
            sensor_error = errors.get(sensor)
            if active and side:
                mode, _, q, record_error = side.snapshot()
                stale = mode == "stale"
                sensor_error = sensor_error or record_error
                if mode != "recording":
                    q = {}
            elif sensor == "evt" and event_recording:
                q, stale = read_telemetry(STATUS)
            d = pisync.sensor_dir(g, sensor)
            if d is None:
                if sensor_error or sensor in (run.get("requested_sensors") or []):
                    state = "failed" if sensor_error else "finalizing" if finalizing else "starting" if active else "failed"
                    out.append(dict(base, name="%s-%s" % (sensor, g.name), state=state, note=sensor_error or ""))
                continue
            r = read_json(d / "run.json")
            if side and r.get("frames_saved") is not None:      # thousands of images: don't walk them
                files, size = r["frames_saved"] + 2, (r.get("mb_written") or 0) * 1e6
                if sensor == "rgb":
                    annotations = r.get("annotations") or {}
                    files += bool(r.get("detection")) + (annotations.get("saved") or 0) + bool(annotations.get("index"))
                dropped = r.get("frames_dropped_queue_full") or 0
            elif side and active and sensor != "imu":
                files, size, dropped = q.get("saved"), (q.get("mb_written") or 0) * 1e6, q.get("dropped") or 0
            else:
                files, size = dir_stats(d)
                dropped = (r.get("buffers_dropped_by_driver") or 0) + (r.get("buffers_dropped_queue_full") or 0)
            if sensor_error:
                state = "failed"
            elif finalizing:
                state = "finalizing"
            elif active:
                state = "telemetry stale" if stale else "recording" if recording_ready(sensor, q, d) else "starting"
                if stale or state == "starting":
                    files = size = None
            else:
                state = ("done" if r and run.get("sync_state") not in ("recording", "finalizing")
                         else "stopped early (no summary)")
            if dropped:
                state += ", %d dropped" % dropped
            out.append(dict(base, name="%s-%s" % (sensor, g.name), duration_s=r.get("duration_s") or clicks_s,
                             files=files, size_mb=round(size / 1e6, 1) if size is not None else None,
                             state=state, note=sensor_error or ""))
        sync = run.get("sync") or {}
        if sync.get("written"):
            n, size = dir_stats(g / ("sync-" + g.name))
            out.append(dict(base, name="sync-" + g.name, duration_s=None, files=n, size_mb=round(size / 1e6, 2),
                            state="%s of %s images paired" % (sync.get("paired"), sync.get("rows"))))
    return out


# ---------------------------------------------------------------- web
PAGE = """<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<meta name="theme-color" content="#f8f6f1">
<title>DalilSENSE Pi recorder</title>
<style>
:root {
 color-scheme: light;
 --paper: #f8f6f1;
 --field: #fffdf9;
 --ink: #1d1c1a;
 --muted: #625f57;
 --rule: #d6d2c9;
 --line: #827e74;
 --green: #1f4a3a;
 --red: #8e2a1f;
 --gutter: 1rem;
 --tap: 2.75rem;
 background: var(--paper);
 -webkit-text-size-adjust: 100%;
}
*, *::before, *::after { box-sizing: border-box; }
[hidden] { display: none !important; }
body {
 max-width: 68rem;
 margin: 0 auto;
 padding: 0 calc(var(--gutter) + env(safe-area-inset-right, 0px)) 0
  calc(var(--gutter) + env(safe-area-inset-left, 0px));
 color: var(--ink);
 font: 1rem/1.5 system-ui, -apple-system, "Segoe UI", sans-serif;
 overflow-wrap: break-word;
}
a { color: var(--green); text-underline-offset: .2em; }
button, a, summary, .svc-toggle { touch-action: manipulation; }
:focus-visible { outline: 3px solid var(--ink); outline-offset: 3px; }
img, canvas { display: block; max-width: 100%; }
p { margin: 0; }
h1, h2, h3 { margin: 0; line-height: 1.2; }
h1 { font: 600 1.65rem/1.2 Georgia, serif; }
h2 { font-size: 1.2rem; font-weight: 650; }
h3 { font-size: 1rem; }
code { overflow-wrap: anywhere; }
.muted { color: var(--muted); }
.masthead {
 display: flex; align-items: center; justify-content: space-between; flex-wrap: wrap;
 gap: .25rem 1rem; padding: calc(.75rem + env(safe-area-inset-top, 0px)) 0 .75rem;
 border-bottom: 2px solid var(--ink);
}
.masthead a, .dl-latest { display: inline-flex; align-items: center; min-height: var(--tap); font-size: .9375rem; }
main > section { margin-top: 2rem; }
#control-bar { margin-top: 1.25rem; }
.status-line {
 display: flex; align-items: baseline; flex-wrap: wrap; gap: .25rem .75rem;
 margin-top: .4rem; color: var(--muted); font-size: .9375rem;
}
#p-state { display: inline-flex; align-items: center; gap: .45rem; }
#p-state::before {
 content: ""; flex: none; width: .5rem; height: .5rem;
 border-radius: 50%; background: var(--green);
}
#p-state.rec, #p-state.warn, #rec-time { color: var(--red); }
#p-state.rec::before, #p-state.warn::before { background: currentColor; }
#rec-time { font-variant-numeric: tabular-nums; }
#rec-time:empty { display: none; }
.step { margin: .5rem 0; color: var(--muted); }
.control-row { display: flex; flex-direction: column; gap: .5rem; margin-top: .75rem; }
.sensors { min-width: 0; margin: 0; padding: 0; border: 0; }
.sensors legend { padding: 0; color: var(--muted); font-size: .875rem; }
.sensor-options { display: flex; flex-wrap: wrap; gap: 0 1rem; }
.svc-toggle, .fld.chk { display: inline-flex; align-items: center; gap: .5rem; min-height: var(--tap); }
.svc-toggle { cursor: pointer; }
input[type=checkbox] { flex: none; width: 1.125rem; height: 1.125rem; margin: 0; accent-color: var(--green); }
button {
 min-height: var(--tap); padding: .5rem .9rem; border: 1px solid var(--line);
 border-radius: 4px; background: var(--field); color: var(--ink); font: inherit; cursor: pointer;
}
button:disabled { color: var(--muted); cursor: not-allowed; }
button:not(:disabled):active { filter: brightness(.9); }
#btn-start, #btn-stop {
 width: 100%; min-height: 3rem; padding: .65rem 1.3rem; border-color: transparent;
 color: #fff; font-weight: 650;
}
#btn-start { background: var(--green); }
#btn-stop { background: var(--red); }
#btn-start:disabled, #btn-stop:disabled { background: #e6e2da; color: var(--muted); }
#banner {
 margin-top: .75rem; padding: .65rem .75rem; border-left: 3px solid var(--red);
 background: #f5e8e4; color: #6e1f17; overflow-wrap: anywhere;
}
.disclosures { margin-top: 1rem; border-top: 1px solid var(--rule); }
.disclosures > details { border-bottom: 1px solid var(--rule); }
.disclosures > details[open] { padding-bottom: 1rem; }
summary { min-height: var(--tap); padding: .65rem 0; cursor: pointer; }
.disclosures summary { font-weight: 600; }
.hint { max-width: 68ch; margin: .5rem 0; color: var(--muted); font-size: .9375rem; }
#sensor-settings h3 { margin-top: 1.25rem; padding-top: .75rem; border-top: 1px solid var(--rule); }
.fields {
 display: grid; grid-template-columns: repeat(auto-fit, minmax(min(100%, 15rem), 1fr));
 align-items: end; gap: .75rem 1.25rem; margin: .75rem 0;
}
.fields h4 { grid-column: 1/-1; margin: .5rem 0 0; font-size: .875rem; }
.fld { display: flex; flex-direction: column; gap: .25rem; min-width: 0; font-size: .9375rem; }
.fld.chk { flex-direction: row; }
.fld.chg > span { font-weight: 650; }
.fld.chg > span::after {
 content: ""; display: inline-block; width: .4rem; height: .4rem;
 margin-left: .35rem; border-radius: 50%; background: var(--green);
}
.fld input:not([type=checkbox]), .fld select {
 width: 100%; min-height: var(--tap); min-width: 0; padding: .5rem;
 border: 1px solid var(--line); border-radius: 4px; background: var(--field); color: var(--ink); font: 1rem system-ui, sans-serif;
}
.fld :is(input, select):disabled { opacity: .65; }
.set-row { display: flex; align-items: center; flex-wrap: wrap; gap: .5rem 1rem; margin: .75rem 0; }
.diag-list {
 display: grid; grid-template-columns: repeat(auto-fit, minmax(min(100%, 16rem), 1fr)); gap: .5rem 1.5rem;
 color: var(--muted); overflow-wrap: anywhere; font-size: .9375rem; font-variant-numeric: tabular-nums;
}
.diag-list .rec { color: var(--red); }
.section-head {
 display: flex; align-items: center; flex-wrap: wrap; justify-content: space-between;
 gap: .25rem 1rem; padding: .75rem 0; border-top: 1px solid var(--ink);
}
.feeds { display: grid; grid-template-columns: minmax(0, 1fr); gap: 1.25rem; }
.feed-card { min-width: 0; margin: 0; }
.feed-card figcaption {
 display: flex; align-items: baseline; justify-content: space-between; flex-wrap: wrap;
 gap: .125rem .75rem; margin-bottom: .45rem; font-weight: 600;
}
.feed-card :is(img, canvas) { width: 100%; height: auto; background: #262522; object-fit: contain; }
#feed-evt { aspect-ratio: 1; image-rendering: pixelated; }
#feed-rgb { aspect-ratio: 4/3; }
#feed-thermal { max-height: 22rem; }
#card-thermal > div { max-width: 46rem; }
#cams-thermal {
 display: grid; grid-auto-flow: column; grid-auto-columns: minmax(0, 1fr); gap: .25rem;
 padding: 0; margin: .35rem 0 0; list-style: none; text-align: center; color: var(--muted);
 font-size: .8125rem; font-variant-numeric: tabular-nums;
}
#cams-thermal strong { display: block; color: var(--ink); }
#cams-thermal .gone, .st.running { color: var(--red); }
#imu-now { width: 100%; border-collapse: collapse; font-size: .9375rem; font-variant-numeric: tabular-nums; }
#imu-now th, #imu-now td { padding: .35rem .4rem; text-align: left; font-weight: 400; border-top: 1px solid var(--rule); }
#imu-now thead th { border: 0; font-weight: 600; }
#imu-now .num { text-align: right; }
.st, .feed-note { color: var(--muted); font-size: .875rem; font-weight: 400; }
.st.live { color: var(--green); }
.feed-note { margin-top: .35rem; }
.feed-note:empty { display: none; }
.feed-placeholder { padding: 1.5rem .75rem; background: #ede9e1; color: var(--muted); text-align: center; }
.session-list { border-top: 1px solid var(--rule); }
.session-list:empty { display: none; }
.session { padding: .9rem 0 .35rem; border-bottom: 1px solid var(--rule); }
.session-main { display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: .35rem .75rem; }
.session-main > :first-child { min-width: 0; }
.session-title { font-size: 1.0625rem; overflow-wrap: anywhere; }
.session-meta, .stream-row {
 display: flex; flex-wrap: wrap; align-items: baseline; gap: .2rem .65rem;
 color: var(--muted); font-size: .875rem; font-variant-numeric: tabular-nums;
}
.session-meta { margin-top: .2rem; }
.session-action:empty { display: none; }
.session-action a {
 display: inline-flex; align-items: center; min-height: var(--tap); padding: .35rem .7rem;
 border: 1px solid var(--green); border-radius: 4px; text-decoration: none; font-weight: 600;
}
.session-head { display: flex; align-items: center; gap: .75rem; }
.session-head > div { min-width: 0; }
.cover { flex: none; width: 6rem; min-height: 0; padding: 0; border: 0; background: #ede9e1; overflow: hidden; }
.cover img { width: 6rem; height: 4.5rem; object-fit: cover; }
.session-action { display: flex; flex-wrap: wrap; gap: .5rem; }
.session-action button { border-color: var(--green); color: var(--green); font-weight: 600; }
.player { margin: .75rem 0 .5rem; }
.player-views { display: flex; flex-wrap: wrap; gap: .5rem; align-items: flex-start; }
.player-views canvas { height: auto; background: #ede9e1; }
.player-views canvas[data-sensor=rgb] { width: 100%; }
.player-views canvas[data-sensor=evt] { flex: 1 1 0; width: 40%; min-width: 0; }
.player-views canvas[data-sensor=thermal] { flex: 1.6 1 0; width: 55%; min-width: 0; }
.player input[type=range] { display: block; width: 100%; height: var(--tap); margin: 0; accent-color: var(--green); touch-action: pan-y; }
.player-move { width: 100%; height: 2.5rem; margin-top: .5rem; }
.player-row { display: flex; align-items: center; flex-wrap: wrap; gap: .5rem; }
.player-play { min-width: 5.5rem; }
.player-time { margin-left: auto; font-variant-numeric: tabular-nums; }
.session-details { color: var(--muted); font-size: .9375rem; }
.stream-list { padding-left: .75rem; border-left: 2px solid var(--rule); }
.stream-row { padding: .4rem 0; }
.stream-row strong { color: var(--ink); }
.stream-row + .stream-row { border-top: 1px solid var(--rule); }
.session-links { display: flex; align-items: center; flex-wrap: wrap; gap: .25rem 1rem; }
.session-links a { display: inline-flex; align-items: center; min-height: var(--tap); }
.rename { padding: .4rem .25rem; border-color: transparent; background: transparent; color: var(--green); text-decoration: underline; }
.tag { color: var(--muted); font-weight: 600; }
.tag.ok { color: var(--green); }
.tag.rec, .tag.warn { color: var(--red); }
#sessions-empty { padding: .5rem 0 1rem; }
.partners {
 display: flex; flex-wrap: wrap; align-items: center; gap: 1rem 1.75rem;
 margin-top: 2.5rem; padding: 1.25rem 0 calc(1.25rem + env(safe-area-inset-bottom, 0px));
 border-top: 1px solid var(--rule);
}
.partners img { width: auto; height: auto; max-width: 8rem; max-height: 1.9rem; object-fit: contain; }
@media (hover: hover) and (pointer: fine) {
 a:hover { text-decoration-thickness: 2px; }
 #btn-start:not(:disabled):hover, #btn-stop:not(:disabled):hover { filter: brightness(.88); }
}
@media (min-width: 40rem) {
 :root { --gutter: 1.5rem; }
 .control-row { flex-direction: row; flex-wrap: wrap; align-items: flex-end; justify-content: space-between; gap: .75rem 1.5rem; }
 .sensor-options { gap: 0 1.5rem; }
 #btn-start, #btn-stop { min-width: 12rem; width: auto; }
 .feeds { grid-template-columns: minmax(0, 3fr) minmax(0, 4fr); gap: 1.5rem; }
 #card-thermal, #card-imu { grid-column: 1/-1; }
 #imu-now { max-width: 46rem; }
 .player { max-width: 46rem; }
 .player-views canvas[data-sensor=rgb] { flex: 1.9 1 0; width: 50%; min-width: 0; }
 .player-views canvas[data-sensor=evt] { flex: 1.42 1 0; width: 35%; }
 .player-views canvas[data-sensor=thermal] { flex: none; width: 22rem; }
 .feeds:has(#card-rgb[hidden]) #card-thermal { grid-column: auto; }
}
@media (min-width: 64rem) {
 :root { --gutter: 2rem; }
 main > section { margin-top: 2.5rem; }
}
</style></head><body>
<header class="masthead">
<h1>DalilSENSE</h1>
<a href="#recordings">Recordings</a>
</header>

<main>
<section id="control-bar" aria-labelledby="record-heading">
<h2 id="record-heading">Record</h2>
<div class="status-line">
<span id="p-state" role="status">Connecting&hellip;</span>
<span id="rec-time" role="timer"></span>
</div>
<p class="step" id="step" hidden></p>
<div class="control-row">
<fieldset class="sensors">
<legend>Sensors to record</legend>
<div class="sensor-options">
<label class="svc-toggle"><input type="checkbox" id="sel-evt" aria-label="Event camera" checked disabled> Event</label>
<label class="svc-toggle" id="rgb-toggle" hidden><input type="checkbox" id="sel-rgb" aria-label="RGB camera"> RGB</label>
<label class="svc-toggle" id="thermal-toggle" hidden><input type="checkbox" id="sel-thermal" aria-label="Thermal cameras"> Thermal</label>
<label class="svc-toggle" id="imu-toggle" hidden><input type="checkbox" id="sel-imu"> IMU</label>
</div>
</fieldset>
<div class="actions">
<button id="btn-start" type="button" disabled>Start recording</button>
<button id="btn-stop" type="button" disabled hidden>Stop recording</button>
</div>
</div>
<p id="banner" role="alert" hidden></p>
<div class="disclosures">
<details id="sensor-settings">
<summary id="set-summary">Camera settings</summary>
<p class="hint">Settings are saved to the Pi for the next recording. A dot marks a change from the default.</p>
<div id="rgb-settings" hidden>
<h3>RGB camera</h3>
<form id="f-rgb" class="fields" onsubmit="return false"></form>
<p class="set-row"><button type="button" id="reset-rgb" class="reset">RGB camera back to defaults</button> <span id="msg-rgb" class="muted" role="status"></span></p>
<p class="hint" id="detect-hint">Detection runs on the camera. Clean RGB images are always saved when recording RGB. With “Save annotated frames” on, the download also includes matching copies with boxes under <code>annotated/</code>. Exact-frame detections are listed in <code>detections.csv</code>.</p>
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
<div id="imu-settings" hidden>
<h3>IMU</h3>
<form id="f-imu" class="fields" onsubmit="return false"></form>
<p class="set-row"><button type="button" id="reset-imu" class="reset">IMU back to defaults</button> <span id="msg-imu" class="muted" role="status"></span></p>
<p class="hint">The IMU measures movement: acceleration and turning about 100 times per second, and the compass about 10 times. "Mux port" is the number printed next to the mux socket it is plugged into. X, Y and Z are the directions printed on the board; in the sensor head X points down, Y to the wearer's left and Z forward.</p>
</div>
<h3>Event camera</h3>
<form id="f-evt" class="fields" onsubmit="return false"></form>
<p class="set-row"><button type="button" id="reset-evt" class="reset">Event camera back to defaults</button> <span id="msg-evt" class="muted" role="status"></span></p>
<p class="hint">Biases are the sensor's own tuning numbers (ranges from <span id="limits-from">&hellip;</span>). Raising <code>bias_diff_on</code> or <code>bias_diff_off</code> needs a larger brightness change for an event (fewer events, less noise); raising <code>bias_refr</code> changes how soon a pixel can fire again; <code>bias_hpf</code> and <code>bias_fo</code> filter slow drift and fast noise; <code>bias_diff</code> is the reference level and is normally left alone. Keep one set of biases for a whole study. A region of interest makes the camera report only the events inside (or outside) one window. The data format changes the files: use EVT3 unless the software reading them needs another.</p>
<p class="hint">The event camera has no frames per second: it reports every brightness change as it happens, up to <span id="erc">&hellip;</span> events per second. After each recording, <code>sync.csv</code> lists for every RGB image the event data (and the thermal images) recorded at that moment.</p>
</details>
<details id="diagnostics">
<summary>Device status</summary>
<div class="diag-list">
<div id="p-wifi">Wi-Fi: checking&hellip;</div>
<div id="p-power">Power: checking&hellip;</div>
<div id="p-temp"></div>
<div id="p-disk"></div>
<div id="p-previews" hidden></div>
<div id="p-capture" hidden></div>
<div id="p-rgb-notes" hidden></div>
</div>
</details>
</div>
</section>

<section id="live-views" aria-labelledby="live-heading">
<div class="section-head"><h2 id="live-heading">Live view</h2></div>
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
<figure class="feed-card" id="card-imu" hidden>
<figcaption>IMU <span id="st-imu" class="st">&hellip;</span></figcaption>
<table id="imu-now" hidden><thead><tr><th></th><th class="num">X</th><th class="num">Y</th><th class="num">Z</th></tr></thead><tbody></tbody></table>
<p id="ph-imu" class="feed-placeholder">not running</p>
<p id="note-imu" class="feed-note"></p>
</figure>
</div>
</section>

<section id="recordings" aria-labelledby="recordings-heading">
<div class="section-head">
<h2 id="recordings-heading">Recordings</h2>
<a id="dl-latest" class="dl-latest" href="/download/latest.tar" hidden>Download latest</a>
</div>
<div id="sessions" class="session-list"></div>
<p id="sessions-empty" class="muted" hidden>No recordings yet.</p>
</section>
</main>

<footer class="partners">
<img src="/logos/impactlab.png" alt="ImpactLab" width="158" height="40" loading="lazy">
<img src="/logos/cmu-qatar.webp" alt="Carnegie Mellon University Qatar">
<img class="logo-cs" src="/logos/cs-cmu-qatar.webp" alt="Computer Science, Carnegie Mellon University in Qatar">
<img class="logo-s3d" src="/logos/s3d.png" alt="Software and Societal Systems Department">
</footer>

<script>
const $=id=>document.getElementById(id);
let recording=false,starting=false,finalizing=false,online=false,lastSet='',savingSelection=false,action='',actionError='';
let settingsTail=Promise.resolve(true),settingCount=0,settingFailed=false,pollRequest=null,pollVersion=0;
let activeGroup=null,actionStatus=null;
// Live views. Every frame comes with the time the camera took it (the Pi's clock). Frames wait a moment
// (LIVE.delay) and are drawn on a steady clock, so uneven arrival over Wi-Fi does not show; both views use
// the same clock, so they stay in step. LIVE.base = smallest (arrival time - camera time) seen = the fastest trip.
const OLD=new URLSearchParams(location.search).get('preview')==='mjpeg'||!(window.ReadableStream&&window.createImageBitmap&&window.AbortController);
const LIVE={base:null,delay:.12,last:0,views:{},showDet:true};
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
function mkView(name,id){const v={name,el:$(id),on:false,q:[],late:[],shown:0,fps:0,ctl:null,ctx:null,seen:0,frame:0,retry:0};LIVE.views[name]=v;
 if(OLD){const im=document.createElement('img');im.id=id;im.alt=v.el.getAttribute('aria-label');im.hidden=v.el.hidden;v.el.replaceWith(im);v.el=im;
  im.onerror=()=>{clearTimeout(v.retry);v.retry=setTimeout(()=>{if(v.on&&!document.hidden)refreshView(v);},2000);};}
 else{v.ctx=v.el.getContext('2d');pump(v);}}
function refreshView(v){if(OLD){
  clearTimeout(v.retry);
  if(v.on&&!document.hidden)v.el.src='/stream/'+v.name+'?'+Date.now();else v.el.removeAttribute('src');
 }else if(v.ctl&&(!v.on||document.hidden))v.ctl.abort();}
function setView(name,on){const v=LIVE.views[name];if(v.on===on)return;v.on=on;v.frame=performance.now();refreshView(v);}
function stalled(name){const v=LIVE.views[name];return !OLD&&v.on&&performance.now()-v.frame>5000;}
function drop(v){for(const f of v.q)f.bmp.close();v.q=[];v.late=[];}
function dets(j){   // the objects found in a frame: in the JPEG's first comment, after the frame's time (see rgbget_pi)
 if(j.length<8||j[2]!==0xFF||j[3]!==0xFE)return null;const n=(j[4]<<8)|j[5],txt=new TextDecoder().decode(j.subarray(6,4+n)),i=txt.indexOf(' det=');
 if(n<2||4+n>j.length||i<0)return null;
 try{const list=JSON.parse(txt.slice(i+5));return Array.isArray(list)?list.filter(d=>Array.isArray(d)&&d.length===6&&d.slice(1).every(Number.isFinite)):null;}catch(x){return null;}}
function drawDets(ctx,c,list){const lw=Math.max(2,c.width/220),fs=Math.max(12,Math.round(c.width/30));
 ctx.save();ctx.lineWidth=lw;ctx.font='600 '+fs+'px "Avenir Next",Avenir,-apple-system,"Segoe UI",Roboto,Arial,sans-serif';ctx.textBaseline='top';
 for(const [label,score,x,y,w,h] of list){const X=x*c.width,Y=y*c.height,Wd=w*c.width,Hd=h*c.height,t=label+' '+Math.round(score*100)+'%';
  ctx.strokeStyle='#fff';ctx.lineWidth=lw*2;ctx.strokeRect(X,Y,Wd,Hd);ctx.strokeStyle='#377e22';ctx.lineWidth=lw;ctx.strokeRect(X,Y,Wd,Hd);   // green on a white edge: seen on any picture
  const tw=ctx.measureText(t).width+fs*.6,ty=Y>=fs*1.4?Y-fs*1.4:Y;ctx.fillStyle='#377e22';ctx.fillRect(X-lw/2,ty,tw,fs*1.4);
  ctx.fillStyle='#fff';ctx.fillText(t,X-lw/2+fs*.3,ty+fs*.2);}
 ctx.restore();}
function arrive(v,t,a,bmp,det){const d=a-t;   // t: camera time, a: arrival time (both seconds, different clocks)
 if(LIVE.base!==null&&Math.abs(d-LIVE.base)>5){Object.values(LIVE.views).forEach(drop);LIVE.base=null;}
 LIVE.base=LIVE.base===null?d:Math.min(d,LIVE.base+Math.min(1,Math.max(0,a-LIVE.last))*5e-4);LIVE.last=a;
 v.late.push(d-LIVE.base);if(v.late.length>150)v.late.shift();
 v.q.push({t,bmp,det});while(v.q.length>12)v.q.shift().bmp.close();}
async function pump(v){for(;;){
 if(!v.on||document.hidden){await sleep(250);continue;}
 const ctl=new AbortController();v.ctl=ctl;v.seen=performance.now();
 if(!Object.values(LIVE.views).some(o=>o!==v&&o.on&&performance.now()-o.seen<3000))LIVE.base=null;   // no view running: the Pi's clock may have restarted
 let rd;
 try{const r=await fetch('/frames/'+v.name,{signal:ctl.signal,cache:'no-store'});if(!r.ok||!r.body)throw new Error('Preview unavailable');
  rd=r.body.getReader();let buf=new Uint8Array(0);
  for(;;){const {done,value}=await rd.read();if(done)break;const a=performance.now()/1000;v.seen=a*1000;
   const nb=new Uint8Array(buf.length+value.length);nb.set(buf);nb.set(value,buf.length);buf=nb;
   const frames=[];
   while(buf.length>=12){const dv=new DataView(buf.buffer,buf.byteOffset,12),t=dv.getFloat64(0,true),n=dv.getUint32(8,true);
    if(n>10*1024*1024||!Number.isFinite(t))throw new Error('Invalid preview frame');
    if(buf.length<12+n)break;
    if(n){frames.push({t,jpg:buf.subarray(12,12+n)});if(frames.length>4)frames.shift();}
    buf=buf.subarray(12+n);}
   for(const {t,jpg} of frames){
    let bmp;try{bmp=await createImageBitmap(new Blob([jpg],{type:'image/jpeg'}));}catch(x){continue;}
    if(ctl.signal.aborted||!v.on||document.hidden){bmp.close();break;}
    v.frame=performance.now();arrive(v,t,a,bmp,v.name==='rgb'?dets(jpg):null);
   }}
 }catch(x){}finally{ctl.abort();if(rd)rd.releaseLock();v.ctl=null;}
 drop(v);await sleep(1000);}}
function draw(){requestAnimationFrame(draw);
 const T=LIVE.base===null?-1:performance.now()/1000-LIVE.base-LIVE.delay;   // camera time to show now
 for(const v of Object.values(LIVE.views)){let f=null;
  while(v.q.length&&v.q[0].t<=T){if(f)f.bmp.close();f=v.q.shift();}
  if(f){try{const c=v.el;if(c.width!==f.bmp.width||c.height!==f.bmp.height){c.width=f.bmp.width;c.height=f.bmp.height;}
   v.ctx.drawImage(f.bmp,0,0);v.shown++;if(f.det&&f.det.length&&LIVE.showDet)drawDets(v.ctx,c,f.det);
  }catch(x){}finally{f.bmp.close();}}}}
function tune(){let want=0;   // once a second: frames shown per second; delay = how late frames arrive (95 % of them) + 40 ms
 for(const v of Object.values(LIVE.views)){v.fps=v.shown;v.shown=0;
  if(v.on&&v.ctl&&performance.now()-v.seen>5000)v.ctl.abort();   // silent for 5 s (the server sends something every 2 s): connect again
  const l=v.late.filter(x=>x<.5).sort((x,y)=>x-y);   // half a second late is a break in the link, not unevenness
  if(l.length>20)want=Math.max(want,l[Math.floor(l.length*.95)]);}
 if(want){want=Math.min(.5,want+.04);LIVE.delay=want>LIVE.delay?want:LIVE.delay+(want-LIVE.delay)*.1;}}
function previewRates(){return Object.values(LIVE.views).filter(v=>v.on&&v.fps).map(v=>v.name+' '+v.fps+'/s').join(', ');}
mkView('event','feed-evt');mkView('rgb','feed-rgb');mkView('thermal','feed-thermal');
if(!OLD){requestAnimationFrame(draw);setInterval(tune,1000);}
else $('detect-hint').append(' This browser uses the MJPEG fallback. Live boxes are unavailable; saved detections and annotations are unaffected.');
document.addEventListener('visibilitychange',()=>{Object.values(LIVE.views).forEach(refreshView);if(!document.hidden)poll(true);});
function esc(t){return String(t??'').replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));}
function fmtS(s){if(s==null)return'';s=Math.round(s);const h=Math.floor(s/3600),m=Math.floor(s%3600/60);
 return (h?h+':'+String(m).padStart(2,'0'):m)+':'+String(s%60).padStart(2,'0');}
function fmtT(ms){if(!ms)return'';const d=new Date(ms),p=n=>String(n).padStart(2,'0');
 return d.getFullYear()+'-'+p(d.getMonth()+1)+'-'+p(d.getDate())+' '+p(d.getHours())+':'+p(d.getMinutes())+':'+p(d.getSeconds());}
function pill(id,text,cls){const e=$(id);if(e.textContent!==text)e.textContent=text;e.hidden=!text;e.className='pill'+(cls?' '+cls:'');}
function stat(id,text,cls){const e=$(id);e.textContent=text;e.className='st'+(cls?' '+cls:'');}
async function request(url,method='GET',timeout=4500,ctl=window.AbortController?new AbortController():null){
 let timer;
 try{return await Promise.race([
  (async()=>{
   const r=await fetch(url,{method,signal:ctl?.signal,cache:'no-store'});
   try{return {ok:r.ok,data:await r.json()};}
   catch(x){return {ok:false,lost:r.ok,data:{error:'Invalid reply from the Pi (HTTP '+r.status+')'}};}
  })(),
  new Promise(resolve=>{timer=setTimeout(()=>{resolve({ok:false,lost:true,data:{error:'Pi request timed out'}});ctl?.abort();},timeout);})
 ]);}catch(x){return {ok:false,lost:true,data:{error:'No connection to the Pi'}};}finally{clearTimeout(timer);}
}
function post(url,timeout=30000,ctl){return request(url,'POST',timeout,ctl);}
function queueSetting(save){
 if(!settingCount)settingFailed=false;
 settingCount++;
 settingsTail=settingsTail.then(async()=>{
  try{const r=await save();if(!r.ok)settingFailed=true;return r;}
  finally{settingCount--;lastSet='';if(!action)poll(true);}
 });
 return settingsTail;
}
function updateControls(){
 const locked=!online||starting||recording||finalizing||!!action;
 const selected=['evt','rgb','thermal','imu'].some(g=>$('sel-'+g).checked);
 $('btn-start').disabled=locked||!selected;
 $('btn-stop').disabled=!online||!!action||!recording;
 $('btn-start').hidden=recording;$('btn-stop').hidden=!recording;
 $('step').textContent='Select at least one sensor.';$('step').hidden=selected||locked;
 for(const g of ['evt','rgb','thermal','imu'])$('sel-'+g).disabled=locked||savingSelection||$('sel-'+g).dataset.available!=='1';
 for(const f of FIELDS)if(f.k)$('s-'+f.k).disabled=locked;
 for(const g of CAMS)$('reset-'+g).disabled=locked;
}
async function changeRecording(next){
 if(action||!online||(next==='stop'&&!recording))return;
 const button=$('btn-'+next),active=document.activeElement,focused=active===button;
 // Some browsers do not move focus to a tapped button. Commit the field before locking it.
 if(next==='start'&&active?.matches('.fields input, .fields select'))active.blur();
 const pending=settingCount>0;
 action=next;actionError='';updateControls();
 pill('p-state',next==='start'?(pending?'Saving settings…':'Starting…'):'Saving…',next==='start'?'':'rec');
 if(next==='start'&&pending)await settingsTail;
 if(next==='start'&&pending&&settingFailed){actionError='Recording was not started because a setting could not be saved.';}
 else{
  const ctl=window.AbortController?new AbortController():null;
  const reply=next==='stop'?post('/api/stop?wait=0',30000,ctl):post('/api/start',90000,ctl);
  const outcome={group:activeGroup,version:pollVersion+1,reached:false};
  const observed=new Promise(resolve=>{outcome.resolve=resolve;});
  actionStatus=outcome;poll(true);
  const r=await Promise.race([reply,observed]);
  if(r===null)ctl?.abort();
  else if(r.lost)await poll(true);
  if(r&&(!r.ok||r.data?.error)&&(!r.lost||!outcome.reached))
   actionError=r.data?.error||'Could not '+next+' recording.';
  // Keep Stop locked until a post-acceptance status reply replaces the previous state.
  actionStatus=next==='stop'&&r?.ok?{accepted:true}:null;
 }
 if(!actionStatus?.accepted)action='';
 await poll(true);loadRecs();
 if(focused&&(document.activeElement===document.body||document.activeElement===button)){
  const available=$('btn-'+(recording?'stop':'start'));if(!available.disabled)available.focus();}
}
$('btn-start').onclick=()=>changeRecording('start');
$('btn-stop').onclick=()=>changeRecording('stop');
// Camera settings. One entry per setting: g = camera, k = the server's key, l = label, t = kind (num, sel, chk, txt),
// o = choices [value, text], u = unit, step, mul = shown value x mul is what is sent, show = when it is offered.
// An entry with h is a sub-heading.
const AUTO=s=>s.rgb_exposure==='auto',MAN=s=>s.rgb_exposure==='manual',WB=s=>s.rgb_awb==='manual',ROI=s=>s.evt_roi!=='off';
const CAMS=['rgb','thermal','imu','evt'];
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
 {g:'rgb',k:'rgb_detect_annotated',l:'Save annotated frames',t:'chk',show:s=>s.rgb_detect!=='off'},
 {g:'thermal',k:'thermal_ports',l:'Mux ports, left to right',t:'txt'},
 {g:'thermal',k:'thermal_format',l:'What is saved',t:'sel',o:[['json','Temperatures (JSON)'],['tif','Color images only (TIFF)']]},
 {g:'thermal',k:'thermal_rotate',l:'Live view rotation',t:'sel',o:[['0','0° (as the sensor sends it)'],['90','90°'],['180','180°'],['270','270°']]},
 {g:'imu',k:'imu_port',l:'Mux port',t:'sel',o:[...'01234567'].map(p=>[p,p])},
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
 '<input id="s-'+f.k+'" type="number" step="'+f.step+'">')+'</label>').join('');
function shown(f,v){return f.t==='chk'?!!v:(f.t==='num'?String(+(v/(f.mul||1)).toFixed(4)):String(v));}
function saveSettings(q,g){$('msg-'+g).textContent='Saving…';return queueSetting(async()=>{
 const r=await post('/api/settings?'+new URLSearchParams(q));
 $('msg-'+g).textContent=r.ok?'Saved.':'Not saved: '+(r.data.error||'Pi request failed');return r;
 });}
for(const g of ['evt','rgb','thermal','imu'])$('sel-'+g).onchange=async()=>{
 const selected=$('sel-'+g).checked;
 savingSelection=true;actionError='';updateControls();
 await queueSetting(async()=>{
  const r=await post('/api/settings?'+new URLSearchParams({['record_'+g]:selected?1:0}));
  if(!r.ok)actionError=r.data.error||'Sensor selection could not be saved';
  savingSelection=false;return r;
 });};
for(const f of FIELDS)if(f.k)$('s-'+f.k).onchange=e=>{const el=e.target;
 saveSettings({[f.k]:f.t==='chk'?(el.checked?1:0):(f.t==='num'?(el.value===''?'':+(el.value*(f.mul||1)).toFixed(6)):el.value)},f.g);};
for(const g of CAMS)$('reset-'+g).onclick=()=>saveSettings({reset:g},g);
for(const g of CAMS)$('f-'+g).onsubmit=e=>{e.preventDefault();document.activeElement.blur();};
function showSettings(s,spec,lim,has){const key=JSON.stringify([s,spec,lim,has,recording]);if(key===lastSet)return;lastSet=key;   // has: which cameras this Pi has
 for(const g of ['evt','rgb','thermal','imu']){const el=$('sel-'+g);if(!savingSelection)el.checked=s['record_'+g]&&has[g];el.dataset.available=has[g]?'1':'0';}let n=0,skipped=false;
 for(const f of FIELDS){if(!f.k)continue;const el=$('s-'+f.k),w=$('w-'+f.k),sp=Object.assign({},spec[f.k]),on=!f.show||f.show(s);
  if(f.k==='rgb_exposure_ms'&&lim.exposure_ms)[sp.lo,sp.hi]=lim.exposure_ms;      // the camera's own range, once it runs
  if(f.k==='rgb_gain'&&lim.gain)[sp.lo,sp.hi]=lim.gain;
  if(f.dyn&&el.dataset.o!==String(sp.choices)){el.dataset.o=String(sp.choices);   // choices from the Pi: the models found there
   el.innerHTML=sp.choices.map(o=>'<option value="'+esc(o)+'">'+esc(o==='off'?'Off':o==='fake'?'Made-up objects (test)':o.replace(/^imx500_network_|_pp[.]rpk$/g,'').replace(/_/g,' '))+'</option>').join('');}
  if(f.t==='num'&&sp.lo!=null){el.min=sp.lo/(f.mul||1);el.max=sp.hi/(f.mul||1);el.title=(sp.lo/(f.mul||1))+' to '+(sp.hi/(f.mul||1))+', default '+shown(f,sp.default);}
  if(f.t==='num'&&sp.lo!=null){if(sp.lo<0)el.removeAttribute('inputmode');else el.inputMode='decimal';}
  if(document.activeElement!==el&&!settingCount){if(f.t==='chk')el.checked=!!s[f.k];else el.value=shown(f,s[f.k]);}else skipped=true;
  w.hidden=!on;const chg=shown(f,s[f.k])!==shown(f,sp.default);w.classList.toggle('chg',chg);
  if(chg&&on&&has[f.g])n++;}
 if(skipped)lastSet='';
 $('set-summary').textContent='Camera settings'+(n?' · '+n+' changed':'');}
const placeOf=(i,n)=>n===1?'Camera':n===3?['Left','Centre','Right'][i]:(i===0?'Left':i===n-1?'Right':'Camera '+(i+1));
function showThermal(t){const q=t.status||{},cams=q.cameras||[],on=t.mode!=='off',gone=cams.filter(c=>c.state==='no camera');
 $('card-thermal').hidden=$('thermal-toggle').hidden=$('thermal-settings').hidden=!t.available;
 if(!t.available){setView('thermal',false);return'';}
 LIVE.views.thermal.el.hidden=$('cams-thermal').hidden=!on;$('ph-thermal').hidden=on;setView('thermal',on);
 feedState('thermal','thermal',t.mode,recording&&t.want&&t.error);
 $('cams-thermal').innerHTML=cams.map((c,i)=>'<li><strong>'+placeOf(i,cams.length)+'</strong>'+
  (c.state==='ok'&&c.min_c!=null&&c.max_c!=null?c.min_c.toFixed(1)+' to '+c.max_c.toFixed(1)+' °C':'<span'+(c.state==='starting'?'':' class="gone"')+'>'+esc({'no camera':'no camera on port '+c.port,'no image':'no image',starting:'starting…'}[c.state]||'')+'</span>')+'</li>').join('');
 $('note-thermal').textContent=!on?'':(t.mode==='starting'?'Waiting for capture…':
  t.mode==='recording'&&q.saved!=null?q.saved+' images saved':'32 × 24 per camera')+
  (q.fps?' · '+q.fps.toFixed(1)+' images/s per camera':'')+(q.dropped?' · '+q.dropped+' dropped':'')+
  (q.not_plausible?' · '+q.not_plausible+' unreadable images skipped':'');
 $('ph-thermal').textContent=t.error||'not running';
 if(!on)return t.want&&recording?t.error:'';                     // a camera chosen for this recording is not in it: say so at the top
 if(!gone.length)return t.error||'';
 const used=cams.map(c=>c.port),other=(q.ports_with_a_camera||[]).filter(p=>!used.includes(p));
 return 'Thermal: no camera on mux port '+gone.map(c=>c.port).join(', ')+(other.length?' (found one on port '+other.join(', ')+': set "Mux ports" under Camera settings)':': check its cable');}
function showImu(t){const q=t.status||{},on=t.mode!=='off';
 $('card-imu').hidden=$('imu-toggle').hidden=$('imu-settings').hidden=!t.available;if(!t.available)return'';
 $('imu-now').hidden=!on;$('ph-imu').hidden=on;$('ph-imu').textContent=t.error||'not running';
 const text=t.mode==='finalizing'?'Saving…':recording&&t.want&&t.error?'Recording failed':t.mode==='stale'?'Telemetry stale':t.mode==='starting'?'Starting…':t.mode==='recording'?'Recording':on?(recording?'Live, not recorded':'Live'):'Off';
 stat('st-imu',text,text==='Recording'?'running':text.startsWith('Live')?'live':'');
 $('imu-now').querySelector('tbody').innerHTML=[['Acceleration (m/s²)','accel',2],['Turning (°/s)','gyro',1],['Compass (µT)','mag',1]].map(([l,k,d])=>
  '<tr><th scope="row">'+l+'</th>'+[0,1,2].map(i=>'<td class="num">'+(q[k]?q[k][i].toFixed(d):'–')+'</td>').join('')+'</tr>').join('');
 $('note-imu').textContent=!on?'':(q.hz!=null?q.hz.toFixed(0)+' samples/s':'starting…')+(t.mode==='recording'?' · '+(q.samples??0)+' samples saved':'')+(q.overruns?' · '+q.overruns+' gaps':'');
 if(!on)return t.want&&recording?t.error:'';
 return q.state==='no imu'?'IMU: no answer on mux port '+q.port+': check its cable':'';}
function feedState(id,name,mode,failed=false){
 const text=mode==='finalizing'?'Saving…':failed?'Recording failed':mode==='stale'?'Telemetry stale':mode==='starting'?'Starting…':stalled(name)?'No new frames':mode==='recording'?'Recording':
  mode==='live'?(recording?'Live, not recorded':'Live'):'Off';
 stat('st-'+id,text,text==='Recording'?'running':text.startsWith('Live')?'live':'');
}
function poll(fresh=false){
 if(fresh||!pollRequest){
  const version=++pollVersion;
  pollRequest=readStatus(version).finally(()=>{if(version===pollVersion)pollRequest=null;});
 }
 return pollRequest;
}
async function readStatus(version){
 const reply=await request('/api/status'),s=reply.data;
 if(version!==pollVersion)return;
 if(actionStatus?.accepted){actionStatus=null;action='';}
 if(!reply.ok||!s?.settings||!s.rgb||!s.thermal||!s.imu){
  online=false;updateControls();pill('p-state','No connection · retrying…','warn');
  for(const [id,name] of [['evt','event'],['rgb','rgb'],['thermal','thermal']]){
   stat('st-'+id,'Disconnected','');setView(name,false);
  }
  stat('st-imu','Disconnected','');
  $('rec-time').textContent='';return;
 }
 const reconnect=!online;online=true;if(reconnect)loadRecs();
 activeGroup=s.group;
 if(actionStatus&&version>=actionStatus.version){
  const previous=actionStatus.group;
  // A fresh status can restore the controls even if the action's HTTP reply was lost.
  const reached=action==='start'?s.mode==='recording'&&activeGroup&&activeGroup!==previous:
   previous&&((activeGroup===previous&&s.mode==='finalizing')||
    (activeGroup===null&&(s.mode==='off'||s.mode==='live')));
  if(reached){actionStatus.reached=true;actionStatus.resolve(null);}
 }
 const changed=recording!==(s.mode==='recording')||starting!==(s.mode==='starting')||finalizing!==(s.mode==='finalizing');
 starting=s.mode==='starting';
 recording=s.mode==='recording';finalizing=s.mode==='finalizing';if(changed)loadRecs();
 const r=s.rgb,e=s.evt||{},q=r.status||{},eventOn=s.evt_mode!=='off';
 const modes=[s.evt_mode,r.mode,s.thermal.mode,s.imu.mode];
 const phase=action==='start'?(settingCount?'Saving settings…':'Starting…'):action==='stop'||finalizing?'Saving…':
  starting||(recording&&!modes.includes('recording')&&modes.includes('starting'))?'Starting…':
  recording&&!modes.includes('recording')&&Object.keys(s.sensor_errors||{}).length?'Recording failed':recording?'Recording':'Ready';
 pill('p-state',phase,recording||finalizing?'rec':'');
 const p=s.power;pill('p-power',p.readable?('Power: '+(p.input_volts?p.input_volts.toFixed(2)+' V ':'')+(p.flags.length?p.flags.join(', '):'ok')):'Power: unknown',
  !p.readable?'warn':(p.flags.some(f=>f.includes('now'))?'rec':(p.flags.length?'warn':'')));
 pill('p-temp','CPU temperature: '+(s.sys.temp_c!=null?s.sys.temp_c.toFixed(0)+' °C':'unknown'),s.sys.temp_c>=80?'warn':'');
 pill('p-wifi','Wi-Fi: '+(s.sys.wifi||'?')+(s.sys.ip?' · '+s.sys.ip:''),s.sys.wifi?'':'warn');
 const lowDisk=s.sys.disk_free_gb!=null&&s.sys.disk_free_gb<5;
 pill('p-disk',s.sys.disk_free_gb==null?'Storage: unknown':'Storage: '+s.sys.disk_free_gb+' GB free',lowDisk?'warn':'');
 const previews=previewRates();
 pill('p-previews',previews?'Preview rates: '+previews+' · '+Math.round(LIVE.delay*1000)+' ms buffer':'');
 const capture=[['Event',e,s.evt_mode],['RGB',q,r.mode],['Thermal',s.thermal.status,s.thermal.mode],['IMU',s.imu.status,s.imu.mode]]
  .filter(([,status,mode])=>status&&mode==='recording'&&status.mb_written!=null)
  .map(([name,status])=>name+' '+status.mb_written.toFixed(1)+' MB'+(status.mb_per_s!=null?' at '+status.mb_per_s.toFixed(1)+' MB/s':''));
 pill('p-capture',capture.length?'Written: '+capture.join(' · '):'');
 const exposure=[q.exposure_ms!=null?q.exposure_ms.toFixed(1)+' ms exposure':'',q.gain!=null?q.gain.toFixed(1)+' gain':'',...(q.notes||[])].filter(Boolean);
 pill('p-rgb-notes',r.available&&exposure.length?'RGB: '+exposure.join(' · '):'');
 $('rec-time').textContent=recording?fmtS(s.elapsed_s):'';
 const annotationError=recording&&q.annotations?.error;
 const errs=[actionError,s.error,s.rp1?.error,s.run_rp1_fault&&!s.rp1?.error?'RP1 memory access and DMA were observed disabled during this recording.':'',
  s.setup_error,s.evt_error,s.view_error,...Object.values(s.sensor_errors||{}),
  r.available&&(r.mode!=='off'||(recording&&r.want))?r.error:'',showThermal(s.thermal),showImu(s.imu),
  annotationError?'Could not save annotated RGB frames: '+annotationError:'',
  p.flags.some(f=>f.includes('now'))?'Power: '+p.flags.filter(f=>f.includes('now')).join(', '):'',
  lowDisk?'Low storage: '+s.sys.disk_free_gb+' GB free.':'',
  s.sys.temp_c>=80?'Device temperature: '+s.sys.temp_c.toFixed(0)+' °C.':''].filter(Boolean);
 $('banner').hidden=!errs.length;const warning=[...new Set(errs)].join(' · ');if($('banner').textContent!==warning)$('banner').textContent=warning;
 setView('event',eventOn);LIVE.views.event.el.hidden=!eventOn;
 feedState('evt','event',s.evt_mode,recording&&s.sensor_errors?.evt);
 const evtDropped=(e.dropped??0)+(e.queue_full??0);
 $('note-evt').textContent=eventOn&&e.events_per_s!=null?(e.events_per_s/1e6).toFixed(2)+' M events/s · '+e.format+
  (s.evt_mode==='recording'&&evtDropped?' · '+evtDropped+' dropped':''):(s.evt_available?'Waiting for the camera…':'Event camera disabled or recorder unavailable.');
 $('card-rgb').hidden=$('rgb-toggle').hidden=$('rgb-settings').hidden=!r.available;
 if(r.available){const on=r.mode!=='off',im=LIVE.views.rgb.el;im.hidden=!on;$('ph-rgb').hidden=on;setView('rgb',on);
  if(q.size)im.style.aspectRatio=q.size[0]+'/'+q.size[1];
  feedState('rgb','rgb',r.mode,recording&&s.sensor_errors?.rgb);
   const detail=r.mode==='starting'?'Waiting for capture…':r.mode==='recording'&&q.saved!=null?q.saved+' images saved'+
    (q.annotations?.enabled&&q.annotations.saved!=null?' · '+q.annotations.saved+' annotated':'')+
    (q.dropped?' · '+q.dropped+' dropped':''):
    (q.size?q.size.join(' × '):'');
   $('note-rgb').textContent=on?[detail,q.detect?(q.detect.on?'Detection on':'Detection unavailable'):''].filter(Boolean).join(' · '):'';
   $('ph-rgb').textContent=r.error||'not running';}else setView('rgb',false);
 LIVE.showDet=!!s.settings.rgb_detect_show;
 showSettings(s.settings,s.spec,q.limits||{},{rgb:r.available,thermal:s.thermal.available,imu:s.imu.available,evt:s.evt_available});
 updateControls();$('limits-from').textContent=s.limits_from;$('erc').textContent=s.erc>0?(s.erc/1e6)+' million':'an unlimited number of';}
const streamNames={evt:'Event camera',rgb:'RGB camera',thermal:'Thermal cameras',sync:'Time alignment',imu:'IMU'};
const sessionNodes=new Map();
let recordsRequest=null,recordsAgain=false;
const inProgress=row=>['recording','finalizing'].includes(row.session_state);
function stateTag(state){
 const text=String(state||'Unknown'),kind=/stopped|dropped|failed/.test(text)?'warn':text==='recording'?'rec':text==='done'?'ok':'';
 return '<span class="tag '+kind+'">'+esc(text.charAt(0).toUpperCase()+text.slice(1))+'</span>';
}
function streamDetails(rows){
 return rows.map(row=>{
  const name=streamNames[row.name.split('-')[0]]||row.name;
  const metrics=[fmtS(row.duration_s),row.files==null?'':row.files+' files',row.size_mb==null?'':row.size_mb+' MB'];
  return '<div class="stream-row"><strong>'+esc(name)+'</strong><span>'+esc(metrics.filter(Boolean).join(' · '))+
   '</span>'+stateTag(row.state)+'</div>';
 }).join('');
}
function updateSession(group,rows){
 const first=rows[0],active=inProgress(first);
 let entry=sessionNodes.get(group);
 if(!entry){
  const node=document.createElement('article');
  node.className='session';
  node.dataset.group=group;
  node.innerHTML='<div class="session-main"><div class="session-head"><button type="button" class="cover preview" tabindex="-1" aria-hidden="true" hidden><img alt=""></button>'+
   '<div><h3 class="session-title"></h3><div class="session-meta"></div></div></div>'+
   '<div class="session-action"></div></div><div class="player" hidden></div><details class="session-details"><summary>Details</summary>'+
   '<div class="stream-list"></div><div class="session-links"><a target="_blank" rel="noopener">Run settings</a>'+
   '<button type="button" class="rename">Rename</button></div></details>';
  entry={node,title:node.querySelector('.session-title'),meta:node.querySelector('.session-meta'),
   action:node.querySelector('.session-action'),streams:node.querySelector('.stream-list'),rename:node.querySelector('.rename')};
  node.querySelector('.session-links a').href='/api/run/'+encodeURIComponent(group);
  entry.cover=node.querySelector('.cover');
  const image=entry.cover.querySelector('img');
  image.onload=()=>{entry.cover.hidden=false;};
  image.onerror=()=>{entry.coverAt=Date.now();};
  sessionNodes.set(group,entry);
 }
 if(!active&&!recording&&!starting&&!finalizing&&entry.cover.hidden&&Date.now()-(entry.coverAt||0)>60000){
  entry.coverAt=Date.now();entry.wantCover=true;covers.observe(entry.node);
 }
 const signature=JSON.stringify(rows);
 if(entry.signature===signature)return entry.node;
 entry.signature=signature;
 entry.title.textContent=first.label||'Recording';
 const date=fmtT(first.started_ms).slice(0,16)||group;
 const duration=first.finished_ms?fmtS(Math.max(...rows.map(row=>row.duration_s||0))):'';
 const warning=rows.find(row=>/stopped|dropped|failed/.test(row.state));
 entry.meta.innerHTML='<span>'+esc(duration?date+' · '+duration:date)+'</span>'+
  stateTag(active?first.session_state:warning?warning.state:'done');
 if(entry.active!==active){
  if(player?.group===group)closePlayer();
  entry.action.innerHTML=active?'':'<button type="button" class="preview" aria-expanded="false">Preview</button><a href="/download/'+encodeURIComponent(group)+'.tar">Download</a>';
  entry.active=active;
 }
 entry.streams.innerHTML=(first.session_note?'<p class="muted">'+esc(first.session_note)+'</p>':'')+streamDetails(rows);
 entry.rename.dataset.label=first.label||'';
 entry.rename.hidden=active;
 return entry.node;
}
const covers=new IntersectionObserver(seen=>{         // a cover is only fetched when its recording is near the screen
 for(const s of seen)if(s.isIntersecting){covers.unobserve(s.target);const e=sessionNodes.get(s.target.dataset.group);
  if(e&&e.wantCover){e.wantCover=false;e.cover.querySelector('img').src='/preview/'+e.node.dataset.group+'/cover?t='+Date.now().toString(36);}}
},{rootMargin:'300px'});
let player=null;                                      // one preview is open at a time
function closePlayer(){
 if(!player)return;
 clearInterval(player.timer);clearTimeout(player.wait);player.closed=true;
 for(const im of player.sheets.values())im.onload=im.onerror=null;
 player.box.hidden=true;player.box.innerHTML='';
 player.button?.setAttribute('aria-expanded','false');if(player.button)player.button.textContent='Preview';
 player=null;
}
async function openPlayer(node){
 const group=node.dataset.group,box=node.querySelector('.player'),button=node.querySelector('.session-action .preview');
 const same=player&&player.group===group;closePlayer();if(same)return;
 const p=player={group,box,button,sheets:new Map(),i:0,timer:null,version:Date.now().toString(36)};
 button?.setAttribute('aria-expanded','true');if(button)button.textContent='Close';
 box.hidden=false;box.innerHTML='<p class="muted" role="status">Loading preview…</p>';
 const r=await request('/preview/'+group+'/info','GET',30000);
 if(p.closed)return;
 if(!r.ok){box.firstChild.textContent=r.data?.error||'No connection. Close and try again.';return;}
 const d=p.info=r.data,names={rgb:'RGB',evt:'Events',thermal:'Thermal, left to right'};
 box.innerHTML='<div class="player-views">'+Object.entries(d.sensors).map(([s,[w,h]])=>
   '<canvas data-sensor="'+s+'" width="'+w+'" height="'+h+'" role="img" aria-label="'+names[s]+'"></canvas>').join('')+'</div>'+
  (d.movement.length?'<canvas class="player-move" role="img" aria-label="Movement of the device during the recording"></canvas>':'')+
  '<input type="range" min="0" max="'+(d.count-1)+'" value="0" step="1" aria-label="Position in the recording">'+
  '<div class="player-row"><button type="button" class="player-play">Play</button>'+
  '<button type="button" class="player-step" data-by="-1" aria-label="Back one picture">‹</button>'+
  '<button type="button" class="player-step" data-by="1" aria-label="Forward one picture">›</button>'+
  '<span class="player-time"></span></div>';
 p.slider=box.querySelector('input');p.time=box.querySelector('.player-time');p.play=box.querySelector('.player-play');
 p.views=[...box.querySelectorAll('canvas[data-sensor]')];
 p.slider.oninput=()=>{pausePlayer(p);showAt(p,+p.slider.value);};
 p.play.onclick=()=>p.timer?pausePlayer(p):startPlayer(p);
 for(const b of box.querySelectorAll('.player-step'))b.onclick=()=>{pausePlayer(p);showAt(p,p.i+ +b.dataset.by);};
 loadSheets(p,'all');showAt(p,0);
}
function pausePlayer(p){clearInterval(p.timer);p.timer=null;p.play.textContent='Play';}
function startPlayer(p){
 if(p.i>=p.info.count-1)showAt(p,0);
 p.play.textContent='Pause';
 p.timer=setInterval(()=>{                            // waits for a sheet that is still loading
  const k=String(Math.floor((p.i+1)/p.info.per_sheet));
  if(p.i>=p.info.count-1)return pausePlayer(p);
  if(p.views.every(c=>sheetState(p,c.dataset.sensor,k)))showAt(p,p.i+1);else loadSheets(p,k);
 },250);
}
const sheetState=(p,sensor,k)=>{const im=p.sheets.get(sensor+'-'+k);return im&&(im.ready||im.failed);};
function loadSheets(p,k){
 for(const c of p.views){
  const key=c.dataset.sensor+'-'+k,old=p.sheets.get(key);
  if(old){p.sheets.delete(key);p.sheets.set(key,old);continue;}
  const im=new Image();p.sheets.set(key,im);
  im.onload=()=>{im.ready=true;if(p===player)drawPreview(p);};
  im.onerror=()=>{im.failed=true;setTimeout(()=>{if(p.sheets.get(key)===im)p.sheets.delete(key);},3000);};
  im.src='/preview/'+p.group+'/'+key+'?v='+p.version;
 }
 for(const key of p.sheets.keys()){if(p.sheets.size<=p.views.length*5)break;if(!key.endsWith('-all')){p.sheets.get(key).onload=null;p.sheets.delete(key);}}
}
function showAt(p,i){
 const d=p.info;p.i=i=Math.max(0,Math.min(d.count-1,i));
 p.slider.value=i;const t=s=>Math.floor(s/60)+':'+String(Math.floor(s%60)).padStart(2,'0');
 p.time.textContent=t(i*d.step)+' / '+t(d.seconds);p.slider.setAttribute('aria-valuetext',p.time.textContent);
 drawPreview(p);
 if(d.count<=d.per_sheet)return;                      // the overview already has every picture
 clearTimeout(p.wait);
 p.wait=setTimeout(()=>{const k=Math.floor(i/d.per_sheet);loadSheets(p,String(k));
  if((k+1)*d.per_sheet<d.count)loadSheets(p,String(k+1));},p.timer?0:120);
}
function drawPreview(p){
 const d=p.info,k=Math.floor(p.i/d.per_sheet);
 for(const c of p.views){
  const s=c.dataset.sensor,[w,h]=d.sensors[s];let im=p.sheets.get(s+'-'+k),at=p.i%d.per_sheet;
  if(!im?.ready){                                     // the nearest picture of the overview until the exact one is here
   im=p.sheets.get(s+'-all');at=0;
   d.overview.forEach((slot,n)=>{if(Math.abs(slot-p.i)<Math.abs(d.overview[at]-p.i))at=n;});
  }
  if(im?.ready)c.getContext('2d').drawImage(im,at%d.columns*w,Math.floor(at/d.columns)*h,w,h,0,0,w,h);
 }
 const m=p.box.querySelector('.player-move');if(!m)return;
 const W=m.width=m.clientWidth*(devicePixelRatio||1),H=m.height=m.clientHeight*(devicePixelRatio||1),g=m.getContext('2d');
 const top=Math.max(60,...d.movement),x=n=>d.count>1?8+n/(d.count-1)*(W-16):W/2;
 g.strokeStyle='#1f4a3a';g.lineWidth=2;g.beginPath();
 d.movement.forEach((v,n)=>g.lineTo(x(n),H-2-v/top*(H-4)));g.stroke();
 g.fillStyle='#8e2a1f';g.fillRect(x(p.i)-1,0,3,H);
}
function loadRecs(){
 if(recordsRequest){recordsAgain=true;return recordsRequest;}
 recordsRequest=readRecordings().finally(()=>{recordsRequest=null;if(recordsAgain){recordsAgain=false;loadRecs();}});
 return recordsRequest;
}
async function readRecordings(){
 const r=await request('/api/recordings'),rows=r.data;
 if(!r.ok||!Array.isArray(rows)){
  $('sessions-empty').textContent='Could not refresh recordings. Retrying…';
  $('sessions-empty').hidden=false;return;
 }
 const groups=new Map(),list=$('sessions');
 for(const row of rows){
  if(!groups.has(row.group))groups.set(row.group,[]);
  groups.get(row.group).push(row);
 }
 $('sessions-empty').textContent='No recordings yet.';$('sessions-empty').hidden=groups.size>0;
 $('dl-latest').hidden=!rows.some(row=>!inProgress(row));
 for(const [group,entry] of sessionNodes)if(!groups.has(group)){if(player?.group===group)closePlayer();covers.unobserve(entry.node);entry.node.remove();sessionNodes.delete(group);}
 let i=0;
 for(const [group,streams] of groups){
  const node=updateSession(group,streams),current=list.children[i++];
  if(node!==current)list.insertBefore(node,current||null);
 }
}
$('sessions').addEventListener('click',async e=>{
 if(e.target.closest('button.preview'))return openPlayer(e.target.closest('.session'));
 const button=e.target.closest('button.rename');if(!button)return;
 const name=prompt('Recording name (up to 40 letters, digits, spaces, dots, hyphens or underscores). Leave blank to clear.',button.dataset.label);
 if(name===null)return;
 const r=await post('/api/rename?'+new URLSearchParams({group:button.closest('.session').dataset.group,name}));
 if(!r.ok)alert('Not renamed: '+(r.data.error||'no connection'));
 loadRecs();
});
setInterval(poll,1000);setInterval(loadRecs,10000);
window.addEventListener('online',()=>poll(true));
updateControls();poll();loadRecs();
</script></body></html>"""


class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json", cache="no-store"):
        if isinstance(body, (dict, list)):
            body = json.dumps(body).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", cache)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.split("?", 1)[0] in ("/", "/index.html"):
            return self._send(200, PAGE, "text/html; charset=utf-8")
        if self.path == "/api/status":
            rp1 = REC.observe_rp1()
            with REC.lock:
                mode, group, started, error = REC.mode, REC.group, REC.started_mono, REC.error
                proc, event_recording, event_error = REC.proc, REC.event_recording, REC.event_error
                errors = dict(REC.sensor_errors)
                run_rp1_fault = (REC.run or {}).get("rp1_fault")
            el = time.monotonic() - started if started is not None else None
            event, stale = read_telemetry(STATUS) if proc is not None and proc.poll() is None else ({}, False)
            with REC.lock:
                if REC.proc is not proc or REC.event_recording != event_recording:
                    proc, event_recording, event_error = REC.proc, REC.event_recording, REC.event_error
                    event, stale = {}, False
            event_mode = "off"
            if proc is not None and proc.poll() is None:
                event_mode = "stale" if stale else "live"
                if event_recording and not stale:
                    directory = DATA / group / ("evt-" + group) if group else None
                    event_mode = "recording" if recording_ready("evt", event, directory) else "starting"
                elif not stale and not event and uses_rp1("evt"):
                    event_mode = "starting"
            rgb_mode, rgb_error, rgb_status, rgb_failure = RGBREC.snapshot(group)
            thermal_mode, thermal_error, thermal_status, thermal_failure = THERMREC.snapshot(group)
            imu_mode, imu_error, imu_status, imu_failure = IMUREC.snapshot(group)
            for sensor, failure in (("rgb", rgb_failure), ("thermal", thermal_failure), ("imu", imu_failure)):
                if failure:
                    errors[sensor] = failure
            power, system = device_readings()
            return self._send(200, {"mode": mode, "group": group, "elapsed_s": el, "error": error,
                                    "rp1": rp1, "run_rp1_fault": run_rp1_fault,
                                    "evt": event, "evt_mode": event_mode, "evt_available": REC.event_available(),
                                    "evt_error": event_error, "setup_error": REC.setup_error, "sensor_errors": errors,
                                    "power": power, "sys": system,
                                    "events_in_view": VIEW.events_in_view,
                                    "view_error": " · ".join(n for n in (
                                        "" if EVT_PAINTS["ok"] else VIEW_OFF_NOTE,
                                        ROI_OFF_NOTE if CFG["evt_roi"] != "off" and not EVT_ROI["ok"] else "") if n),
                                    "settings": CFG.get(), "spec": CFG.public_spec(), "erc": CFG["evt_erc"],
                                    "limits_from": CFG.limits_from,
                                    "rgb": {"available": RGBREC.available(), "want": CFG["record_rgb"], "mode": rgb_mode,
                                            "error": rgb_error, "status": rgb_status},
                                    "thermal": {"available": THERMREC.available(), "want": CFG["record_thermal"],
                                                "mode": thermal_mode, "error": thermal_error, "status": thermal_status},
                                    "imu": {"available": IMUREC.available(), "want": CFG["record_imu"],
                                            "mode": imu_mode, "error": imu_error, "status": imu_status}})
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
            for sensor in ("evt", "rgb", "thermal", "imu"):
                d = pisync.sensor_dir(g, sensor)
                if d is not None:
                    out["%s/run.json" % d.name] = read_json(d / "run.json")
            return self._send(200, json.dumps(out, indent=2))
        m = re.fullmatch(r"/preview/(g[0-9T]+Z?)/(info|cover|(?:rgb|evt|thermal)-(?:all|[0-9]{1,3}))(?:\?[a-z0-9=.]*)?", self.path)
        if m:
            if not (DATA / m.group(1)).is_dir():
                return self._send(404, {"error": "no such recording"})
            try:
                data = preview_of(*m.groups())
            except BlockingIOError as e:
                return self._send(409, {"error": str(e)})
            except preview.NoPreview as e:
                return self._send(404, {"error": str(e)})
            except Exception as e:                          # a damaged recording must not break the page
                print("Preview of %s failed: %r" % (m.group(1), e), file=sys.stderr)
                return self._send(500, {"error": "This recording could not be previewed."})
            if m.group(2) == "info":
                return self._send(200, data)
            return self._send(200, data, "image/jpeg", "private, max-age=86400")
        if self.path == "/download/latest.tar":
            done = [g.name for g in groups() if not REC.busy(g.name)]
            return self._download(done[0]) if done else self._send(404, {"error": "no recordings yet"})
        m = re.fullmatch(r"/download/(g[0-9T]+Z?)\.tar", self.path)
        if m:
            return self._download(m.group(1))
        return self._send(404, {"error": "not found"})

    def do_POST(self):
        if CLOSING.is_set():
            return self._send(503, {"error": "Dashboard is shutting down."})
        origin = self.headers.get("Origin")
        if origin and origin not in {"http://" + self.headers.get("Host", ""), "https://" + self.headers.get("Host", "")}:
            return self._send(403, {"error": "Use the dashboard from its own address."})
        if self.path == "/api/start":
            try:
                group = REC.start_recording()
            except ValueError as e:
                return self._send(400, {"error": str(e)})
            except OSError as e:
                return self._send(500, {"error": "Could not initialize the recording: %s" % e})
            return self._send(200, {"group": group})
        if self.path in ("/api/stop", "/api/stop?wait=0"):
            wait = self.path == "/api/stop"
            try:
                group = REC.stop_recording(wait=wait)
            except FinalizationError as e:
                return self._send(500, {"group": e.group, "error": str(e)})
            except ValueError as e:
                return self._send(409, {"error": str(e)})
            return self._send(200 if wait else 202, {"group": group, "error": ""})
        url = urllib.parse.urlsplit(self.path)
        if url.path == "/api/rename":
            q = {k: v[0] for k, v in urllib.parse.parse_qs(url.query, keep_blank_values=True).items()}
            try:
                return self._send(200, {"name": rename_recording(q.get("group", ""), q.get("name", ""))})
            except (ValueError, OSError) as e:
                return self._send(400, {"error": str(e)})
        if url.path == "/api/settings":
            q = {k: v[0] for k, v in urllib.parse.parse_qs(url.query, keep_blank_values=True).items()}
            if not REC.control.acquire(blocking=False):
                return self._send(409, {"error": "Another Start or settings change is in progress."})
            try:
                with REC.lock:
                    busy = REC.mode in ("starting", "recording", "finalizing") or REC.pending_writers()
                if busy:
                    return self._send(409, {"error": "stop the recording first"})
                try:
                    restart = CFG.change(q, reset=q.pop("reset", None))
                except ValueError as e:
                    return self._send(400, {"error": str(e)})
                except OSError as e:
                    return self._send(500, {"error": "Could not save settings: %s" % e})
                if "evt" in restart:
                    REC.start_live(restart=True)
                if "rgb" in restart:
                    RGBREC.start_live(restart=True)
                if "thermal" in restart:
                    THERMREC.start_live(restart=True)
                if "imu" in restart:
                    IMUREC.start_live(restart=True)
            finally:
                REC.control.release()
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
        if not gdir.is_dir():
            return self._send(404, {"error": "no such recording"})
        if REC.busy(group):
            return self._send(409, {"error": "recording in progress or still being saved"})
        run_path = gdir / "run.json"
        with contextlib.ExitStack() as stack:
            try:
                # Rename replaces this entry. The header and TAR must both use the open inode.
                metadata = stack.enter_context(run_path.open("rb"))
            except FileNotFoundError:
                metadata = None
            except OSError as e:
                return self._send(500, {"error": "Could not open recording metadata: %s" % e})
            label = ""
            if metadata is not None:
                try:
                    run = json.load(metadata)
                    if isinstance(run, dict):
                        label = str(run.get("name") or "")
                except ValueError:
                    pass
                metadata.seek(0)
            self._send_tar(gdir, run_path, metadata, label)

    def _send_tar(self, gdir, run_path, metadata, label):
        group = gdir.name
        self.send_response(200)
        self.send_header("Content-Type", "application/x-tar")
        fname = group + ("_" + label.replace(" ", "_") if NAME_OK.fullmatch(label) else "")
        self.send_header("Content-Disposition", 'attachment; filename="%s.tar"' % fname)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Transfer-Encoding", "chunked")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        self.connection.settimeout(30)
        output = self.wfile

        class Chunked:
            def write(self, data):
                if data:
                    output.write(b"%x\r\n" % len(data))
                    output.write(data)
                    output.write(b"\r\n")
                return len(data)

        try:
            with tarfile.open(fileobj=Chunked(), mode="w|") as tar:
                def add(path):
                    name = str(Path(group) / path.relative_to(gdir))
                    # Atomic staging files can disappear during export or survive a forced stop.
                    if (path == run_path or path.name.startswith((".rgbget-", ".sync-"))
                            or re.search(r"\.tmp(?:\.?[0-9]+)?$", path.name)):
                        return
                    tar.add(path, arcname=name, recursive=False)
                    if not path.is_symlink() and path.is_dir():
                        for child in sorted(path.iterdir()):
                            add(child)

                add(gdir)
                if metadata is not None:
                    tar.addfile(tar.gettarinfo(arcname=group + "/run.json", fileobj=metadata), metadata)
            output.write(b"0\r\n\r\n")
        except (OSError, tarfile.TarError) as e:
            print("Download %s ended early: %s" % (group, e), file=sys.stderr)


class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def shutdown_recorders():
    def finish():
        # Start checks CLOSING while holding this same lock before publishing "starting".
        # If it was already in progress, wait until it hands responsibility to Stop.
        with REC.lock:
            starting = REC.mode == "starting"
        if starting:
            with REC.control:
                pass
        REC.stop_recording(reason="dashboard stopped")

    def cleanup(target):
        try:
            target()
        except (OSError, subprocess.SubprocessError) as e:
            print(e, file=sys.stderr, flush=True)

    cleanup(finish)
    deadline = time.monotonic() + SHUTDOWN_SECONDS
    workers = [threading.Thread(target=cleanup, args=(target,), daemon=True) for target in (
        REC.stop_live_for_shutdown,
        lambda: RGBREC.stop_all(live_only=True), lambda: THERMREC.stop_all(live_only=True),
        lambda: IMUREC.stop_all(live_only=True))]
    for worker in workers:
        worker.start()
    for worker in workers:
        worker.join(max(0, deadline - time.monotonic()))
    if any(worker.is_alive() for worker in workers):
        print("Dashboard shutdown deadline reached while stopping live views.",
              file=sys.stderr, flush=True)


def main():
    DATA.mkdir(parents=True, exist_ok=True)
    shutdown_requested = False

    def request_shutdown(*_):
        nonlocal shutdown_requested
        if not shutdown_requested:
            shutdown_requested = True
            CLOSING.set()

    signal.signal(signal.SIGTERM, request_shutdown)
    signal.signal(signal.SIGINT, request_shutdown)
    server = Server((BIND, PORT), Handler)  # fail on a busy port before opening any device
    server.timeout = .5
    try:
        event_blocked = EVENT and rp1_blocks_live("evt")
        if EVENT and not event_blocked and os.path.exists(SETUP):
            try:
                subprocess.run([SETUP], check=True, timeout=20)
            except (OSError, subprocess.SubprocessError) as e:
                REC.setup_error = "Event camera setup failed: %s" % e
                print(REC.setup_error, file=sys.stderr, flush=True)
        if not CLOSING.is_set() and REC.event_available():
            EVT_PAINTS["ok"], EVT_ROI["ok"] = evtget_can()
            if not event_blocked:
                CFG.ask_camera()
        recovery = threading.Thread(target=REC.recover_recordings, daemon=True)
        recovery.start()
        while recovery.is_alive() and not CLOSING.is_set():
            recovery.join(.25)
        if CLOSING.is_set():
            return
        REC.start_live()
        RGBREC.start_live()
        THERMREC.start_live()
        IMUREC.start_live()
        for target in (VIEW.run, RGBVIEW.run, THERMALVIEW.run, REC.watch, RGBREC.watch, THERMREC.watch, IMUREC.watch):
            threading.Thread(target=target, daemon=True).start()
        print("DalilSENSE dashboard at %s:%d (data in %s)" % (BIND, PORT, DATA), flush=True)
        while not CLOSING.is_set():
            server.handle_request()
    finally:
        request_shutdown()
        server.server_close()
        shutdown_recorders()


if __name__ == "__main__":
    main()
