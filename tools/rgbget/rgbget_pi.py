#!/usr/bin/env python3
"""rgbget_pi: record and preview the RGB camera (Raspberry Pi AI Camera) on the Pi 5, with picamera2.

    python3 rgbget_pi.py -l                      # live only: no files, just the preview and status
    python3 rgbget_pi.py -o ~/data/test/rgb      # record until Ctrl-C (or SIGTERM)
    python3 rgbget_pi.py --fake -o /tmp/rgb      # no camera needed: test pattern (for the Mac)

It is the Pi counterpart of the Jetson's `rgbget` and keeps its file names. The camera runs fast
(--fps, at most 30) so exposures stay short; --save-fps (4) images per second go to disk. The camera
rate actually used is the largest whole multiple of --save-fps that is not above --fps (28 for 4),
so every N-th frame is saved and the images are evenly spaced (250 ms apart for 4).

Output in the folder
  rgb_capture_<sensor-id>_<index>_<unix-ms>.jpg   one image; <unix-ms> = wall clock of that frame
  frames.csv   per saved image: idx, mono_ns, wall_ms, sensor_ts_ns, exposure_us, analogue_gain,
               digital_gain, lux, file
  run.json     settings, camera, counts, why it stopped, clock offsets

Time: every frame carries libcamera's SensorTimestamp (kernel time of the frame's start, ns).
`mono_ns` is that instant on CLOCK_MONOTONIC, the clock evtget writes for the event buffers, so
RGB images and events are paired by plain arithmetic. `wall_ms` is the same instant as Unix ms.

Picture settings (all optional; the dashboard passes them): --exposure-ms and --gain fix the exposure
time and the gain (0 = automatic), --ev makes automatic exposure brighter or darker, --awb picks the
white balance (auto, a light preset, or manual with --red-gain / --blue-gain), --brightness,
--contrast, --saturation, --sharpness change the look. Values outside what the camera accepts are
brought into its range and noted. run.json keeps what was asked ("picture"), what was sent to the
camera ("controls_sent") and what the camera reported for the last frame ("camera_reported").

Object detection (--detect MODEL.rpk; off unless asked): the AI Camera runs the model on its own chip
and sends the objects it found with every frame, so the Pi only reads a short list (no picture is
analysed on the Pi, nothing is drawn here). Only models that finish their work on the camera are
used (the "_pp" files in /usr/share/imx500-models, e.g. the MobileNet SSD one). The objects of
every saved image go to detections.csv (idx, mono_ns, wall_ms, file, label, score, and the box in
pixels of the saved image); the preview carries them for the live view, which draws the boxes in
the browser. If the model cannot be loaded, the camera runs without detection and says why.

While running it also writes (for the dashboard)
  --preview FILE   newest image as a small JPEG, replaced at every camera frame (--preview-fps caps
                   it). Its first JPEG comment is "t_mono_ns=<the frame's time on CLOCK_MONOTONIC>",
                   so the live view can show the images evenly spaced and in step with the events;
                   with detection, " det=[[label, score, x, y, w, h], ...]" follows (0 to 1 of the picture).
  --status FILE    JSON: mode, capture fps, images saved, dropped, MB written, exposure

Exit code: 0 clean; 3 images were dropped (disk too slow); 4 no camera / picamera2 missing.
Needs python3-picamera2 (and the imx500 firmware package for the AI Camera), numpy, Pillow.
"""
import argparse
import csv
import io
import json
import os
import queue
import shutil
import signal
import sys
import threading
import time
from pathlib import Path

import numpy as np
from PIL import Image

EXIT_DROPPED, EXIT_NO_CAMERA = 3, 4
# Names of the classes of the ready-made detection models (COCO), used when the model file brings none.
COCO = ("person,bicycle,car,motorcycle,airplane,bus,train,truck,boat,traffic light,fire hydrant,-,stop sign,"
        "parking meter,bench,bird,cat,dog,horse,sheep,cow,elephant,bear,zebra,giraffe,-,backpack,umbrella,-,-,"
        "handbag,tie,suitcase,frisbee,skis,snowboard,sports ball,kite,baseball bat,baseball glove,skateboard,"
        "surfboard,tennis racket,bottle,-,wine glass,cup,fork,knife,spoon,bowl,banana,apple,sandwich,orange,"
        "broccoli,carrot,hot dog,pizza,donut,cake,chair,couch,potted plant,bed,-,dining table,-,-,toilet,-,tv,"
        "laptop,mouse,remote,keyboard,cell phone,microwave,oven,toaster,sink,refrigerator,-,book,clock,vase,"
        "scissors,teddy bear,hair drier,toothbrush").split(",")
AWB_MODES = ("auto", "incandescent", "tungsten", "fluorescent", "indoor", "daylight", "cloudy", "manual")
STOP = threading.Event()


class NoCamera(Exception):
    pass


def boot_ns():
    """CLOCK_BOOTTIME, the clock of libcamera's SensorTimestamp (macOS has none: monotonic)."""
    clk = getattr(time, "CLOCK_BOOTTIME", None)
    return time.clock_gettime_ns(clk) if clk is not None else time.monotonic_ns()


def atomic_write(path, data):
    tmp = "%s.tmp%d" % (path, os.getpid())
    with open(tmp, "wb") as f:
        f.write(data)
    os.replace(tmp, path)


def with_time(jpeg, mono_ns, dets=None):
    """The JPEG with the frame's time (and the objects found in it) as its first comment (still a normal
    JPEG for every reader)."""
    note = b"t_mono_ns=%d" % mono_ns
    if dets is not None:
        note += b" det=" + json.dumps([[d[0]] + [round(v, 4) for v in d[1:]] for d in dets], separators=(",", ":")).encode()
    return jpeg[:2] + b"\xff\xfe" + (len(note) + 2).to_bytes(2, "big") + note + jpeg[2:]


def encode(img, fmt, quality):
    out = io.BytesIO()
    if fmt == "png":
        Image.fromarray(img).save(out, "PNG", compress_level=1)
    else:
        Image.fromarray(img).save(out, "JPEG", quality=quality)
    return out.getvalue()


def reported(md):
    """What the camera said about a frame (its metadata), for the status and run.json."""
    out = {}
    for key, name, nd in (("ExposureTime", "exposure_us", 0), ("AnalogueGain", "analogue_gain", 3),
                          ("DigitalGain", "digital_gain", 3), ("ColourTemperature", "colour_temperature_k", 0),
                          ("Lux", "lux", 1)):
        if isinstance(md.get(key), (int, float)):
            out[name] = round(md[key], nd) if nd else int(md[key])
    try:
        out["colour_gains"] = [round(float(g), 3) for g in md["ColourGains"]]
    except (KeyError, TypeError, ValueError):
        pass
    return out


def camera_fps(fps, save_fps):
    """The camera rate actually used: the largest whole multiple of save_fps that is not above fps.

    Then every N-th frame is saved and the images are evenly spaced: 30 and 4 give 28, every 7th frame,
    250 ms apart. With the camera at 30, 4 images/s would need every 7.5th frame; the recorder took every
    8th instead and saved 3.75 images/s (measured on the device, 2026-12-13)."""
    return save_fps * max(1, int(fps / save_fps + 1e-6))


# ---------------------------------------------------------------- cameras
class PiCam:
    """The real camera through picamera2. Images come out as RGB arrays, already rotated."""

    def __init__(self, a):
        try:
            from picamera2 import Picamera2
            import libcamera
        except ImportError as e:
            raise NoCamera("picamera2 is not installed (sudo apt install python3-picamera2): %s" % e)
        infos = Picamera2.global_camera_info()
        if not infos:
            raise NoCamera("libcamera found no camera (cable, config.txt overlay, imx500 firmware?)")
        if a.camera == "auto":                        # the AI Camera if present, else the first one
            pick = next((i for i in infos if "imx500" in str(i.get("Model", "")).lower()), infos[0])
        else:
            pick = next((i for i in infos if str(i.get("Num")) == a.camera), None)
            if pick is None:
                raise NoCamera("no camera number %s; libcamera lists %s" % (a.camera, [i.get("Model") for i in infos]))
        self.model = str(pick.get("Model", "?"))
        self.notes = []
        self.imx = None
        if a.detect != "off":                         # the model goes onto the camera's chip, before the camera opens
            try:
                if not os.path.exists(a.detect):
                    raise FileNotFoundError("no model file %s (sudo apt install imx500-models)" % a.detect)
                from picamera2.devices import IMX500
                self.imx = IMX500(a.detect)
                intr = getattr(self.imx, "network_intrinsics", None)
                task = getattr(intr, "task", None)
                if task and task != "object detection":
                    raise ValueError("this model does %s, not object detection" % task)
                if getattr(intr, "postprocess", None):
                    raise ValueError("this model needs extra work on the Pi (%s); use a _pp model" % intr.postprocess)
                self.labels = list(getattr(intr, "labels", None) or COCO)
                self.box_norm = bool(getattr(intr, "bbox_normalization", False))
                self.box_xy = getattr(intr, "bbox_order", "yx") == "xy"
            except Exception as e:
                self.notes.append("object detection is off: %s" % e)
                self.imx = None
        self.cam = Picamera2(int(pick.get("Num", 0)))
        frame_us = int(round(1e6 / a.fps))
        turn = libcamera.Transform(hflip=1, vflip=1) if a.rotate == 180 else libcamera.Transform()
        cfg = self.cam.create_video_configuration(
            main={"size": a.size, "format": "BGR888"},            # picamera2's "BGR888" = R, G, B in memory
            controls={"FrameDurationLimits": (frame_us, frame_us)}, buffer_count=6, transform=turn)
        self.cam.configure(cfg)
        self.cam.start()
        self.limits, self.sent = {}, {}
        self._picture(a, libcamera.controls, frame_us)
        try:
            self.sensor = {k: (list(v) if isinstance(v, tuple) else v)
                           for k, v in dict(self.cam.camera_configuration().get("sensor") or {}).items()}
        except Exception:
            self.sensor = {}

    def _picture(self, a, C, frame_us):
        """Send the picture settings to the camera, one by one: one the camera refuses becomes a note
        and never stops the camera. Numbers are brought into the range the camera reports."""
        try:
            ranges = dict(self.cam.camera_controls)   # name -> (lowest, highest, default)
        except Exception:
            ranges = {}

        def fit(name, v):
            r = ranges.get(name)
            try:
                lo, hi = float(r[0]), float(r[1])
            except (TypeError, ValueError, IndexError):
                return v
            w = min(max(v, lo), hi) if hi > lo else v
            if abs(w - v) > 1e-9:
                self.notes.append("%s %g is outside the camera's range %g to %g: %g used" % (name, v, lo, hi, w))
            return w

        try:
            lo, hi = ranges["ExposureTime"][0], ranges["ExposureTime"][1]
            self.limits["exposure_ms"] = [round(lo / 1000, 3), round(min(hi, frame_us) / 1000, 3)]
            self.limits["gain"] = [float(ranges["AnalogueGain"][0]), float(ranges["AnalogueGain"][1])]
        except Exception:
            pass
        want = []
        if a.exposure_ms > 0:                         # a fixed exposure time; it cannot be longer than one frame
            want.append(("ExposureTime", int(min(fit("ExposureTime", a.exposure_ms * 1000), frame_us))))
        elif a.exposure == "short":                   # automatic, preferring short exposures: less blur while walking
            want.append(("AeExposureMode", C.AeExposureModeEnum.Short))
        if a.gain > 0:
            want.append(("AnalogueGain", float(fit("AnalogueGain", a.gain))))
        if a.ev and not (a.exposure_ms > 0 and a.gain > 0):
            want.append(("ExposureValue", float(fit("ExposureValue", a.ev))))
        if a.awb == "manual":
            want.append(("ColourGains", (float(fit("ColourGains", a.red_gain)), float(fit("ColourGains", a.blue_gain)))))
        elif a.awb != "auto":
            want.append(("AwbMode", getattr(C.AwbModeEnum, a.awb.capitalize(), None)))
        for name, v, neutral in (("Brightness", a.brightness, 0.0), ("Contrast", a.contrast, 1.0),
                                 ("Saturation", a.saturation, 1.0), ("Sharpness", a.sharpness, 1.0)):
            if abs(v - neutral) > 1e-9:
                want.append((name, float(fit(name, v))))
        for name, v in want:
            try:
                if v is None:
                    raise ValueError("this libcamera has no such mode")
                self.cam.set_controls({name: v})
                self.sent[name] = list(v) if isinstance(v, tuple) else (v if isinstance(v, (int, float)) else str(v))
            except Exception as e:
                self.notes.append("%s not set: %s" % (name, e))

    def detections(self, md, a):
        """The objects the camera found in this frame: [(label, score, x, y, w, h)], the box as 0 to 1 of the
        picture. None if this frame came without a result. Only a short list is read; no image work."""
        if self.imx is None:
            return []
        try:
            outs = self.imx.get_outputs(md, add_batch=True)
            if outs is None:
                return None
            boxes, scores, classes = outs[0][0], outs[1][0], outs[2][0]
            if self.box_norm:
                boxes = boxes / self.imx.get_input_size()[1]
            if self.box_xy:
                boxes = boxes[:, [1, 0, 3, 2]]
            found = []
            for i in np.argsort(-scores)[:a.detect_max]:
                if scores[i] < a.detect_min:
                    break
                x, y, w, h = self.imx.convert_inference_coords(tuple(boxes[i]), md, self.cam)
                n = int(classes[i])
                label = self.labels[n] if 0 <= n < len(self.labels) else "class %d" % n
                found.append((label, float(scores[i]), x / a.size[0], y / a.size[1], w / a.size[0], h / a.size[1]))
            return found
        except Exception as e:                        # never let detection stop the camera
            self.notes.append("object detection stopped: %s" % e)
            self.imx = None
            return []

    def next_frame(self, want):
        """Wait for the next frame; copy its image only if want(metadata) says so."""
        req = self.cam.capture_request()
        try:
            md = req.get_metadata()
            return md, (req.make_array("main") if want(md) else None)
        finally:
            req.release()

    def close(self):
        try:
            self.cam.stop()
            self.cam.close()
        except Exception:
            pass


class FakeCam:
    """A test pattern at the asked size and rate, for trying the recorder and dashboard without a camera.
    The picture settings change the pattern roughly as they change a real picture, so that a test can
    see them arrive in the live view and in the saved images."""
    model, sensor = "fake test pattern", {}
    TINT = {"incandescent": (0.75, 1.5), "tungsten": (0.8, 1.4), "fluorescent": (0.9, 1.2), "indoor": (0.95, 1.1),
            "daylight": (1.1, 0.9), "cloudy": (1.2, 0.8)}        # red, blue against automatic

    def __init__(self, a):
        self.fps, (w, h) = a.fps, a.size
        self.notes, self.sent = [], {}
        self.limits = {"exposure_ms": [0.1, round(1000 / a.fps, 3)], "gain": [1.0, 16.0]}
        yy, xx = np.mgrid[0:h, 0:w]
        img = np.stack([xx * 255 // max(w - 1, 1), yy * 255 // max(h - 1, 1), np.full((h, w), 90)], -1).astype(np.float32)
        self.exposure_us = int(min(a.exposure_ms, 1000 / a.fps) * 1000) if a.exposure_ms > 0 else 8000
        self.gain = min(max(a.gain, 1.0), 16.0) if a.gain > 0 else 1.0
        light = self.exposure_us / 8000 * self.gain
        if not (a.exposure_ms > 0 and a.gain > 0):
            light *= 2.0 ** a.ev
        self.colour = (a.red_gain / 1.5, a.blue_gain / 1.5) if a.awb == "manual" else self.TINT.get(a.awb, (1.0, 1.0))
        img *= light
        img[..., 0] *= self.colour[0]
        img[..., 2] *= self.colour[1]
        grey = img.mean(-1, keepdims=True)
        img = grey + (img - grey) * a.saturation
        img = (img - 128) * a.contrast + 128 + a.brightness * 255
        if a.rotate == 180:
            img = img[::-1, ::-1]
        self.base = np.ascontiguousarray(np.clip(img, 0, 255).astype(np.uint8))
        self.white = int(np.clip(255 * light, 0, 255))
        for name, on, v in (("ExposureTime", a.exposure_ms > 0, self.exposure_us), ("AnalogueGain", a.gain > 0, self.gain),
                            ("ExposureValue", bool(a.ev), a.ev), ("AwbMode", a.awb not in ("auto", "manual"), a.awb),
                            ("ColourGains", a.awb == "manual", [a.red_gain, a.blue_gain]),
                            ("Brightness", a.brightness != 0, a.brightness), ("Contrast", a.contrast != 1, a.contrast),
                            ("Saturation", a.saturation != 1, a.saturation), ("Sharpness", a.sharpness != 1, a.sharpness)):
            if on:
                self.sent[name] = v
        self.n, self.t_next = 0, time.monotonic()
        self.w, self.h, self.turned = w, h, a.rotate == 180

    def detections(self, md, a):
        """Made-up objects: a "person" on the moving square and a weak "chair" in a corner."""
        s = max(8, self.h // 8)
        x = (self.n * 7) % max(self.w - s, 1)
        if self.turned:
            x = self.w - x - s
        found = [("person", 0.87, x / self.w, (self.h // 2 - s // 2) / self.h, s / self.w, s / self.h),
                 ("chair", 0.42, 0.05, 0.6, 0.2, 0.3)]
        return [d for d in found if d[1] >= a.detect_min][:a.detect_max]

    def next_frame(self, want):
        self.t_next += 1.0 / self.fps
        time.sleep(max(0.0, self.t_next - time.monotonic()))
        self.n += 1
        md = {"SensorTimestamp": boot_ns(), "ExposureTime": self.exposure_us, "AnalogueGain": self.gain, "DigitalGain": 1.0,
              "Lux": 300.0, "ColourGains": (1.5 * self.colour[0], 1.5 * self.colour[1]), "ColourTemperature": 4500}
        if not want(md):
            return md, None
        img = self.base.copy()
        h, w = img.shape[:2]
        s = max(8, h // 8)
        x = (self.n * 7) % max(w - s, 1)
        img[h // 2 - s // 2:h // 2 + s // 2, x:x + s] = self.white
        return md, img

    def close(self):
        pass


# ---------------------------------------------------------------- recorder
class Writer(threading.Thread):
    """Encodes and writes images off the capture loop. A full queue drops the image (counted)."""

    def __init__(self, out, fmt, quality):
        super().__init__(daemon=True)
        self.out, self.fmt, self.quality = out, fmt, quality
        self.q = queue.Queue(maxsize=8)
        self.saved = self.bytes = 0
        self.error = ""
        self.csv_file = open(out / "frames.csv", "a", newline="")
        self.csv = csv.writer(self.csv_file)
        if self.csv_file.tell() == 0:
            self.csv.writerow(["idx", "mono_ns", "wall_ms", "sensor_ts_ns", "exposure_us", "analogue_gain",
                               "digital_gain", "lux", "file"])

    def run(self):
        while True:
            item = self.q.get()
            if item is None:
                break
            img, name, row = item
            try:
                data = encode(img, self.fmt, self.quality)
                atomic_write(str(self.out / name), data)
                self.csv.writerow(row + [name])
                self.csv_file.flush()
                self.saved, self.bytes = self.saved + 1, self.bytes + len(data)
            except OSError as e:
                self.error = str(e)
                STOP.set()
        self.csv_file.close()


def parse_args():
    p = argparse.ArgumentParser(description="Record / preview the RGB camera on the Pi 5 (picamera2).")
    p.add_argument("-l", "--live", action="store_true", help="live only: no files")
    p.add_argument("-o", "--out", help="folder to record into")
    p.add_argument("--size", default="1014x760", help="saved image size WxH (default 1014x760 = half of the sensor's 2028x1520 mode)")
    p.add_argument("--fps", type=float, default=30.0,
                   help="highest camera rate (default 30); the rate used is the largest whole multiple of --save-fps below or at it")
    p.add_argument("--save-fps", type=float, default=4.0, help="images per second written to disk (default 4)")
    p.add_argument("--format", choices=["jpg", "png"], default="jpg")
    p.add_argument("--quality", type=int, default=90, help="JPEG quality (default 90)")
    p.add_argument("--rotate", type=int, choices=[0, 180], default=0, help="180 if the camera is mounted upside down")
    p.add_argument("--exposure", choices=["short", "normal"], default="short",
                   help="automatic exposure: prefer short exposure times (less blur) or the camera's normal choice")
    p.add_argument("--exposure-ms", type=float, default=0.0, help="fixed exposure time in ms (0 = automatic); at most one frame")
    p.add_argument("--gain", type=float, default=0.0, help="fixed analogue gain (0 = automatic)")
    p.add_argument("--ev", type=float, default=0.0, help="automatic exposure brighter (+) or darker (-), in stops (default 0)")
    p.add_argument("--awb", choices=AWB_MODES, default="auto", help="white balance: auto, a kind of light, or manual")
    p.add_argument("--red-gain", type=float, default=1.5, help="red gain for --awb manual")
    p.add_argument("--blue-gain", type=float, default=1.5, help="blue gain for --awb manual")
    p.add_argument("--brightness", type=float, default=0.0, help="-1 to 1 (default 0)")
    p.add_argument("--contrast", type=float, default=1.0, help="1 = unchanged")
    p.add_argument("--saturation", type=float, default=1.0, help="1 = unchanged, 0 = grey")
    p.add_argument("--sharpness", type=float, default=1.0, help="1 = unchanged")
    p.add_argument("--detect", default="off", metavar="MODEL.rpk",
                   help="object detection on the camera: the model file (a _pp model of imx500-models), or off (default)")
    p.add_argument("--detect-min", type=float, default=0.5, help="lowest confidence kept, 0 to 1 (default 0.5)")
    p.add_argument("--detect-max", type=int, default=10, help="most objects kept per image (default 10)")
    p.add_argument("--camera", default="auto", help="libcamera camera number, or auto (the imx500 if present)")
    p.add_argument("--sensor-id", type=int, default=0, help="number used in the file names (default 0)")
    p.add_argument("--preview", help="file for the newest small JPEG")
    p.add_argument("--preview-fps", type=float, default=30.0,
                   help="most preview images per second (default 30 = every camera frame)")
    p.add_argument("--preview-width", type=int, default=507)
    p.add_argument("--status", help="file for the status JSON")
    p.add_argument("--min-free-gb", type=float, default=2.0, help="stop recording below this much free disk")
    p.add_argument("--fake", action="store_true", help="test pattern instead of a camera")
    a = p.parse_args()
    if not a.live and not a.out:
        p.error("give -l (live only) or -o FOLDER (record)")
    try:
        w, h = (int(v) for v in a.size.lower().split("x"))
        a.size = (w, h)
    except ValueError:
        p.error("--size must look like 1014x760")
    if not 0 < a.save_fps <= a.fps:
        p.error("--save-fps must be between 0 and --fps")
    if not (0 <= a.detect_min <= 1 and 1 <= a.detect_max <= 100):
        p.error("--detect-min must be between 0 and 1, --detect-max between 1 and 100")
    if not 1 <= a.quality <= 100:
        p.error("--quality must be between 1 and 100")
    if min(a.exposure_ms, a.gain, a.red_gain, a.blue_gain, a.contrast, a.saturation, a.sharpness) < 0:
        p.error("exposure, gains, contrast, saturation and sharpness cannot be negative")
    a.fps_asked, a.fps = a.fps, camera_fps(a.fps, a.save_fps)
    return a


def main():
    a = parse_args()
    recording = bool(a.out)
    signal.signal(signal.SIGINT, lambda *_: STOP.set())
    signal.signal(signal.SIGTERM, lambda *_: STOP.set())

    def put_status(extra):
        if a.status:
            try:
                atomic_write(a.status, json.dumps(extra).encode())
            except OSError:
                pass

    try:
        cam = FakeCam(a) if a.fake else PiCam(a)
    except NoCamera as e:
        print("rgbget_pi: %s" % e, file=sys.stderr, flush=True)
        put_status({"mode": "off", "error": str(e), "t_wall_ms": int(time.time() * 1000)})
        return EXIT_NO_CAMERA

    out = writer = det_file = det_csv = None
    detecting = a.detect != "off"
    dets, dets_ns, det_images, det_objects = [], 0, 0, 0
    if recording:
        out = Path(a.out).expanduser()
        out.mkdir(parents=True, exist_ok=True)
        writer = Writer(out, a.format, a.quality)
        writer.start()
        if detecting:
            det_file = open(out / "detections.csv", "a", newline="")
            det_csv = csv.writer(det_file)
            if det_file.tell() == 0:
                det_csv.writerow(["idx", "mono_ns", "wall_ms", "file", "label", "score", "x", "y", "w", "h"])

    boot_minus_mono = boot_ns() - time.monotonic_ns()
    wall_minus_boot_start = time.time_ns() - boot_ns()
    start_wall_ms = int(time.time() * 1000)
    save_ns, frame_ns = 1e9 / a.save_fps, 1e9 / a.fps
    step = max(1, -(-a.size[0] // max(a.preview_width, 1)))        # keep every step-th pixel for the preview
    prev_ns = 1e9 / max(a.preview_fps, 0.1)
    st = {"last_saved": None, "last_prev": None, "save": False, "prev": False, "ts": 0}
    captured = dropped = idx = 0
    first = last = None
    exposure_us = gain = None
    md = {}
    reason = "stopped (signal)"
    t_stat, n_stat, b_stat, fps_now, mbps = time.monotonic(), 0, 0, 0.0, 0.0
    print("rgbget_pi: %s, %dx%d, camera %.3g fps, %s" % (
        cam.model, a.size[0], a.size[1], a.fps,
        ("saving %.3g images/s as %s to %s" % (a.save_fps, a.format, out)) if recording else "live only"), flush=True)
    if abs(a.fps - a.fps_asked) > 1e-9:
        print("rgbget_pi: note: camera at %.3g fps, not %.3g: a whole multiple of %.3g images/s (every %d-th frame saved)" % (
            a.fps, a.fps_asked, a.save_fps, round(a.fps / a.save_fps)), flush=True)
    for note in cam.notes:
        print("rgbget_pi: note: %s" % note, flush=True)

    def want(md):
        ts = md.get("SensorTimestamp") or boot_ns()
        st["ts"] = ts
        # save_ns is N whole frames (camera_fps), so this limit sits half a frame before the N-th frame:
        # the N-th frame after the last saved one is taken, whatever the jitter in the timestamps.
        st["save"] = recording and (st["last_saved"] is None or ts - st["last_saved"] >= save_ns - frame_ns / 2)
        # the same rule for the preview: with --preview-fps at or above the camera rate, every frame
        st["prev"] = bool(a.preview) and (st["last_prev"] is None or ts - st["last_prev"] >= prev_ns - frame_ns / 2)
        return st["save"] or st["prev"]

    try:
        while not STOP.is_set():
            md, img = cam.next_frame(want)
            captured += 1
            exposure_us, gain = md.get("ExposureTime", exposure_us), md.get("AnalogueGain", gain)
            ts = st["ts"]
            if detecting and img is not None:             # only for frames that are saved or shown
                found = cam.detections(md, a)
                if found is not None:
                    dets, dets_ns = found, ts
                elif ts - dets_ns > 300_000_000:          # no result for 0.3 s: the last one is too old to show
                    dets = []
            if st["save"] and img is not None:
                st["last_saved"] = ts
                wall_ms = (ts + time.time_ns() - boot_ns()) // 1_000_000
                mono_ns = ts - boot_minus_mono
                name = "rgb_capture_%d_%d_%d.%s" % (a.sensor_id, idx, wall_ms, a.format)
                row = [idx, mono_ns, wall_ms, ts, md.get("ExposureTime", ""), md.get("AnalogueGain", ""),
                       md.get("DigitalGain", ""), md.get("Lux", "")]
                try:
                    writer.q.put_nowait((img, name, row))
                    mark = {"idx": idx, "mono_ns": mono_ns, "wall_ms": wall_ms}
                    if det_csv:
                        for label, score, x, y, w, h in dets:
                            det_csv.writerow([idx, mono_ns, wall_ms, name, label, "%.3f" % score, round(x * a.size[0]),
                                              round(y * a.size[1]), round(w * a.size[0]), round(h * a.size[1])])
                        det_images, det_objects = det_images + bool(dets), det_objects + len(dets)
                    first, last, idx = first or mark, mark, idx + 1
                except queue.Full:
                    dropped += 1
            if st["prev"] and img is not None:
                st["last_prev"] = ts
                try:
                    small = encode(np.ascontiguousarray(img[::step, ::step]), "jpg", 70)
                    atomic_write(a.preview, with_time(small, ts - boot_minus_mono, dets if detecting else None))
                except OSError:
                    pass
            now = time.monotonic()
            if now - t_stat >= 1.0:
                written = writer.bytes if writer else 0
                fps_now, mbps = (captured - n_stat) / (now - t_stat), (written - b_stat) / 1e6 / (now - t_stat)
                t_stat, n_stat, b_stat = now, captured, written
                put_status({"mode": "recording" if recording else "live", "camera": cam.model, "size": list(a.size),
                            "capture_fps": round(fps_now, 1), "save_fps": a.save_fps, "format": a.format,
                            "saved": writer.saved if writer else 0, "dropped": dropped,
                            "mb_written": round(written / 1e6, 1), "mb_per_s": round(mbps, 2),
                            "exposure_ms": round(exposure_us / 1000, 2) if exposure_us else None,
                            "gain": round(gain, 2) if gain else None, "colour_gains": reported(md).get("colour_gains"),
                            "limits": cam.limits, "notes": cam.notes,
                            "detect": {"on": detecting and getattr(cam, "imx", True) is not None, "objects": len(dets)} if detecting else None,
                            "t_wall_ms": int(time.time() * 1000)})
                if det_file:
                    det_file.flush()
                if recording and shutil.disk_usage(out).free < a.min_free_gb * 1e9:
                    reason = "disk almost full (less than %.1f GB free)" % a.min_free_gb
                    break
    except Exception as e:                                # camera error mid-run: close the files properly
        reason = "camera error: %s" % e
        print("rgbget_pi: %s" % reason, file=sys.stderr, flush=True)
    finally:
        cam.close()

    if det_file:
        det_file.close()
    if writer:
        writer.q.put(None)
        writer.join(timeout=30)
        if writer.error:
            reason = "write error: %s" % writer.error
        stop_wall_ms = int(time.time() * 1000)
        run = {"recorder": "rgbget_pi", "camera": cam.model, "fake": a.fake, "size": list(a.size),
               "sensor_mode": cam.sensor, "capture_fps": a.fps, "capture_fps_asked": a.fps_asked,
               "save_fps": a.save_fps, "format": a.format,
               "jpeg_quality": a.quality if a.format == "jpg" else None, "rotate_deg": a.rotate,
               "exposure_mode": a.exposure, "sensor_id": a.sensor_id, "notes": cam.notes,
               "picture": {"exposure_mode": a.exposure, "exposure_ms": a.exposure_ms or "auto", "gain": a.gain or "auto",
                           "exposure_compensation_ev": a.ev, "white_balance": a.awb,
                           "red_gain": a.red_gain if a.awb == "manual" else None,
                           "blue_gain": a.blue_gain if a.awb == "manual" else None,
                           "brightness": a.brightness, "contrast": a.contrast, "saturation": a.saturation,
                           "sharpness": a.sharpness},
               "controls_sent": cam.sent, "camera_reported": reported(md),
               "detection": {"model": a.detect, "ran": getattr(cam, "imx", True) is not None, "min_score": a.detect_min,
                             "max_objects_per_image": a.detect_max, "images_with_objects": det_images,
                             "objects_written": det_objects, "file": "detections.csv",
                             "box": "x, y, w, h in pixels of the saved image, from its top left"} if detecting else None,
               "frames_captured": captured, "frames_saved": writer.saved, "frames_dropped_queue_full": dropped,
               "mb_written": round(writer.bytes / 1e6, 1), "first_frame": first, "last_frame": last,
               "start_wall_ms": start_wall_ms, "stop_wall_ms": stop_wall_ms,
               "duration_s": round((stop_wall_ms - start_wall_ms) / 1000, 1), "stop_reason": reason,
               "clock": "sensor_ts_ns = libcamera SensorTimestamp (CLOCK_BOOTTIME); mono_ns = the same instant "
                        "on CLOCK_MONOTONIC (evtget's clock); wall_ms = the same instant as Unix ms",
               "boottime_minus_monotonic_ns": boot_minus_mono,
               "wall_minus_boottime_ns_start": wall_minus_boot_start,
               "wall_minus_boottime_ns_stop": time.time_ns() - boot_ns()}
        (out / "run.json").write_text(json.dumps(run, indent=2))
        print("rgbget_pi: %d images saved, %d dropped, %s" % (writer.saved, dropped, reason), flush=True)
    put_status({"mode": "off", "t_wall_ms": int(time.time() * 1000)})
    return EXIT_DROPPED if dropped else 0


if __name__ == "__main__":
    sys.exit(main())
