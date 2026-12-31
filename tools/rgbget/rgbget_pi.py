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
and sends the objects it found with the frame metadata, so the Pi only reads a short list. Only models that finish their work on the camera are
used (the "_pp" files in /usr/share/imx500-models, e.g. the MobileNet SSD one). The objects of
each saved image with a detection result go to detections.csv (idx, mono_ns, wall_ms, file, label, score, and the box in
pixels of the saved image); the preview carries them for the live view, which draws the boxes in
the browser. If the model cannot be loaded, the camera runs without detection and says why.
--save-annotated saves matching copies under annotated/. annotated/frames.csv identifies the source
frame and whether it had objects, no objects, or no inference result. The clean images stay unchanged.

While running it also writes (for the dashboard)
  --preview FILE   newest image as a small JPEG, replaced at every camera frame (--preview-fps caps
                   it). Its first JPEG comment is "t_mono_ns=<the frame's time on CLOCK_MONOTONIC>",
                   so the live view can show the images evenly spaced and in step with the events;
                   with detection, " det=[[label, score, x, y, w, h], ...]" follows (0 to 1 of the picture).
  --status FILE    JSON: mode, capture fps, images saved, dropped, MB written, exposure

Exit codes: 0 clean; 1 capture or output failure; 3 dropped images; 4 no camera / picamera2; 5 low storage.
Needs python3-picamera2 (and the imx500 firmware package for the AI Camera), numpy, Pillow.
"""
import argparse
import csv
import errno
import io
import json
import math
import os
import queue
import shutil
import signal
import sys
import tempfile
import threading
import time
from contextlib import suppress
from numbers import Integral, Real
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

EXIT_ERROR, EXIT_DROPPED, EXIT_NO_CAMERA, EXIT_LOW_DISK = 1, 3, 4, 5
# Names of the classes of the ready-made detection models (COCO), used when the model file brings none.
COCO = ("person,bicycle,car,motorcycle,airplane,bus,train,truck,boat,traffic light,fire hydrant,-,stop sign,"
        "parking meter,bench,bird,cat,dog,horse,sheep,cow,elephant,bear,zebra,giraffe,-,backpack,umbrella,-,-,"
        "handbag,tie,suitcase,frisbee,skis,snowboard,sports ball,kite,baseball bat,baseball glove,skateboard,"
        "surfboard,tennis racket,bottle,-,wine glass,cup,fork,knife,spoon,bowl,banana,apple,sandwich,orange,"
        "broccoli,carrot,hot dog,pizza,donut,cake,chair,couch,potted plant,bed,-,dining table,-,-,toilet,-,tv,"
        "laptop,mouse,remote,keyboard,cell phone,microwave,oven,toaster,sink,refrigerator,-,book,clock,vase,"
        "scissors,teddy bear,hair drier,toothbrush").split(",")
AWB_MODES = ("auto", "incandescent", "tungsten", "fluorescent", "indoor", "daylight", "cloudy", "manual")
FRAME_FIELDS = ("ExposureTime", "AnalogueGain", "DigitalGain", "Lux")
MAX_QUEUED_FRAMES = 32
MAX_QUEUED_PIXEL_BYTES = 96 * 1024**2
STOP = threading.Event()


class NoCamera(Exception):
    pass


def boot_ns():
    """CLOCK_BOOTTIME, the clock of libcamera's SensorTimestamp (macOS has none: monotonic)."""
    clk = getattr(time, "CLOCK_BOOTTIME", None)
    return time.clock_gettime_ns(clk) if clk is not None else time.monotonic_ns()


def atomic_write(path, data):
    fd, tmp = tempfile.mkstemp(prefix=".rgbget-", dir=Path(path).parent)
    try:
        with os.fdopen(fd, "wb") as f:
            if f.write(data) != len(data):
                raise OSError(errno.EIO, "short write to %s" % path)
        os.replace(tmp, path)
    except BaseException:
        with suppress(OSError):
            os.unlink(tmp)
        raise


def with_time(jpeg, mono_ns, dets=None):
    """The JPEG with the frame's time (and the objects found in it) as its first comment (still a normal
    JPEG for every reader)."""
    note = b"t_mono_ns=%d" % mono_ns
    if dets is not None:
        # Bound label length so 100 detections fit in one JPEG comment even with escaped Unicode.
        note += b" det=" + json.dumps([[d[0][:40]] + [round(v, 4) for v in d[1:]] for d in dets],
                                     separators=(",", ":"), allow_nan=False).encode()
    return jpeg[:2] + b"\xff\xfe" + (len(note) + 2).to_bytes(2, "big") + note + jpeg[2:]


def encode(img, fmt, quality):
    out = io.BytesIO()
    if not isinstance(img, Image.Image):
        img = Image.fromarray(img)
    if fmt == "png":
        img.save(out, "PNG", compress_level=1)
    else:
        img.save(out, "JPEG", quality=quality)
    return out.getvalue()


def pixel_boxes(detections, width, height):
    """Convert normalized boxes once so the overlay and detections.csv agree."""
    boxes = []
    for label, score, x, y, w, h in detections or ():
        left, top = round(x * width), round(y * height)
        right, bottom = round((x + w) * width), round((y + h) * height)
        if right > left and bottom > top:
            boxes.append((label, score, left, top, right - left, bottom - top))
    return boxes


def clip_box(x, y, w, h, width, height, rotate):
    left, top = max(0, x), max(0, y)
    right, bottom = min(width, x + w), min(height, y + h)
    if right <= left or bottom <= top:
        return None
    if rotate == 180:
        left, right = width - right, width - left
        top, bottom = height - bottom, height - top
    return left / width, top / height, (right - left) / width, (bottom - top) / height


def annotate(img, boxes):
    result = Image.fromarray(img).copy()
    draw = ImageDraw.Draw(result)
    ink = (255, 238, 72)
    for label, score, x, y, w, h in boxes:
        draw.rectangle((x, y, x + w - 1, y + h - 1), outline=ink, width=2)
        text = "%s %.0f%%" % (str(label)[:32], score * 100)
        try:
            draw.text((x + 3, y + 2), text, fill=ink)
        except UnicodeError:
            draw.text((x + 3, y + 2), text.encode("ascii", "replace").decode("ascii"), fill=ink)
    return result


def finite_number(value):
    if isinstance(value, Real) and not isinstance(value, bool):
        with suppress(OverflowError):
            if math.isfinite(value):
                return int(value) if isinstance(value, Integral) else float(value)
    return None


def reported(md):
    """What the camera said about a frame (its metadata), for the status and run.json."""
    out = {}
    for key, name, nd in (("ExposureTime", "exposure_us", 0), ("AnalogueGain", "analogue_gain", 3),
                          ("DigitalGain", "digital_gain", 3), ("ColourTemperature", "colour_temperature_k", 0),
                          ("Lux", "lux", 1)):
        value = finite_number(md.get(key))
        if value is not None:
            out[name] = round(float(value), nd) if nd else int(value)
    try:
        red, blue = map(finite_number, md["ColourGains"])
        if red is not None and blue is not None:
            out["colour_gains"] = [round(red, 3), round(blue, 3)]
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
        if a.detect != "off" and "imx500" not in self.model.lower():
            self.notes.append("object detection is off: the selected camera is not an IMX500")
        elif a.detect != "off":                       # the model goes onto the camera's chip, before the camera opens
            try:
                if not os.path.exists(a.detect):
                    raise FileNotFoundError("no model file %s (sudo apt install imx500-models)" % a.detect)
                from picamera2.devices import IMX500
                multiple = sum("imx500" in str(i.get("Model", "")).lower() for i in infos) > 1
                self.imx = IMX500(a.detect, camera_id=pick["Id"]) if multiple else IMX500(a.detect)
                if self.imx.camera_num != pick.get("Num", 0):
                    raise ValueError("model loaded on a different camera than the one selected")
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
        try:
            self._start(a, libcamera)
        except Exception:
            with suppress(Exception):
                self.close()
            raise

    def _start(self, a, libcamera):
        frame_us = int(round(1e6 / a.fps))
        turn = libcamera.Transform(hflip=1, vflip=1) if a.rotate == 180 else libcamera.Transform()
        cfg = self.cam.create_video_configuration(
            main={"size": a.size, "format": "BGR888"},            # picamera2's "BGR888" = R, G, B in memory
            controls={"FrameDurationLimits": (frame_us, frame_us)}, buffer_count=6, transform=turn)
        self.cam.configure(cfg)
        config = self.cam.camera_configuration()
        main = config["main"]
        self.size = tuple(main["size"])
        if len(self.size) != 2 or any(type(v) is not int or v <= 0 for v in self.size):
            raise ValueError("invalid configured RGB size: %r" % (self.size,))
        w, h = self.size
        # make_array may return a view over the copied, padded camera buffer.
        self.frame_bytes = max(w * 3, main.get("stride", 0)) * h
        self.frame_bytes = max(self.frame_bytes, main.get("framesize", 0))
        self.cam.start()
        self.limits, self.sent = {}, {}
        self._picture(a, libcamera.controls, frame_us)
        try:
            self.sensor = {k: (list(v) if isinstance(v, tuple) else v)
                           for k, v in dict(config.get("sensor") or {}).items()}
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
            w = min(max(v, lo), hi) if math.isfinite(lo) and math.isfinite(hi) and hi >= lo else v
            if abs(w - v) > 1e-9:
                self.notes.append("%s %g is outside the camera's range %g to %g: %g used" % (name, v, lo, hi, w))
            return w

        try:
            lo, hi = map(float, ranges["ExposureTime"][:2])
            gain = list(map(float, ranges["AnalogueGain"][:2]))
            if all(map(math.isfinite, (lo, hi, *gain))):
                self.limits["exposure_ms"] = [round(lo / 1000, 3), round(min(hi, frame_us) / 1000, 3)]
                self.limits["gain"] = gain
        except Exception:
            pass
        want = []
        if a.exposure_ms > 0:                         # a fixed exposure time; it cannot be longer than one frame
            want.append(("ExposureTime", int(min(fit("ExposureTime", a.exposure_ms * 1000), frame_us))))
        elif a.exposure == "short":                   # automatic, preferring short exposures: less blur while walking
            want.append(("AeExposureMode", getattr(getattr(C, "AeExposureModeEnum", None), "Short", None)))
        if a.gain > 0:
            want.append(("AnalogueGain", float(fit("AnalogueGain", a.gain))))
        if a.ev and not (a.exposure_ms > 0 and a.gain > 0):
            want.append(("ExposureValue", float(fit("ExposureValue", a.ev))))
        if a.awb == "manual":
            want.append(("ColourGains", (float(fit("ColourGains", a.red_gain)), float(fit("ColourGains", a.blue_gain)))))
        elif a.awb != "auto":
            want.append(("AwbMode", getattr(getattr(C, "AwbModeEnum", None), a.awb.capitalize(), None)))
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
            return None
        try:
            outs = self.imx.get_outputs(md, add_batch=True)
            if outs is None:
                return None
            boxes, scores, classes = (np.asarray(tensor[0], dtype=float) for tensor in outs[:3])
            if scores.ndim != 1 or classes.shape != scores.shape or boxes.shape != (scores.size, 4):
                raise ValueError("expected N×4 boxes, N scores and N classes")
            if self.box_xy:
                boxes = boxes[:, [1, 0, 3, 2]]
            if self.box_norm:
                input_w, input_h = self.imx.get_input_size()
                boxes = boxes / (input_h, input_w, input_h, input_w)
            width, height = self.size
            found = []
            valid = np.flatnonzero((scores >= a.detect_min) & (scores <= 1))
            for i in valid[np.argsort(-scores[valid])]:
                y0, x0, y1, x1 = np.clip(boxes[i], 0, 1)
                n = float(classes[i])
                if not (n.is_integer() and 0 <= n <= 2**31 - 1
                        and np.isfinite(boxes[i]).all() and x0 < x1 and y0 < y1):
                    continue
                rect = self.imx.convert_inference_coords((y0, x0, y1, x1), md, self.cam)
                if not all(map(math.isfinite, rect)):
                    continue
                # The helper maps the crop and stream size. It does not apply the stream transform.
                box = clip_box(*rect, width, height, a.rotate)
                if box is not None:
                    label = str(self.labels[int(n)]) if n < len(self.labels) else "class %d" % n
                    found.append((label.encode("utf-8", "replace").decode("utf-8"), float(scores[i]), *box))
                    if len(found) == a.detect_max:
                        break
            return found
        except Exception as e:
            note = "object detection result unavailable: %s" % e
            if not any(n.startswith("object detection result unavailable:") for n in self.notes):
                self.notes.append(note)
            return None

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
        except Exception:
            with suppress(Exception):
                self.cam.close()
            raise
        else:
            self.cam.close()


class FakeCam:
    """A test pattern at the asked size and rate, for trying the recorder and dashboard without a camera.
    The picture settings change the pattern roughly as they change a real picture, so that a test can
    see them arrive in the live view and in the saved images."""
    model, sensor = "fake test pattern", {}
    TINT = {"incandescent": (0.75, 1.5), "tungsten": (0.8, 1.4), "fluorescent": (0.9, 1.2), "indoor": (0.95, 1.1),
            "daylight": (1.1, 0.9), "cloudy": (1.2, 0.8)}        # red, blue against automatic

    def __init__(self, a):
        self.size = a.size
        self.fps, (w, h) = a.fps, a.size
        self.frame_bytes = w * h * 3
        self.notes, self.sent = [], {}
        self.limits = {"exposure_ms": [0.1, round(1000 / a.fps, 3)], "gain": [1.0, 16.0]}
        yy, xx = np.mgrid[0:h, 0:w]
        img = np.stack([xx * 255 // max(w - 1, 1), yy * 255 // max(h - 1, 1), np.full((h, w), 90)], -1).astype(float)
        self.exposure_us = int(min(a.exposure_ms, 1000 / a.fps) * 1000) if a.exposure_ms > 0 else 8000
        self.gain = min(max(a.gain, 1.0), 16.0) if a.gain > 0 else 1.0
        light = self.exposure_us / 8000 * self.gain
        if not (a.exposure_ms > 0 and a.gain > 0):
            light *= 2.0 ** min(max(a.ev, -32), 32)  # shortcut: fake exposure saturates, revisit for sensor calibration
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
        x, y, s = self.target()
        chair = clip_box(.05, .6, .2, .3, 1, 1, a.rotate)
        found = [("person", 0.87, x / self.w, y / self.h, s / self.w, s / self.h),
                 ("chair", 0.42, *chair)]
        return [d for d in found if d[1] >= a.detect_min][:a.detect_max]

    def target(self):
        s = min(max(8, self.h // 8), self.w, self.h)
        x, y = (self.n * 7) % max(self.w - s + 1, 1), (self.h - s) // 2
        return (self.w - x - s, self.h - y - s, s) if self.turned else (x, y, s)

    def next_frame(self, want):
        self.t_next += 1.0 / self.fps
        if STOP.wait(max(0.0, self.t_next - time.monotonic())):
            return None, None
        self.n += 1
        md = {"SensorTimestamp": boot_ns(), "ExposureTime": self.exposure_us, "AnalogueGain": self.gain, "DigitalGain": 1.0,
              "Lux": 300.0, "ColourGains": (1.5 * self.colour[0], 1.5 * self.colour[1]), "ColourTemperature": 4500}
        if not want(md):
            return md, None
        img = self.base.copy()
        x, y, s = self.target()
        img[y:y + s, x:x + s] = self.white
        return md, img

    def close(self):
        pass


# ---------------------------------------------------------------- recorder
def open_csv(path, header):
    f = open(path, "xb", buffering=0)
    try:
        append_csv(f, [header])
    except Exception:
        with suppress(OSError):
            f.close()
        with suppress(OSError):
            path.unlink()
        raise
    return f


def append_csv(file, rows):
    # One unbuffered batch lets a partial write roll back to the last indexed frame.
    text = io.StringIO(newline="")
    csv.writer(text).writerows(rows)
    data = text.getvalue().encode("utf-8")
    offset = file.tell()
    try:
        if file.write(data) != len(data):
            raise OSError(errno.EIO, "short write to %s" % file.name)
    except OSError:
        with suppress(OSError):
            file.truncate(offset)
            file.seek(offset)
        raise


class FrameQueue(queue.Queue):
    high_water = 0

    def _put(self, item):
        # Queue holds its mutex here, so the writer cannot race the high-water sample.
        super()._put(item)
        self.high_water = max(self.high_water, len(self.queue))


class Writer(threading.Thread):
    """Encodes and writes images off the capture loop. A full queue drops the image (counted)."""

    def __init__(self, out, fmt, quality, detecting, annotated, *, frame_bytes):
        super().__init__(daemon=False)
        self.out, self.fmt, self.quality = out, fmt, quality
        if not 0 < frame_bytes <= MAX_QUEUED_PIXEL_BYTES:
            raise ValueError("RGB frame size %d bytes exceeds the recording queue budget" % frame_bytes)
        self.frame_bytes = frame_bytes
        self.q = FrameQueue(min(MAX_QUEUED_FRAMES, MAX_QUEUED_PIXEL_BYTES // frame_bytes))
        self.dropped = 0
        self.first_drop_ns = self.last_drop_ns = None
        self.write_started_ns = None
        self.max_queue_wait_ns = self.max_write_ns = 0
        self.draining = threading.Event()
        self.first = self.last = None
        self.saved = self.bytes = 0
        self.det_images = self.det_objects = self.annotated_bytes = 0
        self.error = ""
        self.error_code = EXIT_ERROR
        self.csv_file = open_csv(out / "frames.csv",
                                 ["idx", "mono_ns", "wall_ms", "sensor_ts_ns", "exposure_us",
                                  "analogue_gain", "digital_gain", "lux", "file"])
        self.det_file = self.annotated_file = None
        if detecting:
            try:
                self.det_file = open_csv(out / "detections.csv",
                                         ["idx", "mono_ns", "wall_ms", "file", "label", "score", "x", "y", "w", "h"])
            except OSError:
                with suppress(OSError):
                    self.csv_file.close()
                with suppress(OSError):
                    (out / "frames.csv").unlink()
                raise
        self.annotations = {"enabled": annotated, "saved": 0, "unavailable": 0, "failed": 0, "error": "", "mb_written": 0.0,
                            "index": None}
        if annotated:
            try:
                directory = out / "annotated"
                directory.mkdir(exist_ok=True)
                self.annotated_file = open_csv(directory / "frames.csv",
                                               ["idx", "mono_ns", "wall_ms", "file", "detection_state"])
                self.annotations["index"] = "annotated/frames.csv"
            except OSError as e:
                self.annotations["error"] = str(e)

    def submit(self, img, name, row, detections):
        now_ns = time.monotonic_ns()
        try:
            self.q.put_nowait((img, name, row, detections, now_ns))
        except queue.Full:
            self.dropped += 1
            if self.first_drop_ns is None:
                self.first_drop_ns = now_ns
            self.last_drop_ns = now_ns
            return False
        return True

    def diagnostics(self):
        started_ns = self.write_started_ns
        return {"capacity_frames": self.q.maxsize, "high_water_frames": self.q.high_water,
                "pixel_bytes_per_frame": self.frame_bytes,
                "max_queue_wait_ms": round(self.max_queue_wait_ns / 1e6, 3),
                "max_write_ms": round(self.max_write_ns / 1e6, 3),
                "current_write_ms": round((time.monotonic_ns() - started_ns) / 1e6, 3) if started_ns is not None else None,
                "first_drop_mono_ns": self.first_drop_ns, "last_drop_mono_ns": self.last_drop_ns}

    def finish_write(self):
        if self.write_started_ns is not None:
            self.max_write_ns = max(self.max_write_ns, time.monotonic_ns() - self.write_started_ns)
            self.write_started_ns = None

    def run(self):
        try:
            while True:
                # Only an empty check made after capture stops can end the drain.
                draining = self.draining.is_set()
                try:
                    item = self.q.get_nowait() if draining else self.q.get(timeout=.1)
                except queue.Empty:
                    if draining:
                        break
                    continue
                img, name, row, detections, queued_ns = item
                self.write_started_ns = time.monotonic_ns()
                self.max_queue_wait_ns = max(self.max_queue_wait_ns, self.write_started_ns - queued_ns)
                image = self.out / name
                written = False
                try:
                    data = encode(img, self.fmt, self.quality)
                    atomic_write(image, data)
                    written = True
                    append_csv(self.csv_file, [row + [name]])
                    self.last = {"idx": row[0], "mono_ns": row[1], "wall_ms": row[2]}
                    self.first = self.first or self.last
                    self.saved, self.bytes = self.saved + 1, self.bytes + len(data)
                except Exception as e:
                    self.error = "%s: %s" % (name, e)
                    self.error_code = output_exit(e)
                    if written:
                        with suppress(OSError):
                            image.unlink()
                    STOP.set()
                    break
                boxes = pixel_boxes(detections, img.shape[1], img.shape[0])
                if self.annotated_file:
                    self.save_annotated(img, name, row, boxes, detections is None, data)
                elif self.annotations["enabled"]:
                    self.annotations["failed"] += 1
                if self.det_file and boxes:
                    append_csv(self.det_file, (row[:3] + [name, label, "%.3f" % score, x, y, w, h]
                                               for label, score, x, y, w, h in boxes))
                    self.det_images += 1
                    self.det_objects += len(boxes)
                self.finish_write()
        except Exception as e:
            self.error, self.error_code = str(e) or type(e).__name__, output_exit(e)
            STOP.set()
        finally:
            self.finish_write()
            self.close_files()

    def close_files(self):
        for file in (self.csv_file, self.det_file, self.annotated_file):
            if file:
                try:
                    file.close()
                except OSError as e:
                    if file is self.annotated_file:
                        self.annotations["error"] = self.annotations["error"] or str(e)
                    elif not self.error:
                        self.error, self.error_code = str(e), output_exit(e)

    def save_annotated(self, img, name, row, boxes, unavailable, data):
        """If this frame has no boxes, keep the clean bytes and still index the result."""
        state = "unavailable" if unavailable else "objects" if boxes else "no_objects"
        path = self.out / "annotated" / name
        written = False
        try:
            if boxes:
                data = encode(annotate(img, boxes), self.fmt, self.quality)
            atomic_write(path, data)
            written = True
            append_csv(self.annotated_file, [row[:3] + [name, state]])
        except Exception as e:
            self.annotations["failed"] += 1
            self.annotations["error"] = "%s: %s" % (name, e)
            if written:
                with suppress(OSError):
                    path.unlink()
            return
        self.bytes += len(data)
        self.annotated_bytes += len(data)
        self.annotations.update(saved=self.annotations["saved"] + 1,
                                unavailable=self.annotations["unavailable"] + unavailable,
                                mb_written=round(self.annotated_bytes / 1e6, 1))


def output_exit(err):
    return EXIT_LOW_DISK if getattr(err, "errno", None) in (errno.ENOSPC, errno.EDQUOT) else EXIT_ERROR


def disk_low(path, minimum):
    if minimum == 0:
        return False
    while not path.exists() and path != path.parent:
        path = path.parent
    return shutil.disk_usage(path).free / 1e9 < minimum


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
    p.add_argument("--save-annotated", action="store_true", help="save matching annotated images (requires --detect)")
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
    if a.live == bool(a.out):
        p.error("give either -l (live only) or -o FOLDER (record)")
    for key, value in vars(a).items():
        if isinstance(value, float) and not math.isfinite(value):
            p.error("--%s must be finite" % key.replace("_", "-"))
    try:
        w, h = (int(v) for v in a.size.lower().split("x"))
        if w <= 0 or h <= 0:
            raise ValueError
        a.size = (w, h)
    except ValueError:
        p.error("--size must look like 1014x760")
    if not 0 < a.save_fps <= a.fps <= 30 or not math.isfinite(1e9 / a.save_fps):
        p.error("--save-fps must have a finite frame interval and be at most --fps (maximum 30 fps)")
    if a.preview_width <= 0 or a.preview_fps <= 0 or not math.isfinite(1e9 / a.preview_fps):
        p.error("--preview-width and --preview-fps must be positive with a finite frame interval")
    if not (0 <= a.detect_min <= 1 and 1 <= a.detect_max <= 100):
        p.error("--detect-min must be between 0 and 1, --detect-max between 1 and 100")
    if a.save_annotated and a.detect == "off":
        p.error("--save-annotated requires --detect MODEL.rpk")
    if not 1 <= a.quality <= 100:
        p.error("--quality must be between 1 and 100")
    if min(a.exposure_ms, a.gain, a.red_gain, a.blue_gain, a.contrast, a.saturation, a.sharpness) < 0:
        p.error("exposure, gains, contrast, saturation and sharpness cannot be negative")
    if max(abs(v) for v in (a.exposure_ms, a.gain, a.ev, a.red_gain, a.blue_gain, a.brightness,
                            a.contrast, a.saturation, a.sharpness)) > np.finfo(np.float32).max:
        p.error("picture settings must fit in a 32-bit float")
    if a.min_free_gb < 0:
        p.error("--min-free-gb must be a non-negative number")
    a.fps_asked, a.fps = a.fps, camera_fps(a.fps, a.save_fps)
    if 1e6 / a.fps > min(2**31 - 1, 1e6 * threading.TIMEOUT_MAX):
        p.error("camera frame interval is too long")
    return a


def main():
    a = parse_args()
    recording = bool(a.out)
    STOP.clear()
    signal.signal(signal.SIGINT, lambda *_: STOP.set())
    signal.signal(signal.SIGTERM, lambda *_: STOP.set())
    writer = None
    captured = idx = 0
    status_warned = False

    def put_status(extra):
        nonlocal status_warned
        if a.status:
            try:
                if writer:
                    extra["writer_queue"] = writer.diagnostics()
                atomic_write(a.status, json.dumps(extra, allow_nan=False).encode())
            except (OSError, ValueError, TypeError) as e:
                if not status_warned:
                    print("rgbget_pi: status write failed: %s" % e, file=sys.stderr, flush=True)
                    status_warned = True

    def finish(code, reason):
        saved = writer.saved if writer else 0
        dropped = writer.dropped if writer else 0
        status = {"mode": "off", "exit_code": code, "stop_reason": reason,
                  "captured": captured, "saved": saved, "dropped": dropped, "queued_unsaved": idx - saved,
                  "t_wall_ms": int(time.time() * 1000)}
        if writer:
            status["annotations"] = dict(writer.annotations)
        failed = code not in (0, EXIT_DROPPED)
        if failed:
            status["error"] = reason
        if writer:
            print("rgbget_pi: %d images saved, %d dropped, %d queued but unsaved, %s" %
                  (saved, dropped, idx - saved, reason), file=sys.stderr if failed else sys.stdout, flush=True)
        elif failed:
            print("rgbget_pi: %s" % reason, file=sys.stderr, flush=True)
        put_status(status)
        return code

    def sidecar(path):
        if path:
            path = Path(path).expanduser()
            return path.parent.resolve() / path.name

    try:
        out = Path(a.out).expanduser().resolve() if recording else None
        out_entry = sidecar(a.out)
        preview, status = sidecar(a.preview), sidecar(a.status)
        if preview is not None and preview == status:
            raise ValueError("--preview and --status must use different files")
        for path in (preview, status):
            if out is not None and path is not None and (
                path in (out, out_entry, out / "annotated") or path in out.parents or out / "annotated" in path.parents
                or (path.parent == out and (path.name in ("frames.csv", "detections.csv", "run.json")
                                            or path.name.startswith("rgb_capture_")))
            ):
                raise ValueError("preview/status path overlaps recording outputs: %s" % path)
    except (OSError, ValueError, RuntimeError) as e:
        # The requested status path may itself be the conflicting recording file.
        a.status = None
        return finish(output_exit(e), str(e))
    a.preview = preview
    # An in-folder status file must wait until the empty recording directory has been claimed.
    a.status = None if out is not None and status is not None and out in status.parents else status
    put_status({"mode": "starting", "t_wall_ms": int(time.time() * 1000)})

    low_disk = "disk almost full (less than %.1f GB free)" % a.min_free_gb
    if recording:
        try:
            if disk_low(out, a.min_free_gb):
                return finish(EXIT_LOW_DISK, low_disk)
        except OSError as e:
            return finish(output_exit(e), "storage check failed: %s" % e)
    if STOP.is_set():
        return finish(0, "stopped (signal)")
    try:
        cam = FakeCam(a) if a.fake else PiCam(a)
    except NoCamera as e:
        return finish(EXIT_NO_CAMERA, str(e))
    except Exception as e:
        return finish(EXIT_ERROR, "camera startup failed: %s" % e)

    detecting = a.detect != "off"
    if recording:
        try:
            out.mkdir(parents=True, exist_ok=True)
            if any(out.iterdir()):
                raise FileExistsError("Recording folder is not empty: %s" % out)
            writer = Writer(out, a.format, a.quality, detecting, a.save_annotated, frame_bytes=cam.frame_bytes)
            writer.start()
        except Exception as e:
            with suppress(Exception):
                cam.close()
            if writer:
                writer.close_files()
            return finish(output_exit(e), "could not open recording: %s" % e)
        if a.status is None and status is not None:
            a.status = status
            put_status({"mode": "starting", "t_wall_ms": int(time.time() * 1000)})

    boot_minus_mono = boot_ns() - time.monotonic_ns()
    wall_minus_boot_start = time.time_ns() - boot_ns()
    start_wall_ms = int(time.time() * 1000)
    start_mono = time.monotonic()
    save_ns, frame_ns = 1e9 / a.save_fps, 1e9 / a.fps
    width, height = cam.size
    preview_width = min(width, a.preview_width)
    preview_size = (preview_width, max(1, round(height * preview_width / width)))
    prev_ns = 1e9 / a.preview_fps
    st = {"last_saved": None, "last_prev": None, "save": False, "prev": False, "ts": 0}
    report = {}
    reason = "stopped (signal)"
    exit_code = 0
    ready_reported = False
    t_stat, n_stat, b_stat, fps_now, mbps = time.monotonic(), 0, 0, 0.0, 0.0
    print("rgbget_pi: %s, %dx%d, camera %.3g fps, %s" % (
        cam.model, width, height, a.fps,
        ("saving %.3g images/s as %s to %s" % (a.save_fps, a.format, out)) if recording else "live only"), flush=True)
    if abs(a.fps - a.fps_asked) > 1e-9:
        print("rgbget_pi: note: camera at %.3g fps, not %.3g: a whole multiple of %.3g images/s (every %d-th frame saved)" % (
            a.fps, a.fps_asked, a.save_fps, round(a.fps / a.save_fps)), flush=True)
    for note in cam.notes:
        print("rgbget_pi: note: %s" % note, flush=True)

    def want(md):
        ts = md.get("SensorTimestamp")
        if not isinstance(ts, Integral) or isinstance(ts, bool) or not st["ts"] < ts <= 2**63 - 1:
            raise ValueError("missing, invalid or non-increasing SensorTimestamp")
        ts = int(ts)
        st["ts"] = ts
        # save_ns is N whole frames (camera_fps), so this limit sits half a frame before the N-th frame:
        # the N-th frame after the last saved one is taken, whatever the jitter in the timestamps.
        st["save"] = recording and (st["last_saved"] is None or ts - st["last_saved"] >= save_ns - frame_ns / 2)
        st["prev"] = bool(a.preview) and (st["last_prev"] is None or a.preview_fps >= a.fps
                                         or ts - st["last_prev"] >= prev_ns)
        return st["save"] or st["prev"]

    try:
        while not STOP.is_set():
            frame_md, img = cam.next_frame(want)
            if frame_md is None:
                if STOP.is_set():
                    break
                raise RuntimeError("camera stopped returning frames")
            captured += 1
            report = reported(frame_md)
            ts = st["ts"]
            if (st["save"] or st["prev"]) and (img is None or img.shape != (height, width, 3) or img.dtype != np.uint8):
                raise ValueError("camera returned an invalid RGB frame")
            found = cam.detections(frame_md, a) if detecting and img is not None else None
            if st["save"] and img is not None:
                st["last_saved"] = ts
                wall_ms = (ts + time.time_ns() - boot_ns()) // 1_000_000
                mono_ns = ts - boot_minus_mono
                name = "rgb_capture_%d_%d_%d.%s" % (a.sensor_id, idx, wall_ms, a.format)
                row = [idx, mono_ns, wall_ms, ts] + [finite_number(frame_md.get(k)) for k in FRAME_FIELDS]
                if writer.submit(img, name, row, found):
                    idx += 1
            if st["prev"] and img is not None:
                st["last_prev"] = ts
                try:
                    small = encode(Image.fromarray(img).resize(preview_size, Image.Resampling.NEAREST), "jpg", 70)
                    atomic_write(a.preview, with_time(small, ts - boot_minus_mono, (found or []) if detecting else None))
                except (OSError, ValueError) as e:
                    if not any(n.startswith("preview write failed:") for n in cam.notes):
                        note = "preview write failed: %s" % e
                        cam.notes.append(note)
                        print("rgbget_pi: %s" % note, file=sys.stderr, flush=True)
            now = time.monotonic()
            ready = writer is None or writer.saved > 0
            if (ready and not ready_reported) or now - t_stat >= 1.0:
                ready_reported = ready
                written = writer.bytes if writer else 0
                if now - t_stat >= 1.0:
                    fps_now, mbps = (captured - n_stat) / (now - t_stat), (written - b_stat) / 1e6 / (now - t_stat)
                t_stat, n_stat, b_stat = now, captured, written
                exposure_us, gain = report.get("exposure_us"), report.get("analogue_gain")
                mode = "starting" if not ready else "recording" if recording else "live"
                put_status({"mode": mode, "camera": cam.model, "size": list(cam.size),
                            "capture_fps": round(fps_now, 1), "save_fps": a.save_fps, "format": a.format,
                            "saved": writer.saved if writer else 0, "dropped": writer.dropped if writer else 0,
                            "mb_written": round(written / 1e6, 1), "mb_per_s": round(mbps, 2),
                            "exposure_ms": round(exposure_us / 1000, 2) if exposure_us else None,
                            "gain": round(gain, 2) if gain else None, "colour_gains": report.get("colour_gains"),
                            "limits": cam.limits, "notes": cam.notes,
                            "detect": {"on": getattr(cam, "imx", True) is not None, "objects": len(found or ())} if detecting else None,
                            "annotations": dict(writer.annotations) if writer else None,
                            "t_wall_ms": int(time.time() * 1000)})
                if recording and disk_low(out, a.min_free_gb):
                    reason, exit_code = low_disk, EXIT_LOW_DISK
                    break
    except Exception as e:
        exit_code = output_exit(e)
        reason = "capture failed: %s" % e
    finally:
        if writer:
            writer.draining.set()
        try:
            cam.close()
        except Exception as e:
            if not exit_code:
                reason, exit_code = "camera shutdown failed: %s" % e, EXIT_ERROR
            else:
                cam.notes.append("camera shutdown failed: %s" % e)

    if writer:
        writer.join()
        if writer.error:
            reason, exit_code = "write error: %s" % writer.error, writer.error_code
        if writer.dropped and not exit_code:
            reason, exit_code = "stopped with queue drops", EXIT_DROPPED
        stop_wall_ms = int(time.time() * 1000)
        run = {"recorder": "rgbget_pi", "camera": cam.model, "fake": a.fake, "size": list(cam.size),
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
               "controls_sent": cam.sent, "camera_reported": report,
               "detection": {"model": a.detect, "ran": getattr(cam, "imx", True) is not None, "min_score": a.detect_min,
                              "max_objects_per_image": a.detect_max, "images_with_objects": writer.det_images,
                              "objects_written": writer.det_objects, "file": "detections.csv",
                              "box": "x, y, w, h in pixels of the saved image, from its top left"} if detecting else None,
               "annotations": dict(writer.annotations),
               "writer_queue": writer.diagnostics(),
               "frames_captured": captured, "frames_saved": writer.saved, "frames_dropped_queue_full": writer.dropped,
               "frames_queued_unsaved": idx - writer.saved, "exit_code": exit_code,
               "mb_written": round(writer.bytes / 1e6, 1), "first_frame": writer.first, "last_frame": writer.last,
               "start_wall_ms": start_wall_ms, "stop_wall_ms": stop_wall_ms,
               "duration_s": round(time.monotonic() - start_mono, 1), "stop_reason": reason,
               "clock": "sensor_ts_ns = libcamera SensorTimestamp (CLOCK_BOOTTIME); mono_ns = the same instant "
                        "on CLOCK_MONOTONIC (evtget's clock); wall_ms = the same instant as Unix ms",
               "boottime_minus_monotonic_ns": boot_minus_mono,
               "wall_minus_boottime_ns_start": wall_minus_boot_start,
               "wall_minus_boottime_ns_stop": time.time_ns() - boot_ns()}
        try:
            atomic_write(out / "run.json", json.dumps(run, indent=2, allow_nan=False).encode())
        except (OSError, ValueError, TypeError) as e:
            return finish(output_exit(e), "metadata write failed: %s" % e)
    return finish(exit_code, reason)


if __name__ == "__main__":
    sys.exit(main())
