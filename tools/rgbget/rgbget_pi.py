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

While running it also writes (for the dashboard)
  --preview FILE   newest image as a small JPEG, replaced at every camera frame (--preview-fps caps
                   it). Its first JPEG comment is "t_mono_ns=<the frame's time on CLOCK_MONOTONIC>",
                   so the live view can show the images evenly spaced and in step with the events.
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


def with_time(jpeg, mono_ns):
    """The JPEG with the frame's time as its first comment (still a normal JPEG for every reader)."""
    note = b"t_mono_ns=%d" % mono_ns
    return jpeg[:2] + b"\xff\xfe" + (len(note) + 2).to_bytes(2, "big") + note + jpeg[2:]


def encode(img, fmt, quality):
    out = io.BytesIO()
    if fmt == "png":
        Image.fromarray(img).save(out, "PNG", compress_level=1)
    else:
        Image.fromarray(img).save(out, "JPEG", quality=quality)
    return out.getvalue()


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
        self.cam = Picamera2(int(pick.get("Num", 0)))
        frame_us = int(round(1e6 / a.fps))
        turn = libcamera.Transform(hflip=1, vflip=1) if a.rotate == 180 else libcamera.Transform()
        cfg = self.cam.create_video_configuration(
            main={"size": a.size, "format": "BGR888"},            # picamera2's "BGR888" = R, G, B in memory
            controls={"FrameDurationLimits": (frame_us, frame_us)}, buffer_count=6, transform=turn)
        self.cam.configure(cfg)
        self.cam.start()
        if a.exposure == "short":                     # prefer short exposures: less blur while walking
            try:
                self.cam.set_controls({"AeExposureMode": libcamera.controls.AeExposureModeEnum.Short})
            except Exception as e:
                self.notes.append("short-exposure mode not set: %s" % e)
        try:
            self.sensor = {k: (list(v) if isinstance(v, tuple) else v)
                           for k, v in dict(self.cam.camera_configuration().get("sensor") or {}).items()}
        except Exception:
            self.sensor = {}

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
    """A test pattern at the asked size and rate, for trying the recorder and dashboard without a camera."""
    model, sensor, notes = "fake test pattern", {}, []

    def __init__(self, a):
        self.fps, (w, h) = a.fps, a.size
        yy, xx = np.mgrid[0:h, 0:w]
        self.base = np.stack([xx * 255 // max(w - 1, 1), yy * 255 // max(h - 1, 1), np.full((h, w), 90)], -1).astype(np.uint8)
        self.n, self.t_next = 0, time.monotonic()

    def next_frame(self, want):
        self.t_next += 1.0 / self.fps
        time.sleep(max(0.0, self.t_next - time.monotonic()))
        self.n += 1
        md = {"SensorTimestamp": boot_ns(), "ExposureTime": 8000, "AnalogueGain": 1.0, "DigitalGain": 1.0, "Lux": 300.0}
        if not want(md):
            return md, None
        img = self.base.copy()
        h, w = img.shape[:2]
        s = max(8, h // 8)
        x = (self.n * 7) % max(w - s, 1)
        img[h // 2 - s // 2:h // 2 + s // 2, x:x + s] = 255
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
    p.add_argument("--exposure", choices=["short", "normal"], default="short")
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

    out = writer = None
    if recording:
        out = Path(a.out).expanduser()
        out.mkdir(parents=True, exist_ok=True)
        writer = Writer(out, a.format, a.quality)
        writer.start()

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
                    first, last, idx = first or mark, mark, idx + 1
                except queue.Full:
                    dropped += 1
            if st["prev"] and img is not None:
                st["last_prev"] = ts
                try:
                    small = encode(np.ascontiguousarray(img[::step, ::step]), "jpg", 70)
                    atomic_write(a.preview, with_time(small, ts - boot_minus_mono))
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
                            "gain": round(gain, 2) if gain else None, "t_wall_ms": int(time.time() * 1000)})
                if recording and shutil.disk_usage(out).free < a.min_free_gb * 1e9:
                    reason = "disk almost full (less than %.1f GB free)" % a.min_free_gb
                    break
    except Exception as e:                                # camera error mid-run: close the files properly
        reason = "camera error: %s" % e
        print("rgbget_pi: %s" % reason, file=sys.stderr, flush=True)
    finally:
        cam.close()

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
