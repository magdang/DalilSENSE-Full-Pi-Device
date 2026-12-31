"""Recorder regressions. Run with python3 -m unittest discover -s tools/rgbget."""
import csv
import errno
import json
import select
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image

import rgbget_pi as rgb


def rows(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


class RecorderTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.out = self.root / "record"
        self.status = self.root / "status.json"
        self.preview = self.root / "preview.jpg"
        self.args = ["--fake", "-o", str(self.out), "--min-free-gb", "0", "--fps", "30",
                     "--save-fps", "30", "--size", "63x73", "--format", "png", "--rotate", "180",
                     "--status", str(self.status), "--preview", str(self.preview), "--preview-width", "32",
                     "--detect", "fake", "--save-annotated"]

    def record(self, count=3, configure=None):
        next_frame = rgb.FakeCam.next_frame

        def capture(cam, want):
            if cam.n >= count:
                rgb.STOP.set()
                return None, None
            return next_frame(cam, want)

        for sig in (signal.SIGINT, signal.SIGTERM):
            self.addCleanup(signal.signal, sig, signal.getsignal(sig))
        self.addCleanup(rgb.STOP.clear)
        with patch.object(sys, "argv", ["rgbget_pi.py", *self.args]), patch.object(rgb.FakeCam, "next_frame", configure or capture):
            return rgb.main()

    def check_counts(self, code):
        run = json.loads((self.out / "run.json").read_text())
        status = json.loads(self.status.read_text())
        clean = rows(self.out / "frames.csv")
        self.assertEqual((run["exit_code"], status["exit_code"], status["mode"]), (code, code, "off"))
        self.assertEqual(run["frames_saved"], len(clean))
        self.assertEqual(status["saved"], len(clean))
        self.assertEqual(run["frames_queued_unsaved"], status["queued_unsaved"])
        self.assertEqual(run["writer_queue"], status["writer_queue"])
        self.assertEqual({p.name for p in self.out.glob("*.png")}, {r["file"] for r in clean})
        for mark, frame in zip((run["first_frame"], run["last_frame"]), (clean[0], clean[-1]) if clean else (None, None)):
            self.assertEqual(mark, {k: int(frame[k]) for k in ("idx", "mono_ns", "wall_ms")} if frame else None)
        return run

    def test_rotated_pairs_and_preview_use_only_current_frame(self):
        detect = rgb.FakeCam.detections
        with patch.object(rgb.FakeCam, "detections", lambda cam, md, a: detect(cam, md, a) if cam.n == 1
                          else [] if cam.n == 2 else None):
            self.assertEqual(self.record(), 0)
        self.check_counts(0)
        box, = rows(self.out / "detections.csv")
        annotated = rows(self.out / "annotated" / "frames.csv")
        self.assertEqual([r["detection_state"] for r in annotated], ["objects", "no_objects", "unavailable"])
        self.assertEqual(box["file"], annotated[0]["file"])
        x, y, w, h = (int(box[k]) for k in ("x", "y", "w", "h"))
        with Image.open(self.out / box["file"]) as clean, Image.open(self.out / "annotated" / box["file"]) as marked:
            white_y, white_x = np.where(np.all(np.asarray(clean) == 255, axis=2))
            self.assertEqual((x, y, w, h), (white_x.min(), white_y.min(), np.ptp(white_x) + 1, np.ptp(white_y) + 1))
            self.assertEqual(marked.getpixel((x, y)), (255, 238, 72))
        for row in annotated[1:]:
            name = row["file"]
            self.assertEqual((self.out / name).read_bytes(), (self.out / "annotated" / name).read_bytes())
        jpeg = self.preview.read_bytes()
        length = int.from_bytes(jpeg[4:6], "big")
        self.assertEqual(jpeg[6:4 + length], f't_mono_ns={annotated[-1]["mono_ns"]} det=[]'.encode())
        with Image.open(self.preview) as preview:
            self.assertEqual(preview.size, (32, 37))

    def test_annotation_index_failure_leaves_clean_output(self):
        append = rgb.append_csv

        def fail_annotated(file, entries):
            if Path(file.name).parent.name == "annotated" and file.tell():
                raise OSError(errno.ENOSPC, "annotation disk full")
            return append(file, entries)

        with patch.object(rgb, "append_csv", fail_annotated):
            self.assertEqual(self.record(), 0)
        run = self.check_counts(0)
        self.assertEqual(run["frames_saved"], 3)
        self.assertEqual(run["detection"]["objects_written"], 3)
        self.assertEqual(run["annotations"]["failed"], 3)
        self.assertEqual(run["annotations"]["saved"], 0)
        self.assertIn("annotation disk full", run["annotations"]["error"])
        self.assertEqual(list((self.out / "annotated").glob("*.png")), [])
        self.assertEqual(rows(self.out / "annotated" / "frames.csv"), [])

    def test_clean_index_failure_removes_unindexed_image_and_reports_disk_full(self):
        append = rgb.append_csv

        def fail_clean(file, entries):
            if Path(file.name) == self.out / "frames.csv" and file.tell() and entries[0][0] == 1:
                raise OSError(errno.EDQUOT, "index quota exhausted")
            return append(file, entries)

        with patch.object(rgb, "append_csv", fail_clean):
            self.assertEqual(self.record(), rgb.EXIT_LOW_DISK)
        run = self.check_counts(rgb.EXIT_LOW_DISK)
        self.assertEqual(run["frames_saved"], 1)
        self.assertGreaterEqual(run["frames_queued_unsaved"], 1)
        self.assertEqual(run["frames_captured"], sum(run[key] for key in
                         ("frames_saved", "frames_queued_unsaved", "frames_dropped_queue_full")))

    def test_capture_failure_drains_and_filters_metadata(self):
        next_frame = rgb.FakeCam.next_frame

        def capture(cam, want):
            if cam.n == 2:
                want({"SensorTimestamp": float("nan")})
            md, image = next_frame(cam, want)
            md.update(ExposureTime=float("inf"), AnalogueGain="1", Lux=float("nan"), ColourGains=(1, float("nan")))
            return md, image

        self.assertEqual(self.record(configure=capture), rgb.EXIT_ERROR)
        run = self.check_counts(rgb.EXIT_ERROR)
        self.assertEqual(run["frames_saved"], 2)
        self.assertEqual(run["camera_reported"], {"digital_gain": 1.0, "colour_temperature_k": 4500})
        self.assertIn("SensorTimestamp", run["stop_reason"])
        self.assertTrue(all(not r["exposure_us"] and not r["analogue_gain"] and not r["lux"]
                            for r in rows(self.out / "frames.csv")))

    def test_full_queue_drops_and_resumes_contiguous_numbering(self):
        release, writing, resumed = threading.Event(), threading.Event(), threading.Event()
        atomic_write = rgb.atomic_write
        capture_frame = rgb.FakeCam.next_frame
        capacity = 32
        burst = capacity + 3
        live_queue = None

        def slow_writer(path, data):
            writer = threading.current_thread()
            if isinstance(writer, rgb.Writer) and path.parent == self.out:
                if writer.saved == 0:
                    writing.set()
                    if not release.wait(4):
                        raise RuntimeError("test writer release timed out")
                else:
                    resumed.set()
            return atomic_write(path, data)

        def capture(cam, want):
            nonlocal live_queue
            if cam.n == 1:
                self.assertTrue(writing.wait(4))
            if cam.n == burst:
                live_queue = json.loads(self.status.read_text())["writer_queue"]
                release.set()
                self.assertTrue(resumed.wait(4))
            if cam.n == burst + 1:
                rgb.STOP.set()
                return None, None
            return capture_frame(cam, want)

        with patch.object(rgb, "atomic_write", slow_writer):
            self.assertEqual(self.record(configure=capture), rgb.EXIT_DROPPED)
        run = self.check_counts(rgb.EXIT_DROPPED)
        self.assertGreater(live_queue["current_write_ms"], 0)
        self.assertEqual(run["frames_dropped_queue_full"], 2)
        self.assertEqual(run["frames_saved"], burst - 1)
        self.assertEqual(run["frames_queued_unsaved"], 0)
        stats = run["writer_queue"]
        self.assertEqual((stats["capacity_frames"], stats["high_water_frames"]), (capacity, capacity))
        self.assertLess(stats["first_drop_mono_ns"], stats["last_drop_mono_ns"])
        self.assertGreater(stats["max_queue_wait_ms"], 0)
        self.assertGreaterEqual(stats["max_write_ms"], live_queue["current_write_ms"])
        self.assertIsNone(stats["current_write_ms"])
        for idx, row in enumerate(rows(self.out / "frames.csv")):
            self.assertEqual(row["idx"], str(idx))
            self.assertTrue(row["file"].startswith(f"rgb_capture_0_{idx}_"))

    def test_queue_capacity_accounts_for_padded_camera_buffer(self):
        cam = rgb.PiCam.__new__(rgb.PiCam)
        cam.cam = Mock()
        width, height = 4096, 2730
        stride = width * 3 + 64
        cam.cam.camera_configuration.return_value = {"main": {"size": (width, height), "stride": stride}}
        cam._picture = Mock()
        cam._start(SimpleNamespace(fps=4, rotate=0, size=(1014, 760)), Mock())
        self.out.mkdir()
        writer = rgb.Writer(self.out, "png", 90, False, False, frame_bytes=cam.frame_bytes)
        self.addCleanup(writer.close_files)
        self.assertEqual(writer.frame_bytes, stride * height)
        self.assertEqual(writer.q.maxsize, 2)  # Three packed frames fit, three padded frames do not.
        self.assertLessEqual(writer.q.maxsize * writer.frame_bytes, 96 * 1024**2)
        image = np.empty((height, stride), dtype=np.uint8)[:, :width * 3].reshape(height, width, 3)
        self.assertTrue(writer.submit(image, "first.png", [], None))
        self.assertTrue(writer.submit(image, "second.png", [], None))
        self.assertFalse(writer.submit(image, "third.png", [], None))
        self.assertIs(writer.q.get_nowait()[0], image)
        with self.assertRaisesRegex(ValueError, "queue budget"):
            rgb.Writer(self.out, "png", 90, False, False, frame_bytes=96 * 1024**2 + 1)

    def test_metadata_rename_failure_keeps_saved_count(self):
        replace = rgb.os.replace

        def fail_run(src, dst):
            if Path(dst) == self.out / "run.json":
                raise OSError(errno.ENOSPC, "summary disk full")
            return replace(src, dst)

        with patch.object(rgb.os, "replace", fail_run):
            self.assertEqual(self.record(), rgb.EXIT_LOW_DISK)
        self.assertEqual(json.loads(self.status.read_text())["saved"], 3)
        self.assertEqual(len(rows(self.out / "frames.csv")), 3)
        self.assertFalse(list(self.out.glob(".rgbget-*")))

    def test_signal_waits_for_blocked_writer_before_publishing_result(self):
        child = """
import signal
import sys
import threading
import rgbget_pi as rgb

stamp = rgb.boot_ns()
blocked = threading.Event()
closed = threading.Event()
atomic_write = rgb.atomic_write
join = rgb.Writer.join

def capture(cam, want):
    if cam.n == 1:
        assert blocked.wait(4)
    if cam.n == 35:
        signal.raise_signal(signal.SIGTERM)
        return None, None
    cam.n += 1
    md = {"SensorTimestamp": stamp + cam.n * 33_333_333}
    return md, cam.base.copy() if want(md) else None

def write(path, data):
    writer = threading.current_thread()
    if isinstance(writer, rgb.Writer) and writer.saved == 0:
        blocked.set()
        assert sys.stdin.buffer.read(1) == b"x"
    atomic_write(path, data)

def wait_for_writer(writer, timeout=None):
    assert closed.is_set() and blocked.wait(4)
    assert timeout is None and not writer.daemon
    print("waiting for writer", file=sys.stderr, flush=True)
    join(writer)

rgb.FakeCam.next_frame = capture
rgb.FakeCam.close = lambda cam: closed.set()
rgb.atomic_write = write
rgb.Writer.join = wait_for_writer
sys.exit(rgb.main())
"""
        with subprocess.Popen([sys.executable, "-c", child, *self.args], cwd=Path(rgb.__file__).parent,
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as proc:
            try:
                self.assertTrue(select.select([proc.stderr], [], [], 4)[0], "recorder did not reach shutdown")
                self.assertEqual(proc.stderr.readline(), b"waiting for writer\n")
                self.assertIsNone(proc.poll())
                self.assertFalse((self.out / "run.json").exists())
                self.assertNotEqual(json.loads(self.status.read_text())["mode"], "off")
                self.assertEqual(rows(self.out / "frames.csv"), [])
                _, error = proc.communicate(input=b"x", timeout=4)
                self.assertEqual(proc.returncode, rgb.EXIT_DROPPED, error.decode())
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.communicate(timeout=4)
        run = self.check_counts(rgb.EXIT_DROPPED)
        self.assertEqual((run["frames_captured"], run["frames_saved"], run["annotations"]["saved"]), (35, 33, 33))
        self.assertEqual((run["frames_dropped_queue_full"], run["frames_queued_unsaved"]), (2, 0))
        self.assertEqual([int(r["idx"]) for r in rows(self.out / "frames.csv")], list(range(33)))

    def test_queue_timeout_before_stop_does_not_hide_last_frame(self):
        self.out.mkdir()
        writer = rgb.Writer(self.out, "png", 90, False, False, frame_bytes=12)
        get = writer.q.get

        def empty_then_stop(block=True, timeout=None):
            if block:
                writer.submit(np.zeros((2, 2, 3), dtype=np.uint8), "last.png", [0, 1, 2, 3, *([None] * 4)], None)
                writer.draining.set()
                raise rgb.queue.Empty
            return get(block=block, timeout=timeout)

        with patch.object(writer.q, "get", empty_then_stop):
            writer.run()
        self.assertEqual((writer.error, writer.saved), ("", 1))
        self.assertEqual([r["file"] for r in rows(self.out / "frames.csv")], ["last.png"])

    def test_startup_rejects_nonempty_directory_without_overwriting_files(self):
        self.out.mkdir()
        existing = self.out / "frames.csv"
        existing.write_text("old recording")
        self.assertEqual(self.record(), rgb.EXIT_ERROR)
        self.assertEqual(existing.read_text(), "old recording")
        self.assertEqual(json.loads(self.status.read_text())["saved"], 0)

    def test_status_inside_empty_recording_directory(self):
        self.out.mkdir()
        self.status = self.out / "status.json"
        self.args += ["--status", str(self.status)]
        self.assertEqual(self.record(), 0)
        self.check_counts(0)

    def test_sigterm_and_cli_validation(self):
        command = [sys.executable, str(Path(rgb.__file__)), *self.args]
        for flag, value in (("--ev", "nan"), ("--preview-fps", "inf"), ("--save-fps", "1e-320")):
            rejected = subprocess.run(command + [flag, value], capture_output=True, timeout=4)
            self.assertEqual(rejected.returncode, 2, rejected.stderr.decode())
        with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as proc:
            try:
                deadline = time.monotonic() + 4
                status = {}
                while proc.poll() is None and time.monotonic() < deadline:
                    if self.status.exists():
                        status = json.loads(self.status.read_text())
                        if status["mode"] == "recording":
                            break
                    time.sleep(.01)
                self.assertEqual(status.get("mode"), "recording")
                self.assertGreaterEqual(status["saved"], 1)
                proc.send_signal(signal.SIGTERM)
                _, error = proc.communicate(timeout=4)
                self.assertEqual(proc.returncode, 0, error.decode())
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.communicate(timeout=4)
        self.assertGreaterEqual(self.check_counts(0)["frames_saved"], 1)


class OutputTest(unittest.TestCase):
    def test_atomic_write_never_opens_stale_temp_symlink(self):
        with tempfile.TemporaryDirectory() as folder:
            target = Path(folder) / "target"
            path = Path(folder) / "preview.jpg"
            stale = Path(f"{path}.tmp{rgb.os.getpid()}")
            target.write_bytes(b"untouched")
            stale.symlink_to(target)
            rgb.atomic_write(path, b"preview")
            self.assertEqual(target.read_bytes(), b"untouched")
            self.assertEqual(path.read_bytes(), b"preview")

    def test_short_index_write_rolls_back(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "frames.csv"
            with rgb.open_csv(path, ["file"]) as file:
                short = Mock(wraps=file)
                short.name = file.name
                short.write.side_effect = lambda data: file.write(data[:2])
                with self.assertRaisesRegex(OSError, "short write"):
                    rgb.append_csv(short, [["failed.png"]])
                rgb.append_csv(file, [["saved.png"]])
            self.assertEqual(rows(path), [{"file": "saved.png"}])


class PiMetadataTest(unittest.TestCase):
    def test_partial_camera_start_attempts_close_even_if_stop_fails(self):
        picamera = Mock()
        picamera.global_camera_info.return_value = [{"Num": 0, "Model": "imx500"}]
        camera = picamera.return_value
        camera.camera_configuration.return_value = {"main": {"size": (62, 72)}}
        camera.start.side_effect = RuntimeError("start failed")
        camera.stop.side_effect = RuntimeError("stop failed")
        modules = {"picamera2": SimpleNamespace(Picamera2=picamera), "libcamera": SimpleNamespace(Transform=Mock())}
        args = SimpleNamespace(camera="auto", detect="off", size=(63, 73), fps=30, rotate=0)
        with patch.dict(sys.modules, modules), self.assertRaisesRegex(RuntimeError, "start failed"):
            rgb.PiCam(args)
        camera.stop.assert_called_once_with()
        camera.close.assert_called_once_with()

    def test_inference_schema_clipping_and_rotation_with_stubbed_converter(self):
        cam = rgb.PiCam.__new__(rgb.PiCam)
        cam.imx, cam.cam = Mock(), Mock()
        cam.box_norm = cam.box_xy = True
        cam.size, cam.labels, cam.notes = (60, 40), ["person"], []
        cam.imx.get_input_size.return_value = (200, 100)
        valid = [np.array([[[20, 20, 180, 80], [20, 20, 180, 80], [0, 0, np.inf, 10]]]),
                 np.array([[.8, .99, .95]]), np.array([[0, .5, 0]])]
        cam.imx.get_outputs.side_effect = [None, valid[:2], valid]
        cam.imx.convert_inference_coords.return_value = (-2, 10, 12, 40)
        args = SimpleNamespace(detect_min=.5, detect_max=1, rotate=180)
        self.assertIsNone(cam.detections({}, args))
        self.assertIsNone(cam.detections({}, args))
        self.assertIn("result unavailable", cam.notes[0])
        found = cam.detections({"ScalerCrop": (0, 0, 60, 40)}, args)
        self.assertEqual(rgb.pixel_boxes(found, *cam.size), [("person", .8, 50, 0, 10, 30)])
        cam.imx.convert_inference_coords.assert_called_once_with(
            (.2, .1, .8, .9), {"ScalerCrop": (0, 0, 60, 40)}, cam.cam)

    def test_capture_releases_request_on_error(self):
        cam = rgb.PiCam.__new__(rgb.PiCam)
        cam.cam = Mock()
        request = cam.cam.capture_request.return_value
        request.make_array.side_effect = RuntimeError("frame failed")
        with self.assertRaisesRegex(RuntimeError, "frame failed"):
            cam.next_frame(lambda _: True)
        request.release.assert_called_once_with()


if __name__ == "__main__":
    unittest.main()
