import csv
import json
import os
import signal
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import imuget_pi as imuget


class FifoTests(unittest.TestCase):
    def test_full_flags_and_service_gaps_include_failed_batch(self):
        now = 10_000_000_000
        with patch.object(imuget.time, "monotonic", lambda: now / 1e9), patch.object(imuget.time, "monotonic_ns", lambda: now):
            bus = imuget.FakeBus()
            imu = imuget.Imu(bus, 3)
            imu.connect()
            imu.read()
            now += 350_000_000
            bus.taken[bus.gyro] = 33
            transfer = bus.transfer

            def fail_accel_data(addr, out=b"", n=0):
                if addr == imuget.ACCEL and out == b"\xa8":
                    raise OSError("fake failed burst")
                return transfer(addr, out, n)

            with patch.object(bus, "transfer", fail_accel_data):
                self.assertNotIn("accel", imu.read())
            self.assertEqual(imu.full, {"accel": 1, "gyro": 0})
            now += 350_000_000
            bus.taken[imuget.ACCEL] = 69
            self.assertEqual(len(imu.read()["gyro"]), 32)
            self.assertEqual(imu.full, {"accel": 1, "gyro": 1})
            self.assertEqual((imu.lost, imu.errors), (2, 1))
            now += imuget.SERVICE_GAP_BUDGET_NS
            imu.read()
            self.assertEqual(imu.max_service_gap, {"accel": 350_000_000, "gyro": 350_000_000})
            self.assertEqual(imu.long_service_gaps, {"accel": 2, "gyro": 2})

    def test_compass_stays_at_most_10_hz(self):
        now = 10_000_000_000
        mag_times = []
        with patch.object(imuget.time, "monotonic", lambda: now / 1e9), patch.object(imuget.time, "monotonic_ns", lambda: now):
            imu = imuget.Imu(imuget.FakeBus(gyro=0x69, chip=0xD3, agr=True), 3)
            imu.connect()
            for _ in range(40):
                mag_times.extend(row[0] for row in imu.read()["mag"])
                now += 25_000_000
        self.assertGreaterEqual(len(mag_times), 8)
        self.assertTrue(all(b - a >= 100_000_000 for a, b in zip(mag_times, mag_times[1:])))


class RecordingTests(unittest.TestCase):
    def record(self, directory, *options):
        output = directory / "imu"
        status_file = directory / "status.json"
        now = 10_000_000_000

        def sleep(seconds):
            nonlocal now
            now += round(seconds * 1e9)

        clock = SimpleNamespace(monotonic=lambda: now / 1e9, monotonic_ns=lambda: now,
                                time_ns=lambda: 1_800_000_000_000_000_000 + now, sleep=sleep)
        for sig in (signal.SIGTERM, signal.SIGINT):
            self.addCleanup(signal.signal, sig, signal.getsignal(sig))
        with patch.object(sys, "argv", ["imuget_pi", "--fake", "--out", str(output), "--status", str(status_file),
                                         "--min-free-gb", "0", *options]), patch.object(imuget, "time", clock):
            code = imuget.main()
        run = json.loads((output / "run.json").read_text())
        for name, count in run["samples"].items():
            filename = name + ".csv"
            if filename not in run["files"]:
                self.assertEqual(count, 0)
                continue
            with (output / filename).open(newline="") as f:
                header, *rows = csv.reader(f)
            self.assertEqual(header, ["mono_ns", "wall_ms", "x", "y", "z"])
            if name in run["writer_samples_uncertain_tail"]:
                rows = rows[:count]
            self.assertTrue(all(len(row) == 5 for row in rows))
            self.assertEqual(len(rows), count)
        return code, run, status_file

    def test_slow_writer_keeps_polling_and_only_publishes_terminal_status_on_drain(self):
        for send_signal, reason in ((True, "stopped"), (False, "time is up")):
            with self.subTest(reason=reason):
                self.check_stalled_writer_stop(send_signal, reason)

    def check_stalled_writer_stop(self, send_signal, reason):
        write_rows, read = imuget.write_rows, imuget.Imu.read
        write_json, join = imuget.write_json, threading.Thread.join
        waiting, release = threading.Event(), threading.Event()
        polls = 0
        acquired = {"accel": [], "gyro": [], "mag": []}
        statuses = []

        def slow_write(f, rows, offset):
            waiting.set()
            if not release.wait(2):
                raise OSError("fake write was never released")
            write_rows(f, rows, offset)

        def stop_during_write(imu):
            nonlocal polls
            polls += 1
            if polls == 2:
                self.assertTrue(waiting.wait(2))
            batch = read(imu)
            for name, rows in batch.items():
                acquired[name].extend(row[0] for row in rows)
            if send_signal and polls == 49:
                signal.raise_signal(signal.SIGTERM)
            return batch

        def finish_writer(thread):
            release.set()
            join(thread)

        def trace_json(path, value, **kwargs):
            if path.name == "status.json":
                statuses.append((value, (path.parent / "imu" / "run.json").exists()))
            write_json(path, value, **kwargs)

        with tempfile.TemporaryDirectory() as path, \
                patch.object(imuget, "write_rows", slow_write), patch.object(imuget.Imu, "read", stop_during_write), \
                patch.object(imuget, "write_json", trace_json), patch.object(threading.Thread, "join", finish_writer), \
                patch.object(imuget.shutil, "disk_usage", return_value=SimpleNamespace(free=0)):
            code, run, status_file = self.record(Path(path), "--seconds", "1.2", "--min-free-gb", "1")
            status = json.loads(status_file.read_text())
            self.assertEqual(status_file.stat().st_mtime_ns, status["observed_wall_ms"] * 1_000_000)
        self.assertEqual((code, run["stop_reason"], polls), (0, reason, 49))
        self.assertEqual(statuses, [(status, True)])
        self.assertEqual((status["state"], status["stop_reason"], status["queue_depth_batches"]), ("off", reason, 0))
        self.assertTrue(0 < run["queue_peak_batches"] <= imuget.WRITE_QUEUE_BATCHES)
        self.assertIn("disk almost full", run["disk_stop"])
        self.assertEqual(run["samples"], {name: sum(ts >= run["start_mono_ns"] for ts in times) for name, times in acquired.items()})
        self.assertEqual(sum(run["writer_samples_dropped"].values()), 0)
        self.assertEqual(run["times_the_sensors_memory_ran_full"], 0)
        self.assertEqual(run["service_gap_max_ms"], {"accel": 25, "gyro": 25})
        self.assertEqual(run["duration_s"], 1.2)

    def test_queue_full_reports_loss_and_drains_accepted_rows(self):
        write_rows = imuget.write_rows
        release = threading.Event()
        accepted = dict.fromkeys(("accel", "gyro", "mag"), 0)
        rejected = accepted.copy()

        class ObservedQueue(imuget.queue.Queue):
            def put_nowait(self, item):
                try:
                    super().put_nowait(item)
                except imuget.queue.Full:
                    for name, rows in item.items():
                        rejected[name] += len(rows)
                    release.set()
                    raise
                for name, rows in item.items():
                    accepted[name] += len(rows)

        def slow_write(f, rows, offset):
            if not release.wait(2):
                raise OSError("fake write was never released")
            write_rows(f, rows, offset)

        with tempfile.TemporaryDirectory() as path, patch.object(imuget, "write_rows", slow_write), \
                patch.object(imuget, "WRITE_QUEUE_BATCHES", 2), patch.object(imuget.queue, "Queue", ObservedQueue):
            code, run, status_file = self.record(Path(path), "--seconds", "1")
            status = json.loads(status_file.read_text())
        self.assertEqual(code, 1)
        self.assertEqual(run["stop_reason"], "writer error")
        self.assertIn("queue full", run["writer_errors"]["queue"])
        self.assertEqual(run["samples"], accepted)
        self.assertEqual(run["writer_samples_dropped"], rejected)
        self.assertGreater(run["writer_samples_dropped"]["accel"], 0)
        self.assertEqual((status["state"], status["dropped"]), ("error", sum(run["writer_samples_dropped"].values())))

    def test_failed_stream_preserves_other_streams_and_complete_rows(self):
        write_rows = imuget.write_rows
        accel_batches = 0

        def short_write(f, rows, offset):
            nonlocal accel_batches
            if Path(f.name).name == "accel.csv":
                accel_batches += 1
                if accel_batches == 2:
                    write = f.write
                    with patch.object(f, "write", lambda data: write(data[:4])):
                        return write_rows(f, rows, offset)
            write_rows(f, rows, offset)

        with tempfile.TemporaryDirectory() as path, patch.object(imuget, "write_rows", short_write):
            code, run, _ = self.record(Path(path), "--seconds", "1")
        self.assertEqual(code, 1)
        self.assertEqual(run["writer_errors"], {"accel": "short CSV write"})
        self.assertGreater(run["samples"]["accel"], 0)
        self.assertGreater(run["writer_samples_dropped"]["accel"], 0)
        self.assertGreater(run["samples"]["gyro"], run["samples"]["accel"])
        self.assertEqual(run["writer_samples_dropped"]["gyro"], 0)

    def test_short_header_is_removed_and_existing_csv_is_preserved(self):
        def short_header(path, mode, **kwargs):
            f = open(path, mode, **kwargs)
            if Path(path).name == "accel.csv":
                write = f.write
                f.write = lambda data: write(data[:4])
            return f

        with tempfile.TemporaryDirectory() as path, patch.object(imuget, "open", short_header, create=True):
            directory = Path(path)
            existing = directory / "imu" / "gyro.csv"
            existing.parent.mkdir()
            existing.write_bytes(b"existing data")
            code, run, _ = self.record(directory, "--seconds", ".2")
            self.assertFalse((existing.parent / "accel.csv").exists())
            self.assertEqual(existing.read_bytes(), b"existing data")
        self.assertEqual(code, 1)
        self.assertEqual(set(run["files"]), {"mag.csv"})
        self.assertEqual(run["writer_errors"]["accel"], "short CSV header write")
        self.assertIn("File exists", run["writer_errors"]["gyro"])

    def test_failed_csv_sync_preserves_readable_counts(self):
        sync = os.fsync
        with tempfile.TemporaryDirectory() as path:
            accel = Path(path) / "imu" / "accel.csv"

            def fail_accel_sync(fd):
                if os.path.samestat(os.fstat(fd), accel.stat()):
                    raise OSError("fake CSV sync error")
                sync(fd)

            with patch.object(imuget.os, "fsync", fail_accel_sync):
                code, run, status_file = self.record(Path(path), "--seconds", ".2")
            status = json.loads(status_file.read_text())
        self.assertEqual((code, run["stop_reason"], status["state"]), (1, "time is up", "error"))
        self.assertEqual(run["writer_errors"], {"accel fsync": "fake CSV sync error"})
        self.assertGreater(run["samples"]["accel"], 0)
        self.assertEqual(run["writer_samples_durability_unconfirmed"], {"accel": run["samples"]["accel"]})
        self.assertEqual(sum(run["writer_samples_dropped"].values()), 0)
        self.assertEqual((status["samples"], status["dropped"]), (run["samples"]["accel"], 0))

    def test_failed_batch_rollback_reports_uncertain_tail(self):
        write_rows = imuget.write_rows

        def damage_accel_tail(f, rows, offset):
            if Path(f.name).name != "accel.csv":
                return write_rows(f, rows, offset)
            write = f.write
            with patch.object(f, "write", lambda data: write(data[:4])), \
                    patch.object(f, "truncate", side_effect=OSError("fake truncate error")):
                write_rows(f, rows, offset)

        with tempfile.TemporaryDirectory() as path, patch.object(imuget, "write_rows", damage_accel_tail):
            code, run, _ = self.record(Path(path), "--seconds", ".2")
            tail = (Path(path) / "imu" / "accel.csv").read_bytes().splitlines()[-1]
            self.assertEqual(len(tail), 4)
        self.assertEqual(code, 1)
        self.assertEqual(run["samples"]["accel"], 0)
        self.assertIn("CSV rollback failed, tail uncertain: fake truncate error", run["writer_errors"]["accel"])
        self.assertGreater(run["writer_samples_uncertain_tail"]["accel"], 0)
        self.assertEqual(run["writer_samples_durability_unconfirmed"], {})


if __name__ == "__main__":
    unittest.main()
