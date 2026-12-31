#!/usr/bin/env python3
"""imuget_pi: record and preview the IMU (Adafruit 9-DOF 1714: LSM303 + L3GD20 or L3G4200D) behind the thermal cameras' mux.

    ./imuget_pi.py --probe                    # which mux socket has the IMU?
    ./imuget_pi.py -o ~/rec/imu1 -s 60        # record 60 s from socket 3
    ./imuget_pi.py -l                         # no files, only the status

Writes accel.csv (m/s2), gyro.csv (degrees/s), mag.csv (microtesla): mono_ns, wall_ms, x, y, z. The axes are the ones
printed on the board, not turned. mono_ns is the kernel clock of the other recorders.

A thermal image keeps the bus busy for about 40 ms, so samples are not read one by one: the accelerometer and the gyroscope
collect up to 32 samples themselves (0.3 s) and these are fetched on a 25 ms service cadence. Their times are worked out from
the sensor's own steady rate and are right to about one sample (10 ms). The bus is shared with mlxget_pi by its lock
(flock on /dev/i2c-1 around "select the mux socket + transfer").

Recording queues up to 256 service batches for the file writer. Stop drains the queue and syncs the CSVs, so a stalled
filesystem can delay finalization. The manifest counts complete CSV rows and reports dropped rows, uncertain
tails, and unconfirmed durability separately.
Service gaps are measured between successful FIFO status reads for each chip, including empty FIFOs.

Exit code: 0 clean, 1 recording I/O or queue failure, 2 wrong options, 4 no IMU.
Only Python's standard library.
"""
import argparse
import ctypes
import fcntl
import json
import math
import os
import queue
import shutil
import signal
import sys
import threading
import time
from pathlib import Path

DEVICE, MUX = "/dev/i2c-1", 0x70
ACCEL, MAG = 0x19, 0x1E
GYROS = (0x6B, 0x6A, 0x69, 0x68)                                           # boards differ in the gyroscope and its address
GYRO_IDS = {0xD7: "L3GD20H", 0xD4: "L3GD20", 0xD3: "L3G4200D / I3G4250D"}  # the same registers and scale at 500 deg/s
G = 9.80665
MOUNTED = "in the head: X down, Y to the wearer's left, Z forward; upright and still, X reads about -9.8"
ACCEL_SETUP = ((0x20, 0x57), (0x23, 0x18), (0x24, 0x40), (0x2E, 0x00), (0x2E, 0x80))     # 100 Hz; +-4 g, 12 bit; FIFO: empty, then stream
GYRO_SETUP = ((0x20, 0x3F), (0x23, 0x10), (0x24, 0x40), (0x2E, 0x00), (0x2E, 0x40))      # 95/100 Hz; 500 deg/s; FIFO the same way
MAG_SETUP = ((0x00, 0x14), (0x01, 0x20), (0x02, 0x00))                                   # 30 Hz; +-1.3 gauss; continuous
MAG_AGR_SETUP = ((0x60, 0x88), (0x61, 0x02), (0x62, 0x10))                               # LSM303AGR, the newer compass: 50 Hz; continuous
POLL_S, MAG_POLL_S = .025, .100
SERVICE_GAP_BUDGET_NS = 100_000_000  # Less than a third of the shortest FIFO fill time.
WRITE_QUEUE_BATCHES = 256


class NoImu(Exception):
    pass


class Msg(ctypes.Structure):
    _fields_ = [("addr", ctypes.c_uint16), ("flags", ctypes.c_uint16), ("len", ctypes.c_uint16), ("buf", ctypes.POINTER(ctypes.c_uint8))]


class Transfer(ctypes.Structure):
    _fields_ = [("msgs", ctypes.POINTER(Msg)), ("nmsgs", ctypes.c_uint32)]


class Bus:
    """Transfers on the Pi's I2C bus."""

    def __init__(self):
        try:
            self.fd = os.open(DEVICE, os.O_RDWR)
        except PermissionError:
            raise NoImu("no permission to use %s (is this user in the group i2c?)" % DEVICE)
        except OSError:
            raise NoImu("I2C is off on this Pi: there is no " + DEVICE)

    def lock(self, on):
        fcntl.flock(self.fd, fcntl.LOCK_EX if on else fcntl.LOCK_UN)

    def transfer(self, addr, out=b"", n=0):
        """Write `out`, then read `n` bytes without letting go of the bus. OSError if the chip does not answer."""
        w, r = (ctypes.c_uint8 * len(out))(*out), (ctypes.c_uint8 * n)()
        msgs = ([Msg(addr, 0, len(out), w)] if out else []) + ([Msg(addr, 1, n, r)] if n else [])
        fcntl.ioctl(self.fd, 0x0707, Transfer((Msg * len(msgs))(*msgs), len(msgs)))      # I2C_RDWR
        return bytes(r)


class FakeBus:
    """The same with a made-up IMU, upright and swaying a little (--fake, for tests). `gone`: a time span without it."""

    def __init__(self, port=3, gone=(), gyro=0x6B, chip=0xD7, agr=False):
        self.gyro, self.chip, self.agr = gyro, chip, agr
        self.port, self.gone, self.t0, self.mux = port, gone, time.monotonic(), 0
        self.taken, self.regs = {ACCEL: 0, gyro: 0}, {}

    def lock(self, on):
        pass

    def transfer(self, addr, out=b"", n=0):
        t = time.monotonic() - self.t0
        if addr == MUX:
            self.mux = out[0] if out else self.mux
            return bytes(n)
        if addr not in (ACCEL, self.gyro, MAG) or not self.mux >> self.port & 1 or (self.gone and self.gone[0] <= t < self.gone[1]):
            raise OSError(121, "Remote I/O error")
        if len(out) == 2:
            self.regs[addr, out[0]] = out[1]
            if out[0] == 0x2E:
                self.taken[addr] = int(t * 100)
            return b""
        reg = out[0] & 0x7F if out else -1
        if addr == self.gyro and reg == 0x0F:
            return bytes([self.chip])
        if addr == MAG and self.agr:
            return {0x4F: b"\x40", 0x68: b"".join(v.to_bytes(2, "little", signed=True) for v in (267, -133, 67))}.get(reg, bytes(n))
        if addr == MAG:
            return {0x0A: b"H43", 0x03: b"".join(v.to_bytes(2, "big", signed=True) for v in (440, 98, -220))}.get(reg, bytes(n))
        if reg == 0x2F:
            made = int(t * 100) - self.taken[addr]
            if made > 32:
                self.taken[addr] += made - 32
            return bytes([0x40 | 31 if made >= 32 else (made or 0x20)])
        if reg == 0x28:
            self.taken[addr] += 1
            s = math.sin(self.taken[addr] / 50)
            v = (int(-G / G / .002) << 4, int(20 * s) << 4, 10 << 4) if addr == ACCEL else (int(60 * s), -114, 0)
            return b"".join(x.to_bytes(2, "little", signed=True) for x in v)
        return bytes(n)


class Clock:
    """Times for samples that a sensor took at its own steady rate and handed over in batches. The newest sample of a batch
    was taken at most one period before the batch was read; within that, the sensor's rhythm decides."""

    def __init__(self, hz):
        self.nominal = self.period = 1e9 / hz
        self.last = self.first = None
        self.n = 0

    def times(self, n, now):
        """Kernel times (ns) of the `n` samples read at `now`, oldest first."""
        before = self.last if self.last is not None else now - (n + .5) * self.period
        t = min(max(before + n * self.period, now - self.period), now)
        step = (t - before) / n
        if self.last is None or step > 1.5 * self.nominal:                 # the first batch, or samples were lost before it
            step, self.first, self.n = self.period, None, 0
        self.last = t
        if self.first is None:
            self.first = now
        else:
            self.n += n
            if now - self.first > 5e9:                                     # the sensor's real rate: up to some % off the data sheet
                self.period = min(max((now - self.first) / self.n, .85 * self.nominal), 1.15 * self.nominal)
        return [int(t - (n - 1 - k) * step) for k in range(n)]


class Imu:
    def __init__(self, bus, port):
        self.bus, self.port = bus, port
        self.gyro, self.agr = GYROS[0], False
        self.gyro_name, self.lost, self.errors = "", 0, 0
        self.next_mag = 0
        self.full = {"accel": 0, "gyro": 0}
        self.last_service = {}
        self.max_service_gap = dict.fromkeys(self.full, 0)
        self.long_service_gaps = dict.fromkeys(self.full, 0)

    def _at(self, port, work):
        """`work` with the mux on `port`, while no other program uses the bus."""
        self.bus.lock(True)
        try:
            self.bus.transfer(MUX, bytes([1 << port]))
            return work()
        finally:
            self.bus.lock(False)

    def _gyro(self):
        """(address, ID) of the gyroscope on the open socket, (None, None) without one."""
        seen = (None, None)
        for addr in GYROS:
            try:
                chip = self.bus.transfer(addr, b"\x0f", 1)[0]
            except OSError:
                continue
            if chip in GYRO_IDS:
                return addr, chip
            seen = addr, chip
        return seen

    def sockets(self):
        """The mux sockets with an IMU: {socket: (gyroscope address, gyroscope ID)}. Its accelerometer is what counts."""
        found = {}
        try:
            self._at(self.port, lambda: None)
        except OSError:
            raise NoImu("the mux does not answer (address 0x%02X on %s): check its cable and power" % (MUX, DEVICE))
        for p in range(8):
            try:
                found[p] = self._at(p, lambda: (self.bus.transfer(ACCEL, b"\x20", 1), self._gyro())[1])
            except OSError:
                pass
        return found

    def connect(self):
        def setup():
            self.gyro, chip = self._gyro()
            if chip is None:
                raise OSError("its gyroscope does not answer")
            if chip not in GYRO_IDS:
                raise NoImu("the IMU's gyroscope is a model this program does not know (address 0x%02X, ID 0x%02X)" % (self.gyro, chip))
            self.agr = self.bus.transfer(MAG, b"\x0a", 3) != b"H43" and self.bus.transfer(MAG, b"\x4f", 1) == b"\x40"
            for addr, regs in ((ACCEL, ACCEL_SETUP), (self.gyro, GYRO_SETUP), (MAG, MAG_AGR_SETUP if self.agr else MAG_SETUP)):
                for reg in regs:
                    self.bus.transfer(addr, bytes(reg))
            return chip
        self.gyro_name = GYRO_IDS[self._at(self.port, setup)]
        self.clocks = {ACCEL: Clock(100), self.gyro: Clock(95 if self.gyro_name == "L3GD20" else 100)}

    def _fifo(self, name, addr):
        """All samples waiting in one chip: (raw samples, time of reading)."""
        def work():
            src = self.bus.transfer(addr, b"\x2f", 1)[0]
            n = 0 if src & 0x20 else 32 if src & 0x40 else src & 0x1F
            now = time.monotonic_ns()                                      # before the samples are fetched: they existed by now
            if src & 0x40:
                self.full[name] += 1
                self.lost += 1
            if name in self.last_service:
                gap = now - self.last_service[name]
                self.max_service_gap[name] = max(self.max_service_gap[name], gap)
                self.long_service_gaps[name] += gap > SERVICE_GAP_BUDGET_NS
            self.last_service[name] = now
            return [self.bus.transfer(addr, b"\xa8", 6) for _ in range(n)], now
        raw, now = self._at(self.port, work)
        return [[int.from_bytes(r[i:i + 2], "little", signed=True) for i in (0, 2, 4)] for r in raw], now

    def read(self):
        """New samples: {"accel" / "gyro" / "mag": [(mono_ns, x, y, z)]}."""
        out, failed = {}, None
        for name, addr, scale in (("accel", ACCEL, lambda v: (v >> 4) * .002 * G), ("gyro", self.gyro, lambda v: v * .0175)):
            try:
                raw, now = self._fifo(name, addr)
            except OSError as e:                                           # keep what the other chip gave
                failed, self.errors = e, self.errors + 1
                continue
            ts = self.clocks[addr].times(len(raw), now) if raw else []
            out[name] = [(t, *(scale(v) for v in xyz)) for t, xyz in zip(ts, raw)]
        if len(out) < 2 and not any(out.values()):
            raise failed
        out["mag"] = []
        if time.monotonic() >= self.next_mag:
            try:
                d = self._at(self.port, lambda: self.bus.transfer(MAG, b"\xe8" if self.agr else b"\x03", 6))
            except OSError:
                self.errors += 1
                return out
            finally:
                self.next_mag = time.monotonic() + MAG_POLL_S
            if self.agr:
                out["mag"] = [(time.monotonic_ns(), *(int.from_bytes(d[i:i + 2], "little", signed=True) * .15 for i in (0, 2, 4)))]
                return out
            x, z, y = (int.from_bytes(d[i:i + 2], "big", signed=True) for i in (0, 2, 4))      # this chip's order is X Z Y
            if -4096 not in (x, y, z):                                     # -4096: too strong for the range
                out["mag"] = [(time.monotonic_ns(), x / 11, y / 11, z / 9.8)]
        return out


def write_json(path, value, indent=None, sync=False, observed_wall_ms=None):
    tmp = str(path) + ".tmp"
    with open(tmp, "w") as f:
        json.dump(value, f, indent=indent)
        if sync:
            f.flush()
            os.fsync(f.fileno())
    if observed_wall_ms is not None:
        observed_ns = observed_wall_ms * 1_000_000
        os.utime(tmp, ns=(observed_ns, observed_ns))
    os.replace(tmp, path)


class CsvRollbackError(OSError):
    pass


def write_rows(file, rows, offset):
    data = "".join("%d,%d,%.4f,%.4f,%.4f\r\n" % (ts, (ts + offset) // 1_000_000, x, y, z)
                   for ts, x, y, z in rows).encode("ascii")
    end = file.tell()
    try:
        if file.write(data) != len(data):
            raise OSError("short CSV write")
    except OSError as e:
        # Keep complete batches readable even if a write stopped mid-row.
        try:
            file.truncate(end)
        except OSError as rollback:
            raise CsvRollbackError("%s; CSV rollback failed, tail uncertain: %s" % (e, rollback)) from rollback
        raise


def main():
    p = argparse.ArgumentParser(description="Record or preview the Adafruit 9-DOF IMU behind the mux on " + DEVICE)
    p.add_argument("-o", "--out", type=Path, help="folder for the recording")
    p.add_argument("-l", "--live", action="store_true", help="no files, only the status")
    p.add_argument("-s", "--seconds", type=float, default=0, help="stop after this time")
    p.add_argument("--port", type=int, default=3, choices=range(8), help="mux socket of the IMU (default 3)")
    p.add_argument("--status", type=Path, help="status file, replaced about 5 times a second")
    p.add_argument("--min-free-gb", type=float, default=2.0, help="stop recording below this much free disk")
    p.add_argument("--probe", action="store_true", help="say which mux socket has the IMU")
    p.add_argument("--fake", action="store_true", help="a made-up IMU on socket 3 (tests)")
    p.add_argument("--fake-new", action="store_true", help=argparse.SUPPRESS)
    p.add_argument("--fake-gone", type=float, nargs=2, default=(), help=argparse.SUPPRESS)
    a = p.parse_args()
    if not (a.out or a.live or a.probe):
        p.error("say -o FOLDER, -l or --probe")
    stop = False

    def request_stop(*_):
        nonlocal stop
        stop = True

    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, request_stop)

    mode, files, n, mb = "recording" if a.out else "live", {}, {"accel": 0, "gyro": 0, "mag": 0}, 0.0

    def status(state, observed_wall_ms=None, **more):
        if a.status:
            if observed_wall_ms is None:
                observed_wall_ms = time.time_ns() // 1_000_000
            try:
                write_json(a.status, dict({"mode": mode, "state": state, "port": a.port, "saved": len(files), "mb_written": round(mb, 2),
                                           "dropped": 0, "observed_wall_ms": observed_wall_ms}, **more),
                           observed_wall_ms=observed_wall_ms)
            except OSError:
                pass

    try:
        imu = Imu(FakeBus(gone=a.fake_gone, **(dict(gyro=0x69, chip=0xD3, agr=True) if a.fake_new else {})) if a.fake else Bus(), a.port)
        found = imu.sockets()
        if a.probe:
            for port, (addr, chip) in found.items():
                print("IMU on mux socket %d, gyroscope %s" % (port, "missing" if addr is None else "%s (address 0x%02X, ID 0x%02X)" % (
                    GYRO_IDS.get(chip, "of an unknown model"), addr, chip)))
            if not found:
                print("no IMU on any mux socket")
            return 0 if found else 4
        if a.port not in found:
            raise NoImu("no IMU on mux port %d%s" % (a.port, " (found one on port %s: set it under Show settings)" % ", ".join(map(str, found))
                                                     if found else ": check its cable"))
        try:
            imu.connect()
        except OSError as e:
            raise NoImu("the IMU on mux port %d answers only in part (%s): check its cable" % (a.port, e))
    except NoImu as e:
        print("error: %s" % e, file=sys.stderr, flush=True)
        status("no imu", error=str(e))
        return 4

    start, start_wall = time.monotonic_ns(), time.time_ns()
    offset = start_wall - start                                            # one offset for the whole run: the files' two clocks stay in step
    pending = queue.Queue(maxsize=WRITE_QUEUE_BATCHES)
    capture_done = threading.Event()
    # Replace one snapshot independently of the FIFO of CSV batches.
    telemetry = None
    queue_peak = 0
    written = dict.fromkeys(n, 0)
    writer_errors = {}
    durability_unconfirmed = {}
    uncertain_tail = {}
    disk_stop = None

    def write_recording():
        nonlocal mb, disk_stop
        try:
            a.out.mkdir(parents=True, exist_ok=True)
            header = b"mono_ns,wall_ms,x,y,z\r\n"
            for name in n:
                path = a.out / (name + ".csv")
                f = None
                try:
                    f = open(path, "xb", buffering=0)
                    if f.write(header) != len(header):
                        raise OSError("short CSV header write")
                except OSError as e:
                    writer_errors[name] = str(e)
                    if f is not None:
                        try:
                            try:
                                f.close()
                            finally:
                                path.unlink()
                        except OSError as cleanup:
                            writer_errors[name + " header cleanup"] = str(cleanup)
                else:
                    files[name] = f
            checked = time.monotonic()
            published = None
            while not (capture_done.is_set() and pending.empty()):
                try:
                    batch = pending.get(timeout=POLL_S)
                except queue.Empty:
                    batch = {}
                for name, rows in batch.items():
                    if rows and name in files and name not in writer_errors:
                        try:
                            write_rows(files[name], rows, offset)
                            written[name] += len(rows)
                        except CsvRollbackError as e:
                            uncertain_tail[name] = len(rows)
                            writer_errors[name] = str(e)
                        except Exception as e:
                            writer_errors[name] = str(e) or type(e).__name__
                now = time.monotonic()
                if now - checked >= 1 and not disk_stop and "disk check" not in writer_errors:
                    checked = now
                    try:
                        mb = sum(f.tell() for f in files.values()) / 1e6
                        if shutil.disk_usage(a.out).free < a.min_free_gb * 1e9:
                            disk_stop = "disk almost full (less than %.1f GB free)" % a.min_free_gb
                    except OSError as e:
                        writer_errors["disk check"] = str(e)
                update = telemetry
                if update and update is not published and not (stop or capture_done.is_set() or writer_errors or disk_stop):
                    status(**update)
                    published = update
        except Exception as e:
            writer_errors["writer"] = str(e) or type(e).__name__
        finally:
            for name, f in files.items():
                try:
                    os.fsync(f.fileno())
                except OSError as e:
                    durability_unconfirmed[name] = written[name]
                    writer_errors[name + " fsync"] = str(e)
                try:
                    f.close()
                except OSError as e:
                    writer_errors[name + " close"] = str(e)

    print("imuget_pi: IMU on mux socket %d (gyroscope %s), %s" % (a.port, imu.gyro_name, a.out or "live only"), flush=True)
    if a.out:
        writer = threading.Thread(target=write_recording)
        writer.start()

    latest, breaks, bad_since, connected, reason = {}, 0, None, True, None
    shown = rate_at = seen = time.monotonic()
    rate_n, rate = 0, None
    try:
        while not (stop or writer_errors or disk_stop):
            t = time.monotonic()
            new = {}
            try:
                if not connected:
                    imu.connect()
                    connected, seen = True, t
                    print("imuget_pi: the IMU is back", flush=True)
                new = imu.read()
                if new.get("accel"):
                    bad_since, seen = None, t
                elif t - seen > 1:                                         # answers but measures nothing: it lost power for a moment
                    raise OSError("no new samples")
            except (OSError, NoImu) as e:
                bad_since = bad_since or t
                if connected and t - bad_since > 1:                        # a single error is nothing; a second of them is a loose cable
                    connected, breaks = False, breaks + 1
                    print("warn: the IMU does not answer (%s): trying again" % e, file=sys.stderr, flush=True)
            for name, rows in new.items():
                if a.out:
                    new[name] = rows = [r for r in rows if r[0] >= start]   # nothing from before the start
                n[name] += len(rows)
                if rows:
                    latest[name] = [round(v, 2) for v in rows[-1][1:]]
            now = time.monotonic()
            if now - rate_at >= 2:
                rate, rate_n, rate_at = (n["accel"] - rate_n) / (now - rate_at), n["accel"], now
            update = None
            if a.status and now - shown >= .2:
                shown = now
                update = dict(state="ok" if connected and not bad_since else "no imu", hz=None if rate is None else round(rate, 1),
                              observed_wall_ms=time.time_ns() // 1_000_000, samples=n["accel"], overruns=imu.lost,
                              read_errors=imu.errors, **({} if bad_since else latest))
            if a.out and any(new.values()):
                try:
                    pending.put_nowait(new)
                except queue.Full:
                    queue_peak = pending.maxsize
                    writer_errors["queue"] = "recording writer queue full (%d batches)" % WRITE_QUEUE_BATCHES
                    break
            if stop or writer_errors or disk_stop:
                break
            if a.seconds and time.monotonic_ns() - start >= a.seconds * 1e9:
                reason = "time is up"
                break
            if a.out:
                # The writer can remove batches between enqueue and this occupancy sample.
                depth = pending.qsize()
                queue_peak = max(queue_peak, depth)
                if update:
                    telemetry = dict(update, queue_depth_batches=depth, queue_peak_batches=queue_peak)
            elif update:
                status(**update)
            time.sleep(max(0.0, POLL_S - (time.monotonic() - t)))
    finally:
        seconds = (time.monotonic_ns() - start) / 1e9
        if a.out:
            if reason is None and not stop:
                reason = "writer error" if writer_errors else disk_stop
            reason = reason or "stopped"
            capture_done.set()
            writer.join()

    if a.out:
        dropped = {name: n[name] - written[name] - uncertain_tail.get(name, 0) for name in n}
        streams = {"accel": "m/s2, +-4 g, 100 Hz", "gyro": "degrees/s, +-500, about 100 Hz", "mag": "microtesla, about 10 Hz, not calibrated"}
        run = {
            "recorder": "imuget_pi", "sensor": "Adafruit 9-DOF 1714: %s + %s" % ("LSM303AGR" if imu.agr else "LSM303DLHC", imu.gyro_name), "mux_port": a.port,
            "files": {name + ".csv": streams[name] for name in files},
            "axes": "as printed on the board; " + MOUNTED,
            "start_mono_ns": start, "start_wall_ms": start_wall // 1_000_000, "duration_s": round(seconds, 3), "samples": written,
            "read_errors": imu.errors, "connection_breaks": breaks, "times_the_sensors_memory_ran_full": imu.lost,
            "times_the_sensors_memory_ran_full_by_channel": imu.full,
            "service_gap_budget_ms": SERVICE_GAP_BUDGET_NS / 1e6,
            "service_gap_max_ms": {name: round(ns / 1e6, 3) for name, ns in imu.max_service_gap.items()},
            "service_gaps_over_budget": imu.long_service_gaps,
            "writer_samples_dropped": dropped, "writer_errors": writer_errors, "stop_reason": reason, "disk_stop": disk_stop,
            "writer_samples_uncertain_tail": uncertain_tail, "writer_samples_durability_unconfirmed": durability_unconfirmed,
            "queue_peak_batches": queue_peak,
        }
        try:
            write_json(a.out / "run.json", run, indent=2, sync=True)
            dir_fd = os.open(a.out, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(dir_fd)
            finally:
                os.close(dir_fd)
        except OSError as e:
            writer_errors["manifest"] = str(e)
        error = ", ".join("%s: %s" % item for item in writer_errors.items())
        status("error" if error else "off", error=error, stop_reason=reason, dropped=sum(dropped.values()),
               samples=written["accel"], overruns=imu.lost, read_errors=imu.errors,
               queue_depth_batches=pending.qsize(), queue_peak_batches=queue_peak)
        if error:
            print("error: %s. Dropped rows %s, uncertain tail rows %s, durability unconfirmed %s" %
                  (error, dropped, uncertain_tail, durability_unconfirmed), file=sys.stderr, flush=True)
            return 1
        print("imuget_pi: %d accelerometer, %d gyroscope, %d compass samples, %s" % (written["accel"], written["gyro"], written["mag"], reason), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
