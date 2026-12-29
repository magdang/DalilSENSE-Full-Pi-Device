#!/usr/bin/env python3
"""Generate a moving event-camera target for local dashboard testing."""

import argparse
import csv
import json
import math
import shutil
import signal
import struct
import time
from contextlib import ExitStack
from pathlib import Path

SIZE = 320
FORMATS = {"evt3": ("EVT3", "3.0"), "evt21": ("EVT21", "2.1"), "evt2": ("EVT2", "2.0")}


def replace(path, data):
    path = Path(path)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_bytes(data)
    tmp.replace(path)


def events_at(t):
    """Opposite-polarity edges of a bright square moving back and forth."""
    x = round(140 + 98 * math.sin(t * 2))
    leading = int(math.cos(t * 2) >= 0)
    for y in range(124, 196):
        for dx in range(4):
            yield x + dx, y, 1 - leading
            yield x + 39 - dx, y, leading


def encode(fmt, events, us):
    if fmt == "evt3":
        words = [0x8000 | ((us >> 12) & 0xFFF), 0x6000 | (us & 0xFFF)]
        last_y = -1
        for x, y, on in events:
            if y != last_y:
                words.append(y)
                last_y = y
            words.append(0x2000 | (on << 11) | x)
        return struct.pack(f"<{len(words)}H", *words), us

    high, low = (us >> 6) & 0xFFFFFFF, us & 63
    if fmt == "evt21":
        words = [(8 << 60) | (high << 32)]
        words.extend((on << 60) | (low << 54) | (x << 43) | (y << 32) | 1 for x, y, on in events)
        return struct.pack(f"<{len(words)}Q", *words), us - low

    words = [(8 << 28) | high]
    words.extend((on << 28) | (low << 22) | (x << 11) | y for x, y, on in events)
    return struct.pack(f"<{len(words)}I", *words), us - low


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("-l", action="store_true", help="live view only")
    mode.add_argument("-o", type=Path, help="record to this directory")
    parser.add_argument("--set-format", choices=FORMATS, default="evt3")
    parser.add_argument("--view")
    parser.add_argument("--view-fps", type=int, default=30)
    parser.add_argument("--status")
    parser.add_argument("--roi", default="off")
    parser.add_argument("--roni", action="store_true")
    parser.add_argument("--erc", type=int, default=0)
    # Accepted for compatibility with the dashboard; synthetic pixels have no sensor biases.
    parser.add_argument("--ctrl", action="append")
    parser.add_argument("--min-free-gb", type=float, default=0)
    parser.add_argument("-d")
    parser.add_argument("-q", action="store_true")
    args = parser.parse_args()
    fmt, version = FORMATS[args.set_format]
    roi = None if args.roi == "off" else tuple(map(int, args.roi.split(",")))
    fps = max(1, args.view_fps)
    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    begin = time.monotonic_ns()
    seq = count = offset = 0
    last_status = last_offset = 0
    low_space = False
    with ExitStack() as files:
        if args.o:
            args.o.mkdir(parents=True, exist_ok=True)
            raw = files.enter_context((args.o / "events.raw").open("wb"))
            header = (f"% evt {version}\n% format {fmt};height=320;width=320\n"
                      "% geometry 320x320\n% sensor_name Synthetic\n% recorder evtget_sim\n% end\n").encode()
            offset = raw.write(header)
            index = csv.writer(files.enter_context((args.o / "frames.csv").open("w", newline="")))
            index.writerow(("seq", "mono_ns", "wall_ms", "offset", "length", "events",
                            "first_sensor_us", "last_sensor_us"))
        while running:
            mono = time.monotonic_ns()
            wall = time.time_ns() // 1_000_000
            us = (mono - begin) // 1000
            events = list(events_at(us / 1e6))
            if roi:
                left, top, width, height = roi
                events = [(x, y, on) for x, y, on in events
                          if (left <= x < left + width and top <= y < top + height) != args.roni]
            if args.erc:
                events = events[:args.erc // fps]
            if args.view:
                pixels = bytearray([128]) * (SIZE * SIZE)
                for x, y, on in events:
                    pixels[y * SIZE + x] = 255 if on else 0
                header = struct.pack("<4sHHQII8x", b"EVV1", SIZE, SIZE, mono, len(events), seq)
                replace(args.view, header + pixels)
            if args.o:
                data, stamp = encode(args.set_format, events, us)
                raw.write(data)
                index.writerow((seq, mono, wall, offset, len(data), len(events), stamp, stamp))
                offset += len(data)
            count += len(events)
            seq += 1
            if not last_status or mono - last_status >= 500_000_000:
                elapsed = (mono - last_status) / 1e9 if last_status else 0
                status = {"format": fmt, "simulated": True, "events": count, "events_per_s": len(events) * fps,
                          "mb_written": offset / 1e6, "mb_per_s": (offset - last_offset) / 1e6 / elapsed if elapsed else 0,
                          "dropped": 0, "queue_full": 0}
                if args.status:
                    replace(args.status, json.dumps(status).encode())
                last_status, last_offset = mono, offset
                if args.o and shutil.disk_usage(args.o).free < args.min_free_gb * 1e9:
                    low_space = True
                    break
            time.sleep(max(0, (mono - time.monotonic_ns()) / 1e9 + 1 / fps))
    if args.o:
        (args.o / "run.json").write_text(json.dumps(
            {"recorder": "evtget_sim", "simulated": True, "format": fmt, "events": count,
             "stop_reason": "low disk space" if low_space else "signal",
             "duration_s": (time.monotonic_ns() - begin) / 1e9}, indent=2))
    return 5 if low_space else 0


if __name__ == "__main__":
    raise SystemExit(main())
