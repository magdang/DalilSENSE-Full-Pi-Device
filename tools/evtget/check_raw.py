#!/usr/bin/env python3
"""check_raw.py - decode an evtget recording (EVT2.1 or EVT3) and check it.

    python3 check_raw.py ~/rec/test2                 # counts, ranges, rates
    python3 check_raw.py ~/rec/test2 --png view.png  # also an image of 50 ms of events

Reports: number of events (compare with run.json), how many fall inside 320x320,
polarity split, camera time span, and events/s. The decoders here are the
reference for the JSON converter. Needs numpy (and Pillow for --png).
"""
import argparse
import json
import pathlib
import sys

import numpy as np

W = H = 320
U64 = np.uint64


def read_raw(folder, run=None, explicit_format=None):
    data = (folder / "events.raw").read_bytes()
    run = run or {}
    fmt = None
    version = None
    offset = 0
    header_bytes = run.get("raw_header_bytes")
    if header_bytes != 0 and data.startswith(b"% "):
        while True:
            end = data.find(b"\n", offset)
            if end < 0 or not data.startswith(b"% ", offset):
                # The first EVT3 word can also be the two bytes b"% ".
                if not header_bytes and offset == 0 and not data.startswith((b"% date ", b"% evt ", b"% format ")):
                    break
                raise ValueError("incomplete RAW header (missing % end)")
            line = data[offset:end].rstrip(b"\r")
            offset = end + 1
            if line == b"% end":
                break
            if line.startswith(b"% format "):
                fmt = line[len(b"% format "):].split(b";", 1)[0].decode(errors="replace").strip()
            elif line.startswith(b"% evt "):
                version = line[len(b"% evt "):].strip()
    fmt = explicit_format or fmt or {b"2.0": "EVT2", b"2.1": "EVT21", b"3.0": "EVT3"}.get(version) or run.get("format")
    if not isinstance(fmt, str) or not fmt:
        raise ValueError("RAW format is unknown; use --format evt21 or --format evt3")
    return fmt.upper(), data[offset:]


def decode_evt21(payload):
    w = np.frombuffer(payload[: len(payload) // 8 * 8], "<u8")
    t = w >> U64(60)
    # time: TIME_HIGH [59:32] = t[33:6]; CD words add their 6-bit LSB [59:54]
    th_pos = np.flatnonzero(t == U64(8))
    th_val = ((w[th_pos] >> U64(32)) & U64(0x0FFFFFFF)).astype(np.int64) << 6
    cd_pos = np.flatnonzero((t == U64(0)) | (t == U64(1)))
    cd = w[cd_pos]
    k = np.searchsorted(th_pos, cd_pos, "right") - 1
    ts = np.full(len(cd), -1, dtype=np.int64)
    known = k >= 0
    ts[known] = th_val[k[known]] + ((cd[known] >> U64(54)) & U64(0x3F)).astype(np.int64)
    pol = (cd >> U64(60)).astype(np.int8)
    x0 = ((cd >> U64(43)) & U64(0x7FF)).astype(np.int32)
    y = ((cd >> U64(32)) & U64(0x7FF)).astype(np.int32)
    mask = (cd & U64(0xFFFFFFFF)).astype("<u4")
    bits = np.unpackbits(mask.view(np.uint8).reshape(-1, 4), axis=1, bitorder="little").astype(bool)
    r, c = np.nonzero(bits)
    return x0[r] + c, y[r], pol[r], ts[r]


def decode_evt3(payload):
    w = np.frombuffer(payload[: len(payload) // 2 * 2], "<u2").astype(np.int64)
    t = w >> 12
    pos = np.arange(len(w))

    def ffill(sel, vals):
        """Value of the last `sel` word at or before each position (-1 if none)."""
        p = np.flatnonzero(sel)
        if not p.size:
            return np.full(len(pos), -1, dtype=np.int64)
        k = np.searchsorted(p, pos, "right") - 1
        return np.where(k >= 0, vals[np.maximum(k, 0)], -1)

    y_at = ffill(t == 0x0, w[t == 0x0] & 0x7FF)
    # time = TIME_HIGH[11:0] << 12 | TIME_LOW[11:0]; TIME_HIGH wraps every 2^24 us (16.8 s)
    hp = np.flatnonzero(t == 0x8)
    hv = (w[hp] & 0xFFF)
    wraps = np.concatenate([[0], np.cumsum(np.diff(hv) < -2048)]) if len(hv) else hv
    high_un = (hv + wraps * 4096) << 12
    high_at = ffill(t == 0x8, high_un) if len(hp) else np.full(len(w), -1)
    low_at = ffill(t == 0x6, w[t == 0x6] & 0xFFF)
    t_at = np.where((high_at >= 0) & (low_at >= 0), high_at + low_at, -1)

    xs, ys, ps, ts = [], [], [], []
    # single events
    sx = np.flatnonzero(t == 0x2)
    xs.append(w[sx] & 0x7FF); ys.append(y_at[sx]); ps.append((w[sx] >> 11) & 1); ts.append(t_at[sx])
    # vectors: VECT_BASE_X sets x (and polarity); each VECT_12 / VECT_8 covers 12 / 8 pixels and moves x on
    bp = np.flatnonzero(t == 0x3)
    vp = np.flatnonzero((t == 0x4) | (t == 0x5))
    if len(vp) and len(bp):
        b_ord = np.searchsorted(bp, vp, "right") - 1
        keep = b_ord >= 0
        vp, b_ord = vp[keep], b_ord[keep]
        width = np.where(t[vp] == 0x4, 12, 8)
        excl = np.cumsum(width) - width
        start = np.r_[True, b_ord[1:] != b_ord[:-1]]
        gid = np.cumsum(start) - 1
        off = excl - excl[start][gid]
        x0 = (w[bp][b_ord] & 0x7FF) + off
        pol = (w[bp][b_ord] >> 11) & 1
        m = (w[vp] & 0xFFF).astype("<u2")
        bits = np.unpackbits(m.view(np.uint8).reshape(-1, 2), axis=1, bitorder="little")[:, :12].astype(bool)
        bits[width == 8, 8:] = False
        r, c = np.nonzero(bits)
        xs.append(x0[r] + c); ys.append(y_at[vp][r]); ps.append(pol[r]); ts.append(t_at[vp][r])
    cat = lambda a: np.concatenate(a) if a else np.zeros(0, np.int64)
    return cat(xs), cat(ys), cat(ps).astype(np.int8), cat(ts)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("folder", type=pathlib.Path)
    ap.add_argument("--format", type=str.lower, choices=("evt21", "evt3"), help="event format for a headerless file")
    ap.add_argument("--png", type=pathlib.Path, help="write an image of 50 ms of events from the middle")
    a = ap.parse_args()
    run = {}
    try:
        metadata = json.loads((a.folder / "run.json").read_text())
        if isinstance(metadata, dict):
            run = metadata
    except (OSError, ValueError):
        pass
    try:
        fmt, payload = read_raw(a.folder, run, a.format)
    except (OSError, ValueError) as err:
        sys.exit(f"error: {err}")
    decoder = {"EVT21": (decode_evt21, 8), "EVT3": (decode_evt3, 2)}.get(fmt)
    if not decoder:
        sys.exit("format %s not supported by this checker" % fmt)
    dec, word_size = decoder
    if len(payload) % word_size:
        print(f"warning: ignoring {len(payload) % word_size} trailing byte(s) of an incomplete {fmt} word", file=sys.stderr)
    x, y, p, t = dec(payload)
    inside = (x >= 0) & (x < W) & (y >= 0) & (y < H)
    tv = t[t >= 0]
    span = (tv.max() - tv.min()) / 1e6 if tv.size else 0
    print("format          %s" % fmt)
    print("events          %d  (run.json says %s)" % (len(x), run.get("events", "?")))
    print("inside 320x320  %.4f%%" % (100 * inside.mean() if len(x) else 0))
    print("ON / OFF        %d / %d" % (int((p == 1).sum()), int((p == 0).sum())))
    print("x range %d..%d   y range %d..%d" % (x.min(), x.max(), y.min(), y.max()) if len(x) else "no events")
    print("camera time     %.2f s of events  (%.2f M events/s)" % (span, len(x) / span / 1e6 if span else 0))
    print("bytes / event   %.2f" % (len(payload) / len(x) if len(x) else 0))
    if a.png and tv.size:
        from PIL import Image
        mid = np.median(tv)
        sel = inside & (t >= mid) & (t < mid + 50000)
        img = np.full((H, W), 128, np.uint8)
        img[y[sel & (p == 1)], x[sel & (p == 1)]] = 255
        img[y[sel & (p == 0)], x[sel & (p == 0)]] = 0
        Image.fromarray(img[::-1, ::-1]).resize((640, 640), Image.NEAREST).save(a.png)
        print("image           %s  (%d events in 50 ms)" % (a.png, int(sel.sum())))


if __name__ == "__main__":
    main()
