#!/usr/bin/env python3
"""Quick live view of the Prophesee GenX320 event camera on a Raspberry Pi 5.

No OpenEB needed: it reads the camera's raw frames with v4l2-ctl, decodes the
events (EVT2.1 or EVT2.0, detected automatically) and shows them in a browser.

Run on the Pi (driver loaded with `sudo dtoverlay genx320`):
    python3 evt_live.py            # then open http://<pi-address>:8000
    python3 evt_live.py /dev/video0 8000
    python3 evt_live.py /dev/video0 8000 EVT2.1   # skip format detection (used at boot)

While evtget is recording, the camera is busy; show its preview file instead:
    evtget -o DIR --preview /dev/shm/evtget_latest.bin
    python3 evt_live.py /dev/shm/evtget_latest.bin 8000 EVT2.1

Picture: grey = no change, white = got brighter (ON), black = got darker (OFF),
over the last ~50 ms. Wave a hand in front of the lens.
"""
import http.server
import io
import os
import socketserver
import subprocess
import sys
import threading
import time

import numpy as np
from PIL import Image

DEV = sys.argv[1] if len(sys.argv) > 1 else "/dev/video0"
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8000
FORCE_FMT = sys.argv[3] if len(sys.argv) > 3 else None
FRAME = 4096 * 391          # fixed MIPI frame size the driver delivers
W = H = 320                 # GenX320 resolution
SCALE = 2                   # browser image is 640x640
FLIP = True                 # the kit mounts the sensor rotated 180 degrees
REFRESH_S = 0.05            # 20 pictures per second

lock = threading.Lock()
acc = np.zeros((H, W), np.int32)        # +1 per ON event, -1 per OFF event
stats = {"fmt": "detecting", "frames": 0, "events": 0, "jpeg": b"", "note": ""}

U64 = np.uint64


def end21(w):
    """Index of the first EVT2.1 end-of-frame word (0xEXXXX019XXXXXXXX), or len."""
    m = ((w >> U64(60)) == U64(0xE)) & (((w >> U64(32)) & U64(0xFFF)) == U64(0x019))
    i = np.flatnonzero(m)
    return int(i[0]) if i.size else len(w)


def end20(w):
    """Index of the first EVT2.0 end-of-frame word (0xEXXXXX19), or len."""
    m = ((w >> np.uint32(28)) == 0xE) & ((w & np.uint32(0xFF)) == 0x19)
    i = np.flatnonzero(m)
    return int(i[0]) if i.size else len(w)


def dec21(buf):
    w = np.frombuffer(buf, "<u8")
    w = w[: end21(w)]
    t = w >> U64(60)
    ev = w[(t == U64(0)) | (t == U64(1))]
    ev = ev[(ev & U64(0xFFFFFFFF)) != U64(0)]          # vector with at least one pixel
    if not ev.size:
        return None
    pol = (ev >> U64(60)).astype(np.int8)               # 1 = ON, 0 = OFF
    x0 = ((ev >> U64(43)) & U64(0x7FF)).astype(np.int32)
    y = ((ev >> U64(32)) & U64(0x7FF)).astype(np.int32)
    mask = ev & U64(0xFFFFFFFF)
    bits = ((mask[:, None] >> np.arange(32, dtype=np.uint64)) & U64(1)).astype(bool)
    r, c = np.nonzero(bits)
    return x0[r] + c, y[r], pol[r]


def dec20(buf):
    w = np.frombuffer(buf, "<u4")
    w = w[: end20(w)]
    w = w[w != 0]
    t = w >> np.uint32(28)
    ev = w[(t == 0) | (t == 1)]
    if not ev.size:
        return None
    pol = (ev >> np.uint32(28)).astype(np.int8)
    x = ((ev >> np.uint32(11)) & np.uint32(0x7FF)).astype(np.int32)
    y = (ev & np.uint32(0x7FF)).astype(np.int32)
    return x, y, pol


DECODERS = {"EVT2.1": dec21, "EVT2.0": dec20}


def in_range(d):
    if d is None:
        return 0.0, 0
    x, y, _ = d
    ok = (x < W) & (y < H)
    return float(ok.mean()), int(ok.sum())


def detect(frames):
    """Pick the format whose decoded events land inside 320x320 most often."""
    best, best_score = None, (-1.0, -1)
    for name, fn in DECODERS.items():
        frac = cnt = 0
        for f in frames:
            fr, n = in_range(fn(f))
            frac += fr
            cnt += n
        score = (frac / len(frames), cnt)
        print("  %s: %.0f%% of decoded events inside 320x320 (%d events)"
              % (name, 100 * score[0], cnt), flush=True)
        if score > best_score:
            best, best_score = name, score
    return best


def file_reader():
    """Follow evtget's --preview file: it is replaced (renamed) about every 100 ms."""
    fmt = FORCE_FMT if FORCE_FMT in DECODERS else "EVT2.1"
    stats["fmt"] = fmt + " (preview file)"
    dec = DECODERS[fmt]
    print("Following %s as %s. Open http://<pi-address>:%d" % (DEV, fmt, PORT), flush=True)
    last = None
    while True:
        time.sleep(0.02)
        try:
            st = os.stat(DEV)
        except FileNotFoundError:
            continue
        if last == (st.st_ino, st.st_mtime_ns):
            continue
        last = (st.st_ino, st.st_mtime_ns)
        with open(DEV, "rb") as f:
            data = f.read()
        ws = 8 if fmt == "EVT2.1" else 4
        d = dec(data[: len(data) // ws * ws])
        stats["frames"] += 1
        if d is None:
            continue
        x, y, pol = d
        ok = (x < W) & (y < H)
        x, y, pol = x[ok], y[ok], pol[ok]
        with lock:
            np.add.at(acc, (y, x), pol.astype(np.int32) * 2 - 1)
        stats["events"] += int(x.size)


def reader():
    if os.path.isfile(DEV):          # evtget's preview file, not a camera device
        return file_reader()
    cmd = ["v4l2-ctl", "-d", DEV, "--stream-mmap", "--stream-to=-"]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
    buf = bytearray(FRAME)
    mv = memoryview(buf)

    def read_frame():
        n = 0
        while n < FRAME:
            r = p.stdout.readinto(mv[n:])
            if not r:
                raise SystemExit("v4l2-ctl stopped: is the driver loaded (sudo dtoverlay genx320)?")
            n += r
        return bytes(buf)

    if FORCE_FMT in DECODERS:
        fmt = FORCE_FMT
    else:
        print("Reading %s; wave a hand in front of the camera while it detects the format..." % DEV,
              flush=True)
        sample = [read_frame() for _ in range(40)]
        print("first bytes of a frame:", sample[-1][:32].hex(), flush=True)
        fmt = detect(sample)
    stats["fmt"] = fmt
    print("Using %s. Open http://<pi-address>:%d" % (fmt, PORT), flush=True)
    dec = DECODERS[fmt]
    while True:
        d = dec(read_frame())
        stats["frames"] += 1
        if d is None:
            continue
        x, y, pol = d
        ok = (x < W) & (y < H)
        x, y, pol = x[ok], y[ok], pol[ok]
        with lock:
            np.add.at(acc, (y, x), pol.astype(np.int32) * 2 - 1)
        stats["events"] += int(x.size)


def renderer():
    global acc
    last_t, last_ev, rate = time.time(), 0, 0.0
    while True:
        time.sleep(REFRESH_S)
        with lock:
            a, acc = acc, np.zeros((H, W), np.int32)
        img = np.full((H, W), 128, np.uint8)
        img[a > 0] = 255
        img[a < 0] = 0
        if FLIP:
            img = img[::-1, ::-1]
        im = Image.fromarray(img).resize((W * SCALE, H * SCALE), Image.NEAREST)
        out = io.BytesIO()
        im.save(out, "JPEG", quality=85)
        now = time.time()
        if now - last_t >= 1.0:
            rate = (stats["events"] - last_ev) / (now - last_t)
            last_t, last_ev = now, stats["events"]
            stats["note"] = "%s | %.0f events/s | %d frames read" % (stats["fmt"], rate, stats["frames"])
        stats["jpeg"] = out.getvalue()


PAGE = b"""<!doctype html><html><head><title>GenX320 live</title>
<style>body{background:#222;color:#ddd;font-family:sans-serif;text-align:center}
img{image-rendering:pixelated;border:1px solid #555;margin-top:1em}</style></head>
<body><h2>Prophesee GenX320 &mdash; live events</h2>
<img src="/stream" width="640" height="640">
<p id="s"></p><p>grey = no change &middot; white = brighter (ON) &middot; black = darker (OFF)</p>
<script>setInterval(()=>fetch('/stats').then(r=>r.text()).then(t=>s.textContent=t),1000)</script>
</body></html>"""


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path == "/stats":
            body = stats["note"].encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/plain")
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path != "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(PAGE)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
        self.end_headers()
        try:
            while True:
                jpg = stats["jpeg"]
                if jpg:
                    self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg))
                    self.wfile.write(jpg + b"\r\n")
                time.sleep(REFRESH_S)
        except (BrokenPipeError, ConnectionResetError):
            pass


class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def reader_or_exit():
    # If the camera can't be read (busy, not loaded), stop the whole program so
    # the service restarts it, instead of serving a frozen grey page.
    try:
        reader()
    except BaseException as e:
        print("camera reader stopped: %s" % e, flush=True)
    os._exit(1)


if __name__ == "__main__":
    threading.Thread(target=reader_or_exit, daemon=True).start()
    threading.Thread(target=renderer, daemon=True).start()
    print("Web page on port %d (Ctrl+C to stop)" % PORT, flush=True)
    Server(("0.0.0.0", PORT), Handler).serve_forever()
