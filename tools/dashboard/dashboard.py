#!/usr/bin/env python3
"""DalilSENSE Pi 5 dashboard: record the event camera and watch it live from a phone.

    python3 ~/tools/dashboard/dashboard.py          # then open http://<pi-address>:8080

What it does
  * Live view of the GenX320 (works also while recording): evtget writes all event data
    of the last ~66 ms to a RAM file; this server decodes it and sends small JPEGs
    (newest frame only, so a slow phone never builds up delay).
  * Start / Stop: runs evtget into ~/data/<group>/ ; group = time of the Start click.
    ~/data/<group>/run.json keeps both click times (wall clock ms + monotonic ns).
  * Status: recording time, events/s, MB/s, dropped buffers, power (under-voltage flags,
    input voltage when readable), temperature, disk space, Wi-Fi.
  * Recordings list with one-click download (one .tar per recording).

Only Python's standard library + numpy + Pillow. Settings can be changed with
environment variables (DALIL_PORT, DALIL_DATA, DALIL_EVTGET, DALIL_FORMAT, DALIL_ERC).
"""
import glob
import html
import http.server
import io
import json
import os
import re
import shutil
import signal
import socketserver
import subprocess
import sys
import tarfile
import threading
import time
from pathlib import Path

import numpy as np
from PIL import Image

HOME = Path.home()
HERE = Path(__file__).resolve().parent
PORT = int(os.environ.get("DALIL_PORT", "8080"))
DATA = Path(os.environ.get("DALIL_DATA", HOME / "data"))
EVTGET = os.environ.get("DALIL_EVTGET", str(HOME / "tools/evtget/evtget"))
SETUP = os.environ.get("DALIL_SETUP", str(HOME / "rpi-sensor-drivers/rp5_setup_v4l.sh"))
FORMAT = os.environ.get("DALIL_FORMAT", "evt3")          # camera format: evt3 (default) or evt21
ERC = int(os.environ.get("DALIL_ERC", "2000000"))        # rate cap, events/s (0 = off)
PREVIEW = os.environ.get("DALIL_PREVIEW", "/dev/shm/dalil_evt_preview.bin")
STATUS = os.environ.get("DALIL_STATUS", "/dev/shm/dalil_evt_status.json")
W = H = 320
ROTATE = int(os.environ.get("DALIL_ROTATE", "0"))      # live view rotation: 0, 90, 180 or 270 degrees
MIRROR = os.environ.get("DALIL_MIRROR", "0") == "1"     # mirror left-right
VIEW_FPS = 15

sys.path.insert(0, str(HERE.parent / "evtget"))
import check_raw  # noqa: E402  (EVT2.1 / EVT3 decoders)

DECODE = {"evt3": check_raw.decode_evt3, "evt21": check_raw.decode_evt21}[FORMAT]


def now_wall_ms():
    return int(time.time() * 1000)


# ---------------------------------------------------------------- recorder
class Recorder:
    """Owns the one evtget process: live-only when idle, recording when started."""

    def __init__(self):
        self.lock = threading.Lock()
        self.proc = None
        self.mode = "off"            # off | live | recording
        self.group = None
        self.started_mono = None
        self.error = ""

    def _spawn(self, args, log_path=None):
        cmd = [EVTGET, "--set-format", FORMAT, "--preview", PREVIEW, "--status", STATUS, "-q"]
        if ERC > 0:
            cmd += ["--erc", str(ERC)]
        cmd += args
        log = open(log_path, "ab") if log_path else subprocess.DEVNULL
        return subprocess.Popen(cmd, stdout=log, stderr=log if log_path else subprocess.DEVNULL)

    def _stop_proc(self, timeout):
        p = self.proc
        self.proc = None
        if p and p.poll() is None:
            p.send_signal(signal.SIGINT)                 # evtget closes its files cleanly
            try:
                p.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        return p.returncode if p else None

    def start_live(self):
        with self.lock:
            if self.mode == "recording":
                return
            self._stop_proc(5)
            try:
                os.remove(STATUS)
            except OSError:
                pass
            self.proc = self._spawn(["-l"])
            self.mode = "live"

    def start_recording(self):
        with self.lock:
            if self.mode == "recording":
                return self.group
            click_wall, click_mono = now_wall_ms(), time.monotonic_ns()
            self._stop_proc(5)
            group = time.strftime("g%Y%m%dT%H%M%S", time.localtime(click_wall / 1000))
            gdir = DATA / group
            gdir.mkdir(parents=True, exist_ok=True)
            run = {"group": group, "start_click_wall_ms": click_wall, "start_click_mono_ns": click_mono,
                   "camera_format": FORMAT, "erc_events_per_s": ERC, "recorder": "evtget"}
            (gdir / "run.json").write_text(json.dumps(run, indent=2))
            self.proc = self._spawn(["-o", str(gdir / "evt"), "--min-free-gb", "2"], gdir / "evtget.log")
            self.mode, self.group, self.started_mono, self.error = "recording", group, time.monotonic(), ""
            return group

    def stop_recording(self, reason="stop click"):
        with self.lock:
            if self.mode != "recording":
                return None
            click_wall, click_mono = now_wall_ms(), time.monotonic_ns()
            code = self._stop_proc(60)
            gdir = DATA / self.group
            try:
                run = json.loads((gdir / "run.json").read_text())
            except (OSError, ValueError):
                run = {}
            run.update({"stop_click_wall_ms": click_wall, "stop_click_mono_ns": click_mono,
                        "stop_reason": reason, "evtget_exit_code": code})
            (gdir / "run.json").write_text(json.dumps(run, indent=2))
            group = self.group
            self.mode, self.group, self.started_mono = "off", None, None
        self.start_live()
        return group

    def watch(self):
        """Restart the live view if evtget dies; close a recording that ended by itself."""
        while True:
            time.sleep(1)
            p = self.proc
            if p is None or p.poll() is None:
                continue
            if self.mode == "recording":
                self.error = "recording ended by itself (exit %s): see evtget.log" % p.returncode
                self.stop_recording(reason="evtget exited %s" % p.returncode)
            elif self.mode == "live":
                self.error = "live view stopped (exit %s); restarting" % p.returncode
                time.sleep(2)
                self.start_live()


REC = Recorder()


# ---------------------------------------------------------------- live view
class LiveView:
    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg = b""
        self.count = 0
        self.events_in_view = 0

    def run(self):
        last = None
        blank = self._encode(np.full((H, W), 128, np.uint8))
        with self.cond:
            self.jpeg, self.count = blank, 1
            self.cond.notify_all()
        while True:
            time.sleep(1.0 / VIEW_FPS)
            try:
                st = os.stat(PREVIEW)
            except OSError:
                continue
            key = (st.st_ino, st.st_mtime_ns)
            if key == last:
                continue
            last = key
            try:
                data = Path(PREVIEW).read_bytes()
                x, y, p, _ = DECODE(data)
            except Exception:                      # partial or odd chunk: skip it
                continue
            ok = (x >= 0) & (x < W) & (y >= 0) & (y < H)
            x, y, p = x[ok], y[ok], p[ok]
            img = np.full((H, W), 128, np.uint8)
            img[y[p == 1], x[p == 1]] = 255
            img[y[p == 0], x[p == 0]] = 0
            jpg = self._encode(img)
            with self.cond:
                self.jpeg, self.count, self.events_in_view = jpg, self.count + 1, int(ok.sum())
                self.cond.notify_all()

    @staticmethod
    def _encode(img):
        img = np.rot90(img, -(ROTATE // 90) % 4)
        if MIRROR:
            img = img[:, ::-1]
        img = np.ascontiguousarray(img)
        out = io.BytesIO()
        Image.fromarray(img).save(out, "JPEG", quality=70)
        return out.getvalue()


VIEW = LiveView()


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
    du = shutil.disk_usage(DATA if DATA.exists() else HOME)
    ssid = ""
    for line in read_cmd(["nmcli", "-t", "-f", "active,ssid", "dev", "wifi"]).splitlines():
        if line.startswith("yes:"):
            ssid = line[4:]
    ips = read_cmd(["hostname", "-I"]).split()
    return {"temp_c": temp, "disk_free_gb": round(du.free / 1e9, 1), "wifi": ssid, "ip": ips[0] if ips else ""}


def evt_status():
    try:
        return json.loads(Path(STATUS).read_text())
    except (OSError, ValueError):
        return {}


def recordings():
    out = []
    if not DATA.exists():
        return out
    for g in sorted(DATA.glob("g*"), reverse=True):
        if not g.is_dir():
            continue
        size = sum(f.stat().st_size for f in g.rglob("*") if f.is_file())
        info = {"group": g.name, "size_mb": round(size / 1e6, 1)}
        try:
            r = json.loads((g / "evt" / "run.json").read_text())
            info.update(duration_s=r.get("duration_s"), events=r.get("events"),
                        dropped=(r.get("buffers_dropped_by_driver", 0) or 0) + (r.get("buffers_dropped_queue_full", 0) or 0),
                        stop_reason=r.get("stop_reason"))
        except (OSError, ValueError):
            pass
        out.append(info)
    return out


# ---------------------------------------------------------------- web
PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>DalilSENSE Pi</title>
<style>
body{font-family:-apple-system,system-ui,sans-serif;margin:0;background:#111;color:#eee}
header{display:flex;flex-wrap:wrap;gap:6px;align-items:center;padding:10px 12px;background:#1c1c1e;position:sticky;top:0}
h1{font-size:17px;margin:0 8px 0 0}
.pill{font-size:12px;padding:3px 9px;border-radius:12px;background:#333;white-space:nowrap}
.rec{background:#b3261e}.ok{background:#1e6b3a}.warn{background:#8a5a00}
main{max-width:720px;margin:0 auto;padding:12px}
#view{width:100%;max-width:640px;aspect-ratio:1;image-rendering:pixelated;background:#555;border-radius:10px;display:block;margin:0 auto}
button{font-size:20px;padding:14px;border:0;border-radius:12px;width:100%;margin:12px 0;color:#fff;background:#1e6b3a}
button.stop{background:#b3261e}
#stats{font-size:14px;color:#bbb;text-align:center;min-height:20px}
table{width:100%;border-collapse:collapse;font-size:13px;margin-top:8px}
td,th{padding:6px 4px;border-bottom:1px solid #333;text-align:left}
a{color:#7ab7ff}.err{color:#ff8a80;font-size:13px}
</style></head><body>
<header><h1>DalilSENSE Pi</h1>
<span id="state" class="pill">...</span><span id="power" class="pill">power ...</span>
<span id="temp" class="pill">...</span><span id="wifi" class="pill">...</span><span id="disk" class="pill">...</span></header>
<main>
<img id="view" src="/stream/event" alt="event camera live view">
<div id="stats"></div>
<button id="btn" onclick="toggle()">Start recording</button>
<div id="err" class="err"></div>
<h3>Recordings</h3><table id="recs"><tr><th>recording</th><th>length</th><th>size</th><th>dropped</th><th></th></tr></table>
</main>
<script>
let recording=false;
async function toggle(){document.getElementById('btn').disabled=true;
 await fetch(recording?'/api/stop':'/api/start',{method:'POST'});document.getElementById('btn').disabled=false;poll();loadRecs();}
function fmtS(s){if(s==null)return'';s=Math.round(s);return Math.floor(s/60)+':'+String(s%60).padStart(2,'0');}
async function poll(){try{const s=await (await fetch('/api/status')).json();recording=s.mode==='recording';
 const st=document.getElementById('state');st.textContent=recording?('REC '+fmtS(s.elapsed_s)):(s.mode==='live'?'live, not recording':'camera off');st.className='pill '+(recording?'rec':'ok');
 const b=document.getElementById('btn');b.textContent=recording?'Stop recording':'Start recording';b.className=recording?'stop':'';
 const p=s.power;const pe=document.getElementById('power');
 pe.textContent=p.readable?('power '+(p.input_volts?p.input_volts.toFixed(2)+' V ':'')+(p.flags.length?p.flags.join(', '):'ok')):'power: unknown';
 pe.className='pill '+(!p.readable?'warn':(p.flags.some(f=>f.includes('now'))?'rec':(p.flags.length?'warn':'ok')));
 document.getElementById('temp').textContent=s.sys.temp_c!=null?s.sys.temp_c.toFixed(0)+' °C':'';
 document.getElementById('wifi').textContent=(s.sys.wifi||'wifi?')+' '+s.sys.ip;
 document.getElementById('disk').textContent=s.sys.disk_free_gb+' GB free';
 const e=s.evt;document.getElementById('stats').textContent=e.events_per_s!=null?
  ((e.events_per_s/1e6).toFixed(2)+' M events/s · '+(recording?(e.mb_per_s.toFixed(1)+' MB/s · '+e.mb_written.toFixed(0)+' MB · dropped '+(e.dropped+e.queue_full)):e.format)):'waiting for the camera...';
 document.getElementById('err').textContent=s.error||'';}catch(x){document.getElementById('state').textContent='no connection';}}
async function loadRecs(){const r=await (await fetch('/api/recordings')).json();const t=document.getElementById('recs');
 t.innerHTML='<tr><th>recording</th><th>length</th><th>size</th><th>dropped</th><th></th></tr>'+r.map(x=>
 '<tr><td>'+x.group+'</td><td>'+fmtS(x.duration_s)+'</td><td>'+x.size_mb+' MB</td><td>'+(x.dropped??'')+'</td><td><a href="/download/'+x.group+'.tar">download</a></td></tr>').join('');}
setInterval(poll,1000);setInterval(loadRecs,10000);poll();loadRecs();
</script></body></html>"""


class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json"):
        if isinstance(body, (dict, list)):
            body = json.dumps(body).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            return self._send(200, PAGE, "text/html; charset=utf-8")
        if self.path == "/api/status":
            el = time.monotonic() - REC.started_mono if REC.started_mono else None
            return self._send(200, {"mode": REC.mode, "group": REC.group, "elapsed_s": el, "error": REC.error,
                                    "evt": evt_status(), "power": power_status(), "sys": system_status(),
                                    "events_in_view": VIEW.events_in_view})
        if self.path == "/api/recordings":
            return self._send(200, recordings())
        if self.path == "/stream/event":
            return self._stream()
        m = re.fullmatch(r"/download/(g[0-9T]+)\.tar", self.path)
        if m:
            return self._download(m.group(1))
        return self._send(404, {"error": "not found"})

    def do_POST(self):
        if self.path == "/api/start":
            return self._send(200, {"group": REC.start_recording()})
        if self.path == "/api/stop":
            return self._send(200, {"group": REC.stop_recording()})
        return self._send(404, {"error": "not found"})

    def _stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        seen = 0
        try:
            while True:
                with VIEW.cond:                       # wait for a newer frame; never queue old ones
                    VIEW.cond.wait_for(lambda: VIEW.count != seen, timeout=2.0)
                    jpg, seen = VIEW.jpeg, VIEW.count
                self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg))
                self.wfile.write(jpg + b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass
        self.close_connection = True

    def _download(self, group):
        gdir = DATA / group
        if not gdir.is_dir() or (REC.mode == "recording" and REC.group == group):
            return self._send(409 if gdir.is_dir() else 404, {"error": "recording in progress" if gdir.is_dir() else "no such recording"})
        self.send_response(200)
        self.send_header("Content-Type", "application/x-tar")
        self.send_header("Content-Disposition", 'attachment; filename="%s.tar"' % html.escape(group))
        self.send_header("Connection", "close")
        self.end_headers()
        try:
            with tarfile.open(fileobj=self.wfile, mode="w|") as tar:
                tar.add(str(gdir), arcname=group)
        except (BrokenPipeError, ConnectionResetError):
            pass
        self.close_connection = True


class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    DATA.mkdir(parents=True, exist_ok=True)
    if os.path.exists(SETUP):
        subprocess.run([SETUP], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
    threading.Thread(target=VIEW.run, daemon=True).start()
    threading.Thread(target=REC.watch, daemon=True).start()
    REC.start_live()

    def shutdown(*_):
        REC.stop_recording(reason="dashboard stopped")
        REC._stop_proc(5)
        os._exit(0)

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    print("DalilSENSE dashboard on port %d (data in %s, camera format %s)" % (PORT, DATA, FORMAT), flush=True)
    Server(("0.0.0.0", PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
