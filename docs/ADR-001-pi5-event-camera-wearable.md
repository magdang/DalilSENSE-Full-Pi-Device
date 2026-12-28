# ADR-001: Event-camera wearable on Raspberry Pi 5

**Status:** Proposed
**Date:** 2026-12-10
**Deciders:** Marco Savi Casagrande (implementation), Eduardo Feo-Flushing (sign-off on data format and scope)
**Project:** DalilSENSE (IMPACTLab): wearable sensing for real-time situational awareness for blind and low-vision people, built on low-resolution thermal and event-based sensing.

---

## Context

### What exists

The first wearable ("Ershad") runs on a **Jetson Nano** (JetPack 4, kernel 4.9). It records 5 thermal cameras (MLX90640), an RGB camera (IMX219) and an IMU through a FastAPI dashboard. Each sensor is a small capture program ("*get" tool) that the dashboard starts:

| Repo | What it is | Hardware path |
|---|---|---|
| `wearable` | Dashboard (FastAPI), session supervisor, `sync.py`, Bluetooth phone-group listener `ble_sync.py`, `check_run.py`, `pull-runs.sh`, deploy/boot files | Python |
| `mlxget` | Thermal capture → `data_capture_<port>_<idx>_<ms>.json` (768 temperatures) or color TIFF, live MJPEG | C++, Linux I2C (`/dev/i2c-*`) |
| `rgbget` | RGB capture → `rgb_capture_<sensor>_<idx>_<ms>.jpg`, live MJPEG | C++, OpenCV + **NVIDIA `nvarguscamerasrc`** |
| `imuget` | IMU (LSM303 + L3G4200D) → text log, optional mux channel | C++, Linux I2C |
| `zedget` | ZED depth camera | C++, **ZED SDK (needs NVIDIA GPU)** |

### What is new

A **Prophesee GenX320** event camera (320×320) has to be added. No driver for it exists on the Jetson Nano's old kernel. On a **Raspberry Pi 5** it now works (verified 2026-11-24):

- The Pi runs Raspberry Pi OS (Trixie) with **kernel 6.12.75** added next to the default 6.18, because Prophesee's driver only supports kernels up to 6.12.
- Prophesee's open driver (`rpi-sensor-drivers`, built with dkms) detects the camera at I2C `0x3c` on CAM/DISP 1. A capture produced **~248 frames/s**, each a fixed **1,601,536-byte** buffer (4096 × 391), carrying events in **EVT2.1** (decoded by hand and in software; 100% of events inside 320×320).
- A Python live view (`event-camera/evt_live.py`) decodes and shows the events in a browser. At boot the capture path needs Prophesee's `rp5_setup_v4l.sh` (otherwise `csi2_ch0 node link is not enabled`).

### Requirements (from the meeting with the professor)

1. **Wearable first:** a device that can be worn, runs from a **power bank**, and records event data **reliably**.
2. **Pair RGB and events by timestamp:** every RGB image must be matched to the event data around it.
3. **Raw data, not images:** keep the events themselves (x, y, polarity, time), not rendered pictures.
4. **Same shape as the team's existing data (Rawan, Jana):** their thermal data is one JSON file per frame (`data_capture_<port>_<idx>_<ms>.json`); event data should be usable the same way. JSON is acceptable.
5. **Scope of this device:** event camera + RGB only. **No IMU and no Bluetooth phone-group listener** on the Pi 5. The device is reached over the phone hotspot or Wi-Fi, and a recording's time reference is the **click**: Start/Stop pressed on the device's page.
6. **Deadline:** working by the end of Friday (one full day), code prepared the evening before.

### Forces

- **Data rate.** The camera delivers ~400 MB/s of *buffers* (248 × 1.6 MB), but most of each buffer is padding after an end-of-frame marker. The real event payload is small when the scene is calm and large when there's a lot of motion. In a hand-wave test it was ~2,100 events per frame, about 0.5 M events/s. The design must survive peaks without losing data silently.
- **JSON is expensive for events.** At ~20 bytes per event in JSON, 1 M events/s is ~20 MB/s of text, plus the CPU to write it. That's too much for an SD card and a Pi on battery. Raw EVT2.1 measured ~8 bytes per event on our data; EVT3 should be about half (ADR-002).
- **Power bank.** A Pi 5 wants 5 V / 5 A. Most power banks give 5 V / 3 A, which works but limits USB current, and voltage dips cause throttling or resets.
- **Clock.** The Jetson's clock was wrong after every boot until it reached the internet. The Pi 5 has an on-board real-time clock (it needs a small backup battery).
- **One-day scope.** Every component must be small, testable alone, and have a fallback.

---

## Decision

**Build a Raspberry Pi 5 wearable with:**

1. **A new capture program `evtget` in C.** It reads the camera through V4L2 with memory-mapped buffers, keeps only the valid bytes of each buffer (up to the end-of-frame marker), and writes:
   - `events.raw`: the EVT2.1 stream with a Metavision-compatible text header, so Prophesee/OpenEB tools can read it later;
   - `frames.csv`: one line per camera buffer, with its sequence number, kernel timestamp (CLOCK_MONOTONIC, ns), wall-clock ms, byte offset/length in `events.raw`, and the sensor's own time at that point;
   - `run.json`: settings, the Start/Stop click times, clock offsets, dropped-buffer count, power/throttling state.
   It stops cleanly if free disk space drops below a limit. It has the same command-line shape as the other tools (`-o` output dir, `-s` seconds, `-w` preview port, `-l` live only, `-H` headless), so the dashboard can start it like any sensor.
2. **RGB on the Pi through `picamera2`** (a new small `rgbget` back end, Python). It keeps the existing file names (`rgb_capture_<sensor>_<idx>_<ms>.jpg`), so `sync.py` and `check_run.py` keep working. Each image's time comes from the camera's own **sensor timestamp**, on the same kernel clock as the event buffers.
3. **JSON (for sharing) and HDF5 (for training) are produced after the recording, not during it.** A converter (`evt_windows.py`) cuts the event stream into one window per RGB image. For each window it writes `evt_capture_<idx>_<ms>.json`, shaped like the thermal JSON, with the events as columns (`t_us`, `x`, `y`, `p`) and the matching RGB file name. It runs as the dashboard's post-run step on the Pi, or on the Mac for long runs.
4. **Reuse the `wearable` dashboard unchanged where possible**, adding an "Event camera" sensor next to RGB. Thermal, IMU and ZED are not used on this build, and the Bluetooth listener (`ble_sync.py`) isn't installed.
5. **Time reference = the click.** Pressing **Start** starts both recorders with one group id and records the click itself in `run.json`: wall-clock ms (from the Pi's clock, kept right by the internet over hotspot/Wi-Fi and by the Pi 5's real-time clock) and the kernel monotonic time. Every RGB image and event is then also given as time **since the click** (`t_rel_ms`), and pressing **Stop** records the stop click the same way.

No kernel driver needs to be written: Prophesee's driver already works on the Pi 5. What's missing is the **capture program**, which is ordinary user-space code.

---

## Options considered

### Event capture

#### Option A: Custom C capture `evtget` (V4L2 memory-mapped buffers) ✅ chosen

| Dimension | Assessment |
|---|---|
| Complexity | Medium: ~400 lines of C, same style as the other *get tools |
| Cost | None |
| Throughput / reliability | High: no copies of the padding, a writer thread with a large ring buffer, detects dropped buffers from V4L2 sequence numbers |
| Timestamps | Kernel timestamp per buffer, on the same clock as RGB |
| Team familiarity | High: matches `mlxget`/`rgbget`/`imuget` |

**Pros:** lowest CPU use; exact per-buffer host timestamps; raw data is lossless and readable by Prophesee tools; small, auditable code.
**Cons:** the decoder lives in our code (already written in Python for the live view); bias and event-rate settings go through `v4l2-ctl` instead of a friendly API.

#### Option B: Prophesee OpenEB / Metavision SDK

| Dimension | Assessment |
|---|---|
| Complexity | Medium–high: 30–60 min build, many dependencies, patched for the Pi |
| Cost | None (open source) |
| Throughput / reliability | High, maintained by Prophesee |
| Timestamps | Sensor time only; matching to RGB needs extra work |
| Team familiarity | Low |

**Pros:** official decoding, recording, viewer, bias and event-rate-controller APIs.
**Cons:** heavy build on the Pi; pairing with RGB isn't built in; less control over what's written. **Kept as a tool on the Mac** to view and check our `.raw` files, not on the device.

#### Option C: Python reader on top of `v4l2-ctl` (the current live view)

| Dimension | Assessment |
|---|---|
| Complexity | Low: already works |
| Throughput / reliability | Low–medium: all ~400 MB/s of buffers pass through a pipe and Python |
| Timestamps | None per buffer (only by parsing `v4l2-ctl`'s log) |

**Pros:** exists today; good for the live preview.
**Cons:** CPU-heavy on battery; buffers can be dropped silently. **Kept as the live preview and fallback recorder**, not as the main recorder.

#### Option D: Write JSON per event, live on the Pi

Rejected: about 2.5× more data than raw EVT2.1 (~20 vs ~8 bytes per event), more against EVT3, CPU-bound in any language on the Pi, and it would miss events at peaks. JSON is produced afterwards instead (Decision 3).

### RGB capture

| | `picamera2` back end ✅ | Keep `rgbget` C++, swap NVIDIA pipeline for `libcamerasrc` |
|---|---|---|
| Effort | ~150 lines of Python, new | Change one pipeline string, rebuild |
| Timestamp | **Sensor timestamp**, same kernel clock as events | Time after `cap.read()` (tens of ms late, as on the Jetson) |
| Live preview | picamera2's MJPEG encoder | Existing code |
| Risk | Low (picamera2 ships with Pi OS) | OpenCV build may lack GStreamer support |

Chosen: **picamera2**, because the main requirement is accurate RGB↔event pairing. Fallback: the `libcamerasrc` swap, with a measured constant offset.

---

## Trade-off analysis

- **Raw on device, JSON afterwards** costs one extra step after each run. In return, the recording can't fall behind, and nothing is lost if the converter changes later: the raw file can always be converted again with new window sizes or fields.
- **One clock for everything.** Event buffers and RGB images both carry kernel CLOCK_MONOTONIC timestamps from the same camera input (`rp1-cfe`). The pairing is then simple arithmetic, not a guess. Wall-clock time (needed for the file names and the Start/Stop click times) is recorded as an offset at start and every few seconds, so a clock jump mid-run (as happened on the Jetson) can't break the pairing.
- **Sensor time vs host time.** Events carry the camera's own microsecond clock. `frames.csv` records, for each buffer, the sensor time and the kernel time, so the converter fits one line through them and maps every event to host time. That corrects drift and leaves an error of a few ms (buffers are ~4 ms apart). Verify with a flash test (below).
- **Bounding the data rate.** The GenX320 has an on-chip event-rate controller (the driver includes it). Capping it (for example at ~10–20 M events/s) bounds the worst case for the SD card. When the cap kicks in, events are thinned, not lost silently. Check the exact control names with `v4l2-ctl -l` on the camera's sub-device.

---

## Review: assumptions still to verify

The design rests on six things that are likely but **not yet checked on the Pi**. The Friday plan checks each early.

| # | Assumption | Confidence | Checked in |
|---|---|---|---|
| 1 | RGB images (picamera2) and event buffers are timestamped on the **same kernel clock** | Fairly sure: the event buffers report a monotonic clock and both go through the same camera input; picamera2's clock not yet confirmed | Block 4 / flash test |
| 2 | The EVT2.1 stream carries the camera's **own time** often enough to map events to the Pi's clock | Likely; not counted yet | Block 3 |
| 3 | The **event-rate cap** is exposed as a V4L2 control | Unverified: the driver has the code; the control names are unknown | Block 2 |
| 4 | **Event rates** are moderate (~0.5 M events/s) | Weak: one short hand-wave sample | Block 2 |
| 5 | Prophesee's tools open `events.raw` given the right **text header** | Unverified: header lines not confirmed. Our own decoder reads it either way | Block 3 or on the Mac |
| 6 | The **power bank** runs Pi + two cameras without throttling | Unknown | Block 2 |

**Correction:** the "~400 MB/s" figure is the size of the camera buffers in memory, not data from the camera. The camera's single CSI-2 lane (750 MHz link) carries at most about 190 MB/s; everything after a buffer's end-of-frame marker is leftover. This makes the design safer: the real event payload can never exceed that link limit, and `evtget` never copies the leftover part.

**Added requirement:** `evtget` stops cleanly when free disk space drops below a limit (e.g. 2 GB, as `ble_sync.py` does) and records why in `run.json`.

---

## Architecture

```
            Raspberry Pi 5 (kernel 6.12, Pi OS)  ── power bank (USB-C)
 ┌──────────────────────────────────────────────────────────────────────┐
 │ CAM1: GenX320 ──CSI──► rp1-cfe /dev/video0 ──► evtget (C)            │
 │                                         events.raw + frames.csv      │
 │ CAM0: RGB camera ─CSI─► libcamera ──► rgbget-pi (picamera2)          │
 │                                         rgb_capture_*.jpg            │
 │                                                                      │
 │ wearable dashboard (FastAPI, port 80/8080)                           │
 │   Start/Stop click (phone browser, hotspot/Wi-Fi) ─► starts both     │
 │      recorders with one group id; click time saved in run.json       │
 │   live view  ─► evtget preview (decoded, low rate) + RGB MJPEG       │
 │   after Stop ─► evt_windows.py → evt_capture_<idx>_<ms>.json         │
 │                 sync.py → sync.csv (RGB ↔ event windows)             │
 └──────────────────────────────────────────────────────────────────────┘
                     │ pull-runs.sh (rsync over Wi-Fi)
                     ▼
              Mac: analysis, OpenEB viewer, merge with phone data
```

### Output of one recording

```
frames/sessions/<group>/
  evt-<group>/events.raw        EVT2.1, Metavision header
  evt-<group>/frames.csv        seq, mono_ns, wall_ms, offset, length, sensor_us
  run.json                      Start/Stop click times (wall ms + monotonic ns)
  evt-<group>/run.json          settings, clock offsets, drops, throttling
  rgb-<group>/rgb_capture_0_<idx>_<ms>.jpg
  evt-json-<group>/evt_capture_<idx>_<ms>.json   (after the run)
  sync.csv
```

### Proposed event JSON (one per RGB image)

Shaped like the thermal JSON so the same loaders work. Final field names to agree with Rawan and Jana:

```json
{
  "sensor": "genx320",
  "width": 320, "height": 320,
  "frame_index": 12,
  "timestamp": 1795717284123,
  "meta_time": "2026-12-12 14:21:24.123",
  "rgb_file": "rgb_capture_0_12_1795717284123.jpg",
  "window_ms": [1795717283873, 1795717284123],
  "start_click_ms": 1795717270000,
  "t_rel_ms": 14123,
  "event_count": 48211,
  "events": { "t_us": [...], "x": [...], "y": [...], "p": [...] }
}
```

Columns rather than one object per event make the file about 3× smaller and load straight into numpy or pandas.

---

## What each Jetson repo becomes on the Pi

| Repo | On the Pi 5 | Work |
|---|---|---|
| `wearable` | **Reuse.** Plain Python; runs as is. Add the event sensor in `session.py` (an `evt_argv`), `app.py` and the page; teach `sync.py`/`check_run.py` the event stream; add Pi deploy files | Medium |
| `rgbget` | **Rewrite the camera part** as a picamera2 back end with the same options and file names (fallback: `libcamerasrc` pipeline in the C++ tool) | Small–medium |
| `imuget` | **Not used now** (no IMU on the Pi 5). Portable later: standard Linux I2C; enable `dtparam=i2c_arm=on` (bus 1 is the same header pins 3/5) | None |
| `mlxget` | **Reuse later** if thermal is added: standard Linux I2C, same as `imuget` | Not now |
| `zedget` | **Drop:** the ZED SDK needs an NVIDIA GPU | None |
| `ble_sync.py` | **Not used:** recordings start and stop by clicking on the device's page | None |
| `provision-nano.sh` | **New `provision-pi5.sh`**: kernel 6.12 pin, driver build, overlay, `rp5_setup_v4l.sh` at boot, services, Wi-Fi priorities | Small |
| **new** `evtget` | C capture program (Decision 1) | Main work |
| **new** `evt_windows.py` | Converter raw → per-RGB-frame JSON, reusing the EVT2.1 decoder from `evt_live.py` | Small |

---

## Consequences

**Easier**
- Recording is light enough for battery power, and lossless.
- RGB↔event pairing is exact arithmetic on one clock, and can be redone later with different windows.
- The team keeps one dashboard, one file layout and the same tools (`sync.csv`, `check_run.py`, `pull-runs.sh`).
- Raw files open in Prophesee's own tools for checking.

**Harder**
- The device runs a pinned older kernel (6.12). System updates must not remove it, and the camera driver must be rebuilt if that kernel changes.
- JSON needs a post-run step, and JSON for long runs is large (a 30-min run can produce tens of GB of JSON). For long runs, keep raw files and convert only the segments needed.
- Two hardware platforms (Jetson for thermal, Pi for events) until thermal moves to the Pi too.

**To revisit**
- Whether thermal (`mlxget`) and the IMU move to the Pi to make one device.
- Moving to the newer kernel once Prophesee supports 6.18.
- An SSD instead of the SD card, if long high-motion runs exceed SD write speed.

---

## Friday plan (one full day)

**Yes, it fits in one day, on one condition: the code is written before Friday.** On Friday you install, test, measure and fix, rather than write ~800 lines from scratch. Writing and testing in the same day is where one-day plans fail.

### Part 0: the case (3D printing) and assembly, Thursday evening

The device is printed and assembled on Thursday evening and runs from a **power bank** from then on.

#### Where the case files are

All in `IMPACTLab/` on the Mac. Each case is generated by a Python script (manifold3d); the STLs next to it are its output.

| Folder | What it is | Status |
|---|---|---|
| `Case Body V3/` | The original Jetson case: 3 layers (body, thin middle frame with snap clips, top sensor plate on 4 M3 corner screws). `build_case_body.py` holds the shared rim and clip geometry that every later case imports. Also a back spacer, fit tests, a port-wall test, renders, a `.3mf` | Printed, in use on Ershad |
| `Case Body V4/` | Deeper Jetson body (70 mm) for Jetson + Waveshare UPS, same rim | Designed for the UPS version |
| `Case Body Pi5/` | **The case for this device**, designed 2026-11-24/25: body 40.4 mm tall for a bare Pi 5 + power bank outside; posts with M2.5 screws from below; windows for USB-C/HDMI (port wall), power button/LEDs/microSD (−X wall), USB/Ethernet (+X wall); vents; harness prongs on the port wall (worn **ports down**). `build_middle_frame_pi5.py` = V3 frame + a **second ribbon slot** for the GenX320 cable next to the RGB slot. `pi5_model.py` = the board model used to check fit. Print-ready STLs: `Case Body Pi5 - print ready.stl`, `Middle Frame Pi5 - print ready.stl`, `Fit test Pi5 - print ready.stl` | **Designed, not yet confirmed printed/fitted** |
| `Wearable renders/` | Renders of both units worn on the Plokama chest harness, and the "split" concept (thin chest pod + Pi on the belt) | Renders only |

**Missing: a top plate for this device.** The Jetson's top plate (thermal-camera drum, IMU, RGB bracket) has no STL in the project; it came from an earlier design ("Circle V2"). It also doesn't fit this device, which carries **only the GenX320 and an RGB camera**.

#### What Part 0 has to deliver

1. **Body + middle frame:** print the existing Pi 5 files as designed.
2. **A new camera head (top plate)** for the GenX320 and the RGB camera, which:
   - screws onto the middle frame's 4 corner M3 holes, like the V3 top plate (turned 180° because the unit is worn ports down);
   - holds both cameras **side by side, facing the same way, as close together as possible and rigidly**. The RGB↔event pairing (and any later spatial matching) assumes the two views barely differ and never shift;
   - leads both ribbon cables straight down to the frame's two slots without sharp folds.
3. **Cooling check:** the case was designed for a **passive heatsink up to ~28 mm tall** (`HEATSINK_H` in `pi5_model.py`), with vents low and high so warm air rises through. If you fit the official Active Cooler instead, check its height and that the fan isn't blocked.

#### Measure before generating the camera head (Thursday evening, 15 min, calipers)

- GenX320 module housing: width × height × depth, lens position, and how it mounts (screw holes or the tripod thread it sits on now).
- RGB camera board: the Pi Camera v2 / Module 3 board is 25 × 24 mm with M2 holes 21 × 12.5 mm apart; confirm with the one you'll use.
- Each cable end's width (wide ≈ 16 mm, narrow ≈ 11.5 mm) and which end goes to which camera. The frame's slots assume the Pi gets the narrow end; both slots are wide enough for either end.
- The heatsink or cooler height.

#### Print schedule: everything on Thursday evening

The plan is to **print and assemble the device on Thursday evening**, so Friday starts with the finished unit on its power bank.

| Order (Thu) | Step | Note |
|---|---|---|
| 1 | Measure the cameras, cables and heatsink (list above) → the camera head is generated from these | Do this first: the head is the only part not designed yet |
| 2 | **Fit test Pi5** | Small; confirms posts, screws and openings against your real Pi before the long print |
| 3 | **Case Body Pi5** | The longest print. Start the middle frame and head on a second plate, or right after |
| 4 | **Middle Frame Pi5** + **camera head** | |
| 5 | **Assemble, but test before closing:** Pi in the body, both camera cables in, then *before* clipping the frame and screwing the head on, boot on the power bank and check both cameras answer: `v4l2-ctl -d /dev/video0 --stream-mmap --stream-count=10 --stream-to=/dev/null` (GenX320) and `rpicam-hello --list-cameras` (RGB) | A pinched or half-seated camera cable is much harder to find once the case is closed |
| 6 | Close the case; boot once more on the power bank; same two checks | |

Use the slicer's time estimates on the Bambu A1. If the prints won't all finish on Thursday, print the body + frame first and use a temporary camera plate on Friday (fallback below).

#### Checks

- Fit test: the Pi sits on the posts, the screws go in, USB-C and HDMI plugs reach their sockets, the power button and microSD are reachable.
- Assembled: both cameras face the same way; the lens view isn't blocked by the plate; the cables aren't pinched (a pinched camera cable can look exactly like the stalled bus seen on the Jetson); the Pi stays under ~70 °C during the 30-min wear test (`vcgencmd measure_temp`).
- Worn: the prongs hold on the harness with the ports down; the power-bank cable doesn't pull on the USB-C socket.

**Fallback:** if the camera head isn't ready, fix both cameras on a flat printed or cardboard plate with screws/tape for Friday's tests. The pairing and the 30-min test still work; only the final housing waits.

**Later, not Friday:** the "split" concept (thin chest pod for the cameras, Pi + power bank on the belt). The GenX320's high-speed camera link over a longer cable is a real risk, so it needs its own test.

### Thursday evening: prepare (≈1 h of your time; the code is prepared on the Mac)

| | What | Why |
|---|---|---|
| ☐ | **Code ready on the Mac:** `evtget` (C), `rgbget_pi.py` (picamera2), `evt_windows.py` (JSON converter), `record.sh` (start/stop both), `genx320-setup.service`, `wearable-pi-record.service` | Friday becomes install-and-test |
| ☐ | **RGB camera + cable:** which camera goes on CAM/DISP 0, and a cable whose narrow (22-pin) end fits the Pi 5 | Without it the afternoon blocks stop |
| ☐ | **Power bank:** charge it fully; check its label for 5 V / 5 A (USB-C PD). Have the Pi's normal power supply as a backup | The power test is the first measurement |
| ☐ | **Heatsink or cooler** on the Pi 5, no taller than ~28 mm so it fits the case (Part 0) | Two cameras + writing data heat the Pi |
| ☐ | **Part 0:** measure, print, assemble the device; both cameras checked before the case is closed | Friday starts with the finished unit on its power bank |
| ☐ | **SD card space:** `df -h /` on the Pi; at least ~20 GB free | Recordings |
| ☐ | **SSH key** from the Mac, so you don't type the password 50 times: `ssh-copy-id pi@<pi-address>` | Speed |

### Friday timeline

Friday starts with the **assembled device on its power bank** (Part 0, Thursday). Each block ends with a **check**. If a check fails, use its **fallback** and move on rather than losing the afternoon to one problem.

| Time | Block | Check (done when) | Fallback |
|---|---|---|---|
| 08:00–09:00 | **1. Platform** | Reboot → camera streams with no manual step; kernel pinned | Run `rp5_setup_v4l.sh` by hand after boot |
| 09:00–09:45 | **2. Power + measurements** | 10 min streaming on the power bank, `get_throttled` = `0x0`; event rates noted; camera controls listed | Wall power for the day; cap the event rate |
| 09:45–12:15 | **3. `evtget`** | 10-min walking recording: 0 dropped buffers, CPU < 30%, file decodes | Record with the Python reader (lower quality, works today) |
| 12:15–12:45 | Lunch | | |
| 12:45–14:30 | **4. RGB camera** | `rgbget_pi.py` saves 4 images/s at 640×360 with sensor timestamps | Jetson-style `rgbget` with a `libcamerasrc` pipeline |
| 14:30–15:30 | **5. Pairing (flash test)** | RGB↔event offset measured, < 10 ms (or a constant you can subtract) | Record the measured offset in `run.json` and correct in the converter |
| 15:30–17:00 | **6. JSON** | One JSON per RGB image; sample checked against Rawan/Jana's format | Convert on the Mac only |
| 17:00–18:00 | Dinner / buffer | | |
| 18:00–19:00 | **7. Start/stop and boot** | Power on → ready; Start/Stop from your phone's browser; files land in one run folder | Start `record.sh` over SSH |
| 19:00–20:00 | **8. Wear it** | 30-min walk on the power bank: no drops, no throttling, JSON produced | Shorter walk; note what failed |
| 20:00–21:00 | **9. Hand-off** | Commits on branches, PRs, short note to the professor with the results | — |
| Saturday | **11–18. Dashboard** | The `wearable` dashboard records event camera + RGB from the phone | Friday's start/stop page |

### Block details

**1. Platform (08:00–09:00)**
- Pin the camera kernel so updates can't remove it:
  `sudo apt-mark hold linux-image-6.12.75+rpt-rpi-2712 linux-headers-6.12.75+rpt-rpi-2712`
- Run Prophesee's setup at every boot: install `genx320-setup.service` (runs `rp5_setup_v4l.sh` once, after the camera appears).
- Name it: `sudo hostnamectl set-hostname ershad-pi` (then `ershad-pi.local`).
- Wi-Fi: hotspot first, CMUQ-SECURE second, same as the Jetson (`nmcli connection modify <name> connection.autoconnect-priority …`).
- **Check:** `sudo reboot`, then `v4l2-ctl -d /dev/video0 --stream-mmap --stream-count=10 --stream-to=/dev/null` succeeds without any other command.

**2. Power and measurements (09:00–09:45)**
- On the power bank, **with the case closed**, run the live view for 10 minutes with the hand waving now and then; then `vcgencmd get_throttled` (want `0x0`) and `vcgencmd measure_temp`.
- List the camera's controls: `v4l2-ctl --list-devices`, then `v4l2-ctl -d /dev/v4l-subdevN -l` for the GenX320 sub-device. Note the event-rate-controller and bias controls.
- Note the event rate (from the live view's line) for: still scene, walking, waving close to the lens. **These numbers size everything else.**

**3. `evtget` (09:45–12:15)**
- Build on the Pi (`make`), record 1 minute, decode the file, check events look right (same picture as the live view).
- Check how often the camera's own time appears in the data (Review item 2).
- **Main check:** a 10-minute walking recording. `run.json` must show 0 dropped buffers; `top` shows CPU; the file size matches the measured event rate.
- Also test: Ctrl+C stops cleanly; a nearly-full disk stops cleanly.

**4. RGB camera (12:45–14:30)**
- The RGB camera is already on CAM/DISP 0 and mounted in the head (Thursday), so the flash test uses the final camera positions.
- `rpicam-hello --list-cameras` must list it. If not, add `dtoverlay=imx219,cam0` (for the Jetson-type camera) and set `camera_auto_detect=0` in `config.txt`.
- Run `rgbget_pi.py`; check images, rate, and that its timestamps are on the same clock as the event buffers (Review item 1).

**5. Pairing: flash test (14:30–15:30)**
- Run `record.sh` (both cameras). Point both at the same spot; switch a phone flashlight on and off ~10 times.
- In RGB: the images where the light changes. In events: a burst of events at each switch. The converter prints the time difference per switch.
- **Check:** the differences are small and steady. A steady difference is fine: it becomes a constant correction.

**6. JSON (15:30–17:00)**
- Run `evt_windows.py` on the flash-test recording; open a JSON in Python; plot one window's events next to its RGB image.
- Send one sample to Rawan and Jana; adjust field names to theirs.

**7. Start/stop and boot (18:00–19:00)**
- `wearable-pi-record.service`: on boot, a small page on port 80 with **Start / Stop** and the live view, which runs `record.sh`.
- **Check:** power off, power on from the power bank, open the page on your phone (hotspot), Start, wave, Stop, files are there, and `run.json` has both click times. Before Start, the page shows whether the Pi's clock is synced (internet via the hotspot, or the real-time clock).
- The click time is when the **Pi receives** the click, typically tens of ms after your tap over Wi-Fi. That's the reference all `t_rel_ms` values count from.

**8. Wear it (19:00–20:00)**
- 30-minute walk, indoors and through doors, with the Pi in its case on the power bank.
- Afterwards: `run.json` (drops, throttling), image count vs duration, event file size, JSON count, temperature.

**9. Hand-off (20:00–21:00)**
- Commit `evtget` (new repo `cmu-impactlab/evtget`), the RGB back end, converter and deploy files on branches; open PRs.
- Note to the professor: what works, measured numbers (event rates, pairing offset, power), what's next.

---

## Training data for object recognition (added 2026-12-11)

The recordings will train object-recognition models, so two pieces join the plan.

### HDF5 export (Friday block 6)

The converter writes, next to the JSON for sharing, one training file per recording, in the layout of public event datasets such as DSEC:

```
events.h5
  /events/x   uint16      pixel column (0..319)
  /events/y   uint16      pixel row (0..319)
  /events/p   uint8       1 = brighter (ON), 0 = darker (OFF)
  /events/t   int64       microseconds, on the Pi's monotonic clock (same clock as the RGB images)
  /ms_to_idx  uint64      index of the first event at or after each millisecond since t_offset
  /t_offset   int64       time of the first event (µs)
  attrs: format, width, height, camera controls (biases, rate cap), start/stop click times
```

- Written with gzip/lzf compression and chunked, so any time window loads without reading the whole file.
- `t` maps the camera's own clock to the Pi's clock with the per-buffer timestamps in `frames.csv` (a line fitted over the recording).
- The network's input (stacked histograms, voxel grid, time surface, event frame) is computed from this file at training time; nothing is fixed at recording time.
- `events.raw` stays the original; `events.h5` can always be regenerated.

### RGB ↔ event calibration (Friday block 9)

To move labels from the AI Camera's images to the event camera (pseudo-labels), we need where each camera looks and how they sit relative to each other:

- **Pattern:** a checkerboard shown **blinking** on a laptop screen (an event camera sees only changes, so a still pattern is invisible), held at ~10–15 poses.
- **Recording:** both cameras at once with `record.sh`; the event side is turned into images of the blinking pattern.
- **Result:** intrinsics of each camera + the rotation/translation between them (OpenCV stereo calibration), saved in `calibration/` with the date and the camera-head version.
- **Check:** a box drawn on an RGB image lands on the matching event pixels.
- **Redo** whenever the camera head is taken apart or a camera is remounted.

### Recording rules for training data

- Same biases for a whole study; the rate cap set high (`--erc 2000000`–`3000000`) as a safety net only, since it thins events. `run.json` records both.
- Clean noise and light flicker in software afterwards, not in the camera.
- Vary rooms, lighting, walking speed and people; note the lighting per session.
- Later (not this weekend): record the AI Camera's on-chip detections next to each RGB image as automatic labels; consider blurring faces in RGB kept only for labelling.

---

## Saturday plan: the dashboard (deadline)

The `wearable` dashboard must run on the Pi by **Saturday, Dec 12**. Friday leaves working recorders (`evtget`, `rgbget_pi.py`), the converter and `record.sh`; Saturday wires them into the dashboard. The block table with checks and fallbacks is in the folder's `README.md` (blocks 11–18).

What changes in `wearable`:

| File | Change |
|---|---|
| `server/session.py` | `EVTGET` path + `evt_argv()` (same options as the others: `-H -w <port> -o <dir> -s <sec>`); RGB binary → `rgbget_pi.py` on the Pi |
| `server/app.py` | Event-camera service: status/start/stop routes, preview proxy; Start/Stop record the click times in the group's `run.json`; post-run step runs the JSON converter |
| `server/templates/index.html`, `server/static/app.js` | "Event camera" checkbox, event live-view card, recordings rows for `evt-…` |
| `server/sync.py`, `check_run.py` | Read the event stream (`frames.csv` / JSON windows) so `sync.csv` pairs RGB ↔ event windows; event checks (rate, gaps) |
| config | One setting (e.g. `WEARABLE_DEVICE=pi5`) hides thermal, IMU, ZED and the Bluetooth pill and makes event camera + RGB the defaults |
| `deploy/` | Pi 5 service file + `provision-pi5.sh` |

Main risk: the dashboard's code assumes the Jetson's sensors in several places (thermal is the "primary" stream in `sync.py`, the recordings table, defaults). Keep the Jetson behaviour unchanged when the setting is absent, so one codebase serves both devices.

---

## Risks and mitigations

| Risk | Impact | Mitigation |
|---|---|---|
| Power bank can't supply 5 A, so the Pi throttles or resets | Lost or partial runs | Test early (step 4). Use a 5 V/5 A USB-C PD bank or accept 3 A with no USB peripherals. Log `get_throttled` in `run.json` |
| SD card too slow at high event rates | Dropped buffers | Measure (step 6); cap with the event-rate controller; A2/high-endurance card or USB SSD |
| A system update removes kernel 6.12 | Camera stops working | `apt-mark hold` (step 1). Revert path: `config.txt.bak-before-612` |
| RGB camera cable mismatch (Pi 5 uses 22-pin) | No RGB on Friday | Check or buy a Standard–Mini cable before Thursday evening |
| Pairing error larger than expected | Weak RGB↔event labels | Flash test (step 13); fit sensor↔host clock per run; correct a constant offset |
| JSON files too big for long runs | Disk full | Raw is the primary record; convert only the needed segments; or a binary columnar format (`.npz`) if the team agrees |
| Overheating in the closed case | Throttling | Heatsink ≤ 28 mm or the Active Cooler (check height and airflow); check `vcgencmd measure_temp` during the walk |
| Case doesn't fit the real board (designed from the drawing, not yet printed) | No housing on Friday | Fit test Thursday evening; fallback temporary plate |
| Camera head not ready or cameras shift | Pairing changes between runs | Measure Thursday; rigid mount; redo the flash test after any change |

---

## Open questions

1. **Rawan and Jana's format:** is their "raw data" the thermal per-frame JSON (`data_capture_*.json`)? Which fields do their loaders need?
2. **Window per RGB image:** the time between two RGB images (250 ms at 4/s), or a fixed window (e.g. 50 ms) before each image?
3. **Which RGB camera** goes on the Pi (the Jetson's IMX219 module, or a Camera Module 3), and is a 22-pin cable available?
4. **Thermal:** needed on the Pi later? **Yes (2026-12-28):** three MLX90640 behind a mux, as on the Jetson; see `docs/superpowers/specs/2026-12-28-thermal-recording-design.md`.
5. **Camera head:** where on the body should the cameras look (straight ahead, slightly down)? Is the Jetson's view direction the reference? (IMU and Bluetooth phone-group sync: decided not needed for now.)
