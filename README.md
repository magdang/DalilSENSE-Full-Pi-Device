# DalilSENSE-Full-Pi-Device

Everything for the Raspberry Pi 5 wearable (IMPACTLab, DalilSENSE): GenX320 event camera, RGB camera and three thermal cameras, on a power bank.
Plan and decisions: `docs/ADR-001-pi5-event-camera-wearable.md`; data size: `docs/ADR-002-event-data-size.md`. Rules for AI agents: `AGENT.md`.

| Folder | Contents |
|---|---|
| `repos/wearable` | Dashboard + recording (branch `jetson-nov-2026`); tools in `services/` (rgbget, imuget, mlxget, zedget) at their latest `main` |
| `third_party/rpi-sensor-drivers` | Prophesee GenX320 driver (needs kernel ≤ 6.12) |
| `tools/evtget` | Event recorder (C): `events.raw` + `frames.csv` + `run.json`; `check_raw.py` decodes and checks a recording |
| `tools/mlxget` | Thermal recorder (C) for three MLX90640 behind a mux: the Jetson's driver, wiring and files; wiring and first check in its README |
| `tools/dashboard` | Pi dashboard (`dashboard.py` + boot service): live event view, Start/Stop, downloads, power/Wi-Fi status at `http://ershadpi.local` |
| `tools/event-camera` | Live event view (`evt_live.py`, also follows evtget's preview file) + boot service |
| `hardware/case` | 3D case: `Case Body Pi5` (body, middle frame, fit test); its scripts import from `Case Body V3` |
| `docs` | ADR-001 (plan), ADR-002 (data size) |
| `data` | Recordings, one folder per recording (below) |

## What we have built

- **Recorder.** `evtget` (C) records the event camera to `events.raw` + `frames.csv` with no dropped buffers. `rgbget_pi.py` records the RGB camera on the same kernel clock. `mlxget_pi` (C) records three thermal cameras through a mux, as on the Jetson and in the same files (**tested with simulated cameras only, not yet on the Pi**). After Stop, `sync-<group>/sync.csv` pairs every RGB image with the event data and the thermal images of that moment.
- **Dashboard** at `http://ershadpi.local` (boot service): Start/Stop from a phone, live views of all cameras (event and RGB at about 30 frames/s, thermal at 4), every camera setting on the page, object detection on the RGB camera's chip (off by default), named recordings with one-click downloads, and power, temperature, Wi-Fi and disk status.
- **Cases.** `Case Body Pi5` (115 × 100 mm) and the smaller `Compact Pi5` (97 × 70.5 mm). Each is three printed parts: a body, a snap-on middle frame and a sensor head. The compact case hangs from the harness hook with the USB-C socket facing down. The head for the thermal cameras (`thermal_head.py`, not printed yet) adds three of them and their mux in a dome above the event and RGB cameras.
- **Demo video** (`demo-video/`, Remotion): 3D assembly, dashboard and a real recording.

## Wearable specifications

| | |
|---|---|
| Computer | Raspberry Pi 5 with Active Cooler and AI HAT+ 2 (Hailo-10H) on 16 mm spacers; kernel 6.12 (the GenX320 driver needs ≤ 6.12) |
| Event camera | Prophesee GenX320, 320 × 320 pixels; EVT3 by default (EVT2.1 and EVT2 selectable); on-chip rate cap, six biases, region of interest |
| RGB camera | Raspberry Pi AI Camera (IMX500): 1–30 images/s saved, evenly spaced (default 4); 507 × 380, 1014 × 760 (default) or 2028 × 1520; JPG or PNG |
| Thermal cameras | 3 × MLX90640 (32 × 24 pixels), 20° apart, behind a TCA9548A mux on I2C 1; 4 images/s each; temperatures as JSON (default) or color TIFF |
| Sync | Event buffers and RGB frames carry the same kernel clock (CLOCK_MONOTONIC); one `sync.csv` per recording |
| Data size | EVT3 ≈ 4.2 bytes/event in motion (≈ 3 with `zstd`). A 10-minute walk ≈ 0.6 GB for a still scene, ≈ 1.5 GB at 0.6 M events/s (measured 2026-12-11, ADR-002) |
| Live view | Event 30 frames/s, RGB 28 frames/s over Wi-Fi (measured 2026-12-13) |
| Power | USB-C power bank, 5 V. The Pi 5 asks for 5 V / 5 A; 3 A banks work but limit USB current |
| Mounting | Compact case on the chest harness hook; sensor head holds the event and RGB cameras side by side, with an optional dome of 3 × MLX90640 thermal boards, 20° apart, that covers the RGB camera's view |

Not done yet: the thermal cameras' first check on the Pi (`tools/mlxget/README.md`), the 10-minute walking test on the power bank, the flash test for the RGB ↔ event offset, the JSON/HDF5 converter (`evt-json-<group>/` below is not written yet), and RGB ↔ event calibration. The Active Cooler fan reads 0 rpm even when driven (`dtparam=cooling_fan=on` is set): check its cable.

## `data/<group>/` (group = Start click time, e.g. `g20261211T091500Z`)

```
run.json                   Start/Stop click times (wall ms + monotonic ns)
evt-<group>/events.raw     raw events (EVT3 by default), the original record
evt-<group>/frames.csv     per camera buffer: seq, mono_ns, wall_ms, offset, length, sensor_us
rgb-<group>/rgb_capture_0_<idx>_<ms>.jpg
thermal-<group>/data_capture_<port>_<idx>_<ms>.json   768 temperatures (Jetson format), 4 per second and camera
evt-json-<group>/evt_capture_<idx>_<ms>.json   events per RGB image (made after the run)
sync-<group>/sync.csv      one row per RGB image: the event buffer and thermal images nearest in time (Jetson format, written after Stop)
```

`<ms>` = wall clock (Unix ms); `t_rel_ms` = ms since the Start click. Don't edit recordings; copy them to analyse.
