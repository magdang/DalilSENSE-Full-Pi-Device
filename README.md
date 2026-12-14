# DalilSENSE-Full-Pi-Device

Everything for the Raspberry Pi 5 wearable (IMPACTLab, DalilSENSE): GenX320 event camera + RGB camera, on a power bank.
Plan and decisions: `docs/ADR-001-pi5-event-camera-wearable.md`; data size: `docs/ADR-002-event-data-size.md`. Rules for AI agents: `AGENT.md`.

| Folder | Contents |
|---|---|
| `repos/wearable` | Dashboard + recording (branch `jetson-nov-2026`); tools in `services/` (rgbget, imuget, mlxget, zedget) at their latest `main` |
| `third_party/rpi-sensor-drivers` | Prophesee GenX320 driver (needs kernel ≤ 6.12) |
| `tools/evtget` | Event recorder (C): `events.raw` + `frames.csv` + `run.json`; `check_raw.py` decodes and checks a recording |
| `tools/dashboard` | Pi dashboard (`dashboard.py` + boot service): live event view, Start/Stop, downloads, power/Wi-Fi status at `http://ershadpi.local` |
| `tools/event-camera` | Live event view (`evt_live.py`, also follows evtget's preview file) + boot service |
| `hardware/case` | 3D case: `Case Body Pi5` (body, middle frame, fit test); its scripts import from `Case Body V3` |
| `docs` | ADR-001 (plan), ADR-002 (data size) |
| `data` | Recordings, one folder per recording (below) |

## What we have built

- **Recorder.** `evtget` (C) records the event camera to `events.raw` + `frames.csv` with no dropped buffers. `rgbget_pi.py` records the RGB camera on the same kernel clock. After Stop, `sync-<group>/sync.csv` pairs every RGB image with the event data of that moment.
- **Dashboard** at `http://ershadpi.local` (boot service): Start/Stop from a phone, both live views at about 30 frames/s, every camera setting on the page, object detection on the RGB camera's chip (off by default), named recordings with one-click downloads, and power, temperature, Wi-Fi and disk status.
- **Cases.** `Case Body Pi5` (115 × 100 mm) and the smaller `Compact Pi5` (97 × 70.5 mm). Each is three printed parts: a body, a snap-on middle frame and a sensor head. The compact case hangs from the harness hook with the USB-C socket facing down.
- **Demo video** (`demo-video/`, Remotion): 3D assembly, dashboard and a real recording.

## Wearable specifications

| | |
|---|---|
| Computer | Raspberry Pi 5 with Active Cooler and AI HAT+ 2 (Hailo-10H) on 16 mm spacers; kernel 6.12 (the GenX320 driver needs ≤ 6.12) |
| Event camera | Prophesee GenX320, 320 × 320 pixels; EVT3 by default (EVT2.1 and EVT2 selectable); on-chip rate cap, six biases, region of interest |
| RGB camera | Raspberry Pi AI Camera (IMX500): 1–30 images/s saved, evenly spaced (default 4); 507 × 380, 1014 × 760 (default) or 2028 × 1520; JPG or PNG |
| Sync | Event buffers and RGB frames carry the same kernel clock (CLOCK_MONOTONIC); one `sync.csv` per recording |
| Data size | EVT3 ≈ 4.2 bytes/event in motion (≈ 3 with `zstd`). A 10-minute walk ≈ 0.6 GB for a still scene, ≈ 1.5 GB at 0.6 M events/s (measured 2026-12-11, ADR-002) |
| Live view | Event 30 frames/s, RGB 28 frames/s over Wi-Fi (measured 2026-12-13) |
| Power | USB-C power bank, 5 V. The Pi 5 asks for 5 V / 5 A; 3 A banks work but limit USB current |
| Mounting | Compact case on the chest harness hook; sensor head holds the event and RGB cameras side by side, with an optional fan of 3 × MLX90640 thermal boards |

Not done yet: the 10-minute walking test on the power bank, the flash test for the RGB ↔ event offset, the JSON/HDF5 converter (`evt-json-<group>/` below is not written yet), and RGB ↔ event calibration. The Active Cooler fan reads 0 rpm even when driven (`dtparam=cooling_fan=on` is set): check its cable.

## `data/<group>/` (group = Start click time, e.g. `g20261211T091500Z`)

```
run.json                   Start/Stop click times (wall ms + monotonic ns)
evt-<group>/events.raw     raw events (EVT3 by default), the original record
evt-<group>/frames.csv     per camera buffer: seq, mono_ns, wall_ms, offset, length, sensor_us
rgb-<group>/rgb_capture_0_<idx>_<ms>.jpg
evt-json-<group>/evt_capture_<idx>_<ms>.json   events per RGB image (made after the run)
sync-<group>/sync.csv      one row per RGB image: the event buffer nearest in time (Jetson format, written after Stop)
```

`<ms>` = wall clock (Unix ms); `t_rel_ms` = ms since the Start click. Don't edit recordings; copy them to analyse.
