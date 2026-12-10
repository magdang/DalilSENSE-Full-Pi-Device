# DalilSENSE-Full-Pi-Device

Everything for the Raspberry Pi 5 wearable (IMPACTLab, DalilSENSE): GenX320 event camera + RGB camera, on a power bank.
Plan and decisions: `docs/ADR-001-pi5-event-camera-wearable.md`; data size: `docs/ADR-002-event-data-size.md`. Rules for AI agents: `AGENT.md`.

| Folder | Contents |
|---|---|
| `repos/wearable` | Dashboard + recording (branch `jetson-nov-2026`); tools in `services/` (rgbget, imuget, mlxget, zedget) at their latest `main` |
| `third_party/rpi-sensor-drivers` | Prophesee GenX320 driver (needs kernel ≤ 6.12) |
| `tools/event-camera` | Live event view (`evt_live.py`) + boot service |
| `hardware/case` | 3D case: `Case Body Pi5` (body, middle frame, fit test); its scripts import from `Case Body V3` |
| `docs` | ADR-001 (plan), ADR-002 (data size) |
| `data` | Recordings, one folder per recording (below) |

## Progress

### Friday, Dec 11 (from 08:00): the device records

Tick ☐ → ☑ as each check passes. If a check fails, use the fallback and move on. Details per block are in the ADR.

| ☐ | When | Block | Done when | Fallback |
|---|---|---|---|---|
| ☐ | Thu evening | 0. Case printed + device assembled | Both cameras answer **before** the case is closed; boots on the power bank | Temporary camera plate |
| ☐ | 08:00–09:00 | 1. Platform | Reboot → event camera streams with no manual step; kernel 6.12 pinned | Run `rp5_setup_v4l.sh` by hand |
| ☐ | 09:00–10:15 | 2. Power + measurements | 10 min on the power bank, case closed: `vcgencmd get_throttled` = `0x0`; event rates noted; **EVT2.1 vs EVT3 size, zstd ratio, rate cap, biases chosen (ADR-002)** | Wall power; stay on EVT2.1 |
| ☐ | 10:15–12:15 | 3. `evtget` (event recorder) | 10-min walking recording: 0 dropped buffers, CPU < 30%, file decodes | Python recorder |
| | 12:15–12:45 | Lunch | | |
| ☐ | 12:45–14:30 | 4. RGB recorder | 4 images/s at 640×360 with sensor timestamps | C++ `rgbget` with `libcamerasrc` |
| ☐ | 14:30–15:30 | 5. Flash test (pairing) | RGB↔event offset < 10 ms, or a steady value to subtract | Store the offset, correct in the converter |
| ☐ | 15:30–17:00 | 6. JSON converter | One JSON per RGB image; sample sent to Rawan and Jana | Convert on the Mac |
| | 17:00–18:00 | Dinner / buffer | | |
| ☐ | 18:00–19:00 | 7. Start/stop + boot | Power on → ready; Start/Stop from the phone; click times in `run.json` | `record.sh` over SSH |
| ☐ | 19:00–20:00 | 8. Wear it | 30-min walk on the power bank: no drops, no throttling | Shorter walk |
| ☐ | 20:00–21:00 | 9. Hand-off | PRs open; results note to the professor | |

### Saturday, Dec 12 (from 08:00): the dashboard

Goal: the `wearable` dashboard runs on the Pi and records the event camera + RGB, started and stopped from the phone.

| ☐ | When | Block | Done when | Fallback |
|---|---|---|---|---|
| ☐ | 08:00–09:00 | 11. Dashboard on the Pi | `wearable` in a venv on the Pi, service on 8080 + port 80; page opens at `http://<pi>.local` with the Wi-Fi pill | Run `uvicorn` by hand |
| ☐ | 09:00–11:00 | 12. Event camera as a sensor | "Event camera" checkbox; Start/Stop runs `evtget` (new `evt_argv` in `session.py`, routes in `app.py`) | — (core of the day) |
| ☐ | 11:00–12:00 | 13. RGB on the Pi | The RGB sensor runs `rgbget_pi.py` with the same options and file names | Keep Friday's RGB script outside the dashboard |
| | 12:00–12:30 | Lunch | | |
| ☐ | 12:30–14:00 | 14. Live view | Event preview + RGB live view on the page (checkboxes, off by default) | Event preview from `evt_live.py` on port 8000 |
| ☐ | 14:00–15:30 | 15. After Stop | Click times in `run.json`; JSON converter runs; `sync.csv` pairs RGB ↔ event windows; recordings table shows the event rows with size/duration | Convert on the Mac |
| ☐ | 15:30–16:30 | 16. Pi build | Thermal, IMU, ZED and Bluetooth hidden on the Pi (one setting); event camera + RGB on by default | Leave them unticked |
| ☐ | 16:30–17:30 | 17. Full test from the phone | Power bank → boot → dashboard → Start → 10-min walk → Stop → files and JSON present → download | Friday's start/stop page |
| ☐ | 17:30–18:30 | 18. Hand-off | PR on `wearable` (Pi support), README updated, note to the professor | |

## `data/<group>/` (group = Start click time, e.g. `g20261211T091500Z`)

```
run.json                   Start/Stop click times (wall ms + monotonic ns)
evt-<group>/events.raw     raw events (EVT2.1), the original record
evt-<group>/frames.csv     per camera buffer: seq, mono_ns, wall_ms, offset, length, sensor_us
rgb-<group>/rgb_capture_0_<idx>_<ms>.jpg
evt-json-<group>/evt_capture_<idx>_<ms>.json   events per RGB image (made after the run)
sync.csv
```

`<ms>` = wall clock (Unix ms); `t_rel_ms` = ms since the Start click. Don't edit recordings; copy them to analyse.
