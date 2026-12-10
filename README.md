# DalilSENSE-Full-Pi-Device

Everything for the Raspberry Pi 5 wearable (IMPACTLab, DalilSENSE): GenX320 event camera + RGB camera, on a power bank.
Plan and decisions: `docs/ADR-001-pi5-event-camera-wearable.md`. Rules for AI agents: `AGENT.md`.

| Folder | Contents |
|---|---|
| `repos/wearable` | Dashboard + recording (branch `jetson-nov-2026`); tools in `services/` (rgbget, imuget, mlxget, zedget) at their latest `main` |
| `third_party/rpi-sensor-drivers` | Prophesee GenX320 driver (needs kernel ≤ 6.12) |
| `tools/event-camera` | Live event view (`evt_live.py`) + boot service |
| `hardware/case` | 3D case: `Case Body Pi5` (body, middle frame, fit test); its scripts import from `Case Body V3` |
| `docs` | ADR-001 |
| `data` | Recordings, one folder per recording (below) |

## Progress: Friday, Dec 11 (from 08:00)

Tick ☐ → ☑ as each check passes. If a check fails, use the fallback and move on. Details per block are in the ADR.

| ☐ | When | Block | Done when | Fallback |
|---|---|---|---|---|
| ☐ | Thu evening | 0. Case printed + device assembled | Both cameras answer **before** the case is closed; boots on the power bank | Temporary camera plate |
| ☐ | 08:00–09:00 | 1. Platform | Reboot → event camera streams with no manual step; kernel 6.12 pinned | Run `rp5_setup_v4l.sh` by hand |
| ☐ | 09:00–09:45 | 2. Power + measurements | 10 min on the power bank, case closed: `vcgencmd get_throttled` = `0x0`; event rates and camera controls noted | Wall power; cap the event rate |
| ☐ | 09:45–12:15 | 3. `evtget` (event recorder) | 10-min walking recording: 0 dropped buffers, CPU < 30%, file decodes | Python recorder |
| | 12:15–12:45 | Lunch | | |
| ☐ | 12:45–14:30 | 4. RGB recorder | 4 images/s at 640×360 with sensor timestamps | C++ `rgbget` with `libcamerasrc` |
| ☐ | 14:30–15:30 | 5. Flash test (pairing) | RGB↔event offset < 10 ms, or a steady value to subtract | Store the offset, correct in the converter |
| ☐ | 15:30–17:00 | 6. JSON converter | One JSON per RGB image; sample sent to Rawan and Jana | Convert on the Mac |
| | 17:00–18:00 | Dinner / buffer | | |
| ☐ | 18:00–19:00 | 7. Start/stop + boot | Power on → ready; Start/Stop from the phone; click times in `run.json` | `record.sh` over SSH |
| ☐ | 19:00–20:00 | 8. Wear it | 30-min walk on the power bank: no drops, no throttling | Shorter walk |
| ☐ | 20:00–21:00 | 9. Hand-off | PRs open; results note to the professor | |
| ☐ | stretch | 10. Dashboard | Event camera in the `wearable` dashboard | Next week |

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
