# Specifications

The details behind the [README](../README.md). Decisions: [ADR-001, the plan](ADR-001-pi5-event-camera-wearable.md) and
[ADR-002, data size](ADR-002-event-data-size.md).

## Device

| | |
|---|---|
| Computer | Raspberry Pi 5 with Active Cooler; the AI HAT+ 2 (Hailo-10H, on 16 mm spacers) is not fitted for now; kernel 6.12 (the GenX320 driver needs ≤ 6.12) |
| Event camera | Prophesee GenX320, 320 × 320 pixels; EVT3 by default (EVT2.1 and EVT2 selectable); on-chip rate cap, six biases, region of interest |
| RGB camera | Raspberry Pi AI Camera (IMX500): 1–30 images/s saved, evenly spaced (default 4); 507 × 380, 1014 × 760 (default) or 2028 × 1520; JPG or PNG; object detection on the camera's own chip (off by default) |
| Thermal cameras | 3 × MLX90640 (32 × 24 pixels), 20° apart, behind a TCA9548A mux on I2C 1; 4 images/s each; temperatures as JSON (default) or color TIFF |
| Sync | All recorders stamp their data on the same kernel clock (CLOCK_MONOTONIC); one `sync.csv` per recording |
| Data size | EVT3 ≈ 4.2 bytes/event in motion (≈ 3 with `zstd`). A 10-minute walk ≈ 0.6 GB for a still scene, ≈ 1.5 GB at 0.6 M events/s (measured 2026-12-11, ADR-002) |
| Live view | Event 30 frames/s, RGB 28 frames/s over Wi-Fi (measured 2026-12-13); thermal 4 images/s |
| Power | USB-C power bank, 5 V. The Pi 5 asks for 5 V / 5 A; 3 A banks work but limit USB current |
| Mounting | Compact case on the chest harness hook, USB-C socket facing down |

## Case

Two versions, each three printed parts: a body, a snap-on middle frame and a sensor head.

| Folder in `hardware/case` | Size | |
|---|---|---|
| `Compact Pi5` | 97 × 70.5 mm | The one in use. The head is `inside_head.py`: all five cameras, the mux and the IMU inside the case's outline; it prints without supports. `thermal_head.py` is an older design, not used |
| `Case Body Pi5` | 115 × 100 mm | The first, larger case; its scripts import from `Case Body V3` |

## Files of a recording

`data/<group>/`, where group = the time of the Start click, e.g. `g20261214T165552`.

```
run.json                   Start/Stop click times (wall ms + monotonic ns) and all settings
evt-<group>/events.raw     raw events (EVT3 by default), the original record
evt-<group>/frames.csv     per camera buffer: seq, mono_ns, wall_ms, offset, length, sensor_us
rgb-<group>/rgb_capture_0_<idx>_<ms>.jpg
thermal-<group>/data_capture_<port>_<idx>_<ms>.json   768 temperatures (Jetson format), 4 per second and camera
evt-json-<group>/evt_capture_<idx>_<ms>.json   events per RGB image (planned, not written yet)
sync-<group>/sync.csv      one row per RGB image: the event buffer and thermal images nearest in time (Jetson format, written after Stop)
```

`<ms>` = wall clock (Unix ms). Don't edit recordings; copy them to analyse.

## Not done yet

- Thermal cameras: first check on the Pi ([steps](../tools/mlxget/README.md)); the head was printed once, its new version (middle window, mux, IMU) not yet.
- The IMU (Adafruit 9-DOF) has a place in the head, but the Pi does not record it yet.
- The 10-minute walking test on the power bank.
- The flash test for the time offset between RGB and events, and the calibration between the two cameras.
- The converter from events to JSON/HDF5.
- The Active Cooler's fan reads 0 rpm even when driven (`dtparam=cooling_fan=on` is set): check its cable.
