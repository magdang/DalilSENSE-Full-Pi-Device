# Specifications

The details behind the [README](../README.md). Decisions: [ADR-001, the plan](ADR-001-pi5-event-camera-wearable.md) and
[ADR-002, data size](ADR-002-event-data-size.md).

## Device

| | |
|---|---|
| Computer | Raspberry Pi 5 with Active Cooler; the AI HAT+ 2 is not fitted. The pinned GenX320 driver targets kernel 6.12. |
| Event camera | Prophesee GenX320, 320 × 320 pixels; EVT3 by default (EVT2.1 and EVT2 selectable); on-chip rate cap, six biases, region of interest |
| RGB camera | Raspberry Pi AI Camera (IMX500): 1–30 images/s saved, evenly spaced (default 4); 507 × 380, 1014 × 760 (default) or 2028 × 1520; JPG or PNG; object detection on the camera's own chip (off by default) |
| Thermal cameras | 3 × MLX90640 (32 × 24 pixels), 20° apart, behind a TCA9548A mux on I2C 1; 4 images/s each; temperatures as JSON (default) or color TIFF |
| Sync | Match by `CLOCK_MONOTONIC` when available, otherwise by wall clock for older files. `sync.csv` is written for recordings with RGB frames. |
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
rgb-<group>/detections.csv                  same-frame object detections when a model is selected
rgb-<group>/annotated/rgb_capture_0_<idx>_<ms>.jpg   optional RGB copy with boxes
rgb-<group>/annotated/frames.csv            links copies to the clean capture and records inference availability
thermal-<group>/data_capture_<port>_<idx>_<ms>.json   768 temperatures (Jetson format), 4 per second and camera
evt-json-<group>/evt_capture_<idx>_<ms>.json   events per RGB image (planned, not written yet)
sync-<group>/sync.csv      one row per RGB image: the event buffer and thermal images nearest in time (Jetson format, written after Stop)
```

`<ms>` = wall clock (Unix ms). Don't edit recordings; copy them to analyse.

Thermal frame times are stamped after each camera read. They do not include a calibrated exposure offset for this Pi. Older thermal runs stamped an entire round together and retain the previous 400 ms Jetson correction.

To save both RGB versions, select an AI Camera model in **Camera settings → RGB camera** and leave **Save annotated frames** enabled. The clean sequence remains the sync reference. **Show detections in the live view** only changes the preview.

## Deployment acceptance

Follow [Set up a new Pi](../README.md#quick-start) using the release handoff's DalilSENSE revision. For GenX320, record the Pi OS image, full running 6.12 kernel ABI, and matching header package used to build the pinned driver. After reboot, verify the actual CSI connector and event capture node, AI Camera enumeration and capture, and every fitted thermal mux port with its physical view order.

On the bench, check single-sensor and combined recordings, service restart and shutdown during capture, a sustained recording on the intended storage, and preview and TAR download in physical iPhone/iPad Safari. Inspect the archive for each selected stream and its settings, and for RGB-anchored sync when RGB frames were saved. Thermal throughput and exposure-to-read timing still need physical measurement.

## Not done yet

- Thermal cameras: first check on the Pi ([steps](../tools/mlxget/README.md)); the head was printed once, its new version (middle window, mux, IMU) not yet.
- The IMU (Adafruit 9-DOF) is found on the Pi, but its recording has only been tested with simulated samples. It is not in `sync.csv`: match it by `mono_ns`.
- The 10-minute walking test on the power bank.
- The flash test for the time offset between RGB and events, and the calibration between the two cameras.
- The converter from events to JSON/HDF5.
- The Active Cooler's fan reads 0 rpm even when driven (`dtparam=cooling_fan=on` is set): check its cable.
