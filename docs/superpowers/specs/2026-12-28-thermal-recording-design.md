# Thermal recording on the Pi 5: short design

**Date:** 2026-12-28 · **Status:** approved by Marco 2026-12-28, with one change: **mux only**, the Jetson's wiring

## Why

The students need thermal, event and RGB data from one wearable. The Jetson already records thermal cameras; the Pi
should do the same, in the same files, so their tools keep working.

## Approaches considered

| Wiring | Trade-off | Result |
|---|---|---|
| **Mux, as on the Jetson** | Same wiring and driver as the working device; needs room for the mux in the head (since 2026-12-28 in `inside_head.py`) | **Chosen by Marco** |
| One I2C bus per camera | Fits the all-inside head (`inside_head.py`), but untested on the Pi | Rejected |
| Both, by a setting | Works with either head, more to build and test | Rejected |

| Recorder | Trade-off | Result |
|---|---|---|
| Jetson's `mlxget` as it is | Nothing to write, but no kernel clock (needed to pair with events), needs OpenCV, serves its own web page | Rejected |
| **Jetson's driver and Melexis code unchanged, in a Pi recorder** | Same readings and files; fits the Pi dashboard like `evtget` and `rgbget_pi` | **Chosen (Claude's call)** |

## What gets built

1. **`tools/mlxget/mlxget_pi`** (C): three MLX90640 behind the TCA9548A mux (`0x70`) on `/dev/i2c-1`, 4 images/s each.
   Files as on the Jetson: `data_capture_<port>_<index>_<ms>.json` (768 temperatures, default) or `color_capture_….tif`.
   Plus `frames.csv` (kernel clock), `run.json`, a status file and a picture for the live view.
2. **Matching:** every RGB image gets the nearest image of each thermal camera in `sync.csv`, with the Jetson's 0.4 s
   correction and column names (`thermal.port<p>_ts_ms`, `_gap_ms`, `_files`), after the columns that exist today.
3. **Dashboard:** "Thermal cameras" tick box, one live row (left, centre, right, turned upright), settings (mux ports left
   to right, file format, rotation), rows in the recordings table.

## Same as the Jetson

Wiring, driver (unchanged files), refresh rate (4 Hz), emissivity 0.95, `Ta - 8`, one time stamp per round, colours
(JET, each camera from its coldest to its warmest pixel), file names and contents, 0.4 s correction, default mux ports
2 = left, 5 = middle, 4 = right.

## Different on purpose

Found in the Jetson's own recordings of 2026-11-19 (3,100 files):

| On the Jetson | On the Pi |
|---|---|
| The first three or four images of every camera are wrong: half the pixels are 0 °C, then −34 to 180 °C | An image is saved only after each half of the sensor was read three times (about 1.5 s after the start); this rule removes every wrong start image in all ten recorded camera runs |
| Some start images contain `nan`, which JSON readers reject | An image with an impossible value (outside −50 to 500 °C) is not saved; it is counted |
| A camera that answers but never finishes an image stops all of them | Each camera gets at most 0.6 s, then the others go on |
| A camera lost during a run stays lost | It is tried again after 5 s, then less often (at most every 60 s) |

## Not included

Three-bus wiring, the IMU, calibration between thermal and RGB.

## Done means

- The tests pass with simulated cameras: the Jetson's unchanged driver talks to a simulated mux.
- Then the folder moves to `cmu-impactlab/DalilSENSE-Full-Pi-Device`: full history plus the uncommitted work; recordings
  stay on the Mac; the old repository is not touched.
- **Open until Marco runs it:** the check with real cameras on the Pi (steps in `tools/mlxget/README.md`).
