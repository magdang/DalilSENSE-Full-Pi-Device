# ADR-002: Reducing the event camera's data size

**Status:** Proposed
**Date:** 2026-12-10
**Deciders:** Marco Savi Casagrande; Eduardo Feo-Flushing (anything that discards events)
**Related:** ADR-001 (Pi 5 event-camera wearable)

## Context

A 10-minute walk was estimated at **≈ 2.6 GB** on the Pi at the measured ~0.5 M events/s, up to **≈ 15 GB** at 3 M events/s. Making the JSON on the Pi as well would add 2.5× more. The Pi's SD card has **~13 GB free**, so a busy walk plus JSON doesn't fit, and downloads take minutes.

Where the size comes from:
- **Format.** The camera currently sends **EVT2.1**: 8-byte words, each holding up to 32 neighbouring events from one row. Our hand-wave data averaged ~1 event per word, so ~8 B/event. With scattered edges the vectors stay almost empty.
- **Event rate.** Every moving edge, flickering light and noisy pixel produces events.
- **JSON.** ~20 B/event as text.

What the camera driver actually offers was checked in Prophesee's driver source (`linux-sensor-drivers`, branch `kernel-6.12`). These are V4L2 controls on the camera's sub-device:

| Control | What it does |
|---|---|
| `evt_format` | **0 = EVT2, 1 = EVT2.1 (default), 2 = EVT3.** Only changeable while not streaming |
| `erc_enable`, `erc_rate` | On-chip **event-rate controller**: caps the event rate by dropping events evenly above the limit |
| `bias_diff_on`, `bias_diff_off` | Contrast thresholds: how big a brightness change makes an event |
| `bias_refr` | Refractory period: how soon a pixel can fire again |
| `bias_hpf`, `bias_fo` | High-pass and low-pass filters: slow drift and fast noise |
| `roi_enable`, `roi_set`, `roi_roni`, `roi_reset`, `pxl_set` | Region of interest: switch parts of the sensor off |

The GenX320 chip also has anti-flicker and noise filters, but **this driver doesn't expose them**, so they aren't options here.

## Decision

Reduce the data **at the camera first, then losslessly on disk, and never make JSON on the Pi**:

1. **Switch the camera to EVT3** (`evt_format=2`). It's lossless: the same events in a denser 16-bit encoding, with no CPU cost on the Pi.
2. **Cap the event rate** with the on-chip controller (`erc_enable=1`, `erc_rate` set from Friday's measurements). This bounds the worst case. It only thins events when the scene exceeds the cap, and every recording logs when that happens.
3. **Tune biases once for noise** (mostly `bias_refr`, `bias_diff_on/off`). Test 3 settings on Friday and keep the one that removes noise and flicker without losing real edges. Record the values in `run.json`.
4. **Compress after Stop** with `zstd` (lossless). It's a single command, adds no risk during recording, and makes the downloads smaller.
5. **JSON only on the Mac,** plus a compact binary copy (`.npz`) for the team's analysis. JSON is made for the windows someone actually needs.

The region of interest stays fully open unless the professor agrees a part of the view is never needed.

## Options considered

### A. EVT3 format ✅
| Dimension | Assessment |
|---|---|
| Size | Estimated **~2× smaller** than EVT2.1 for our sparse data (~4 B/event vs ~8); measure on Friday |
| Loss | None |
| CPU | None on the Pi |
| Work | `evtget` cuts frames at EVT3's 16-bit end marker `0xE019` (the driver README gives the marker for each format); the converter and live view need an EVT3 decoder (~60 lines) |

**Pros:** biggest lossless gain; Prophesee's own default format for this chip; OpenEB reads it. **Cons:** our tools must support a second format; the decoder is a bit more involved (it keeps state between words).

### B. Event-rate cap (ERC) ✅
| Dimension | Assessment |
|---|---|
| Size | Bounds the worst case: e.g. a 1 M events/s cap gives ≤ ~2.5 GB per 10 min in EVT3 |
| Loss | Only above the cap, spread evenly |
| CPU | None |
| Work | One control; units of `erc_rate` must be confirmed |

**Pros:** guarantees the card never overflows. **Cons:** lossy at peaks; set it above the normal walking rate.

### C. Bias tuning ✅ (moderate)
| Dimension | Assessment |
|---|---|
| Size | Unknown; noise and flicker can be a large share indoors. Measure |
| Loss | Noise, by design. Too aggressive loses real edges |
| CPU | None |

**Pros:** removes events nobody wants. **Cons:** changes what the camera "sees"; must be the same setting for every recording of a study.

### D. Lossless compression (`zstd`) ✅
| Dimension | Assessment |
|---|---|
| Size | Unknown on EVT3; estimate 1.2–2×. Measure |
| Loss | None |
| CPU | Seconds per recording after Stop (`zstd` is very fast) |

**Pros:** free win for storage and downloads. **Cons:** files must be decompressed before Prophesee tools open them. Compressing *during* recording is possible later, but adds risk now.

### E. Keep only windows around each RGB image ❌ (for now)
Example: ±25 ms around each image at 4/s keeps 20% of the time, so 5× smaller. **Rejected for now:** it discards the continuous raw data the professor asked for. It could become an option later if the team only ever uses those windows.

### F. Store event images or counts instead of events ❌
**Rejected:** lossy, and the requirement is raw events.

### G. Bigger or faster storage (fallback, not an optimization)
A 64–128 GB A2 card or a USB 3 SSD. It's cheap and removes the space worry, but doesn't shrink downloads.

## Expected effect: 10-minute walk at ~0.5 M events/s

| Step | Size on the Pi | Lossless? |
|---|---|---|
| Today: EVT2.1 | ≈ 2.5 GB | — |
| + EVT3 | ≈ 1.2 GB | yes |
| + `zstd` after Stop | ≈ 0.6–1.0 GB | yes |
| + noise biases | ≈ 0.4–0.8 GB | removes noise |
| Worst case with ERC cap at 1 M events/s (EVT3) | ≤ ≈ 2.5 GB | thins only at peaks |
| JSON | on the Mac only | — |

All reductions after the first row are **estimates** until Friday's test. The EVT2.1 starting point is from one short hand-wave sample.

## Measured on the Pi (2026-12-11, bench, `evtget` 0.1)

| Test | Events | Size | Bytes/event | `zstd -3` |
|---|---|---|---|---|
| Still scene, 10 s, EVT2.1 | 1.40 M (0.14 M/s, sensor noise) | 16.2 MB | 11.6 | — |
| Still scene, 10 s, EVT3 | 1.39 M (same) | 9.4 MB | 6.7 | — |
| Hand waving, 20 s, EVT2.1 | 12.1 M (0.6 M/s) | 106.5 MB | 8.8 | 2.0× → 4.4 B/event |
| Hand waving, 20 s, EVT3 | 34.6 M (1.7 M/s) | 145.9 MB | 4.2 | 1.4× → 3.0 B/event |

- **EVT3 is 1.7× (still) to 2.1× (motion) smaller** than EVT2.1 for the same events. Both files decode to exactly the event count `evtget` reported, with every event inside 320×320 (`check_raw.py`).
- **`zstd` adds 1.4× on EVT3** (2.0× on EVT2.1). EVT3 + `zstd` ≈ 3 bytes per event, **≈ 3× smaller than raw EVT2.1**.
- **Noise floor:** a still scene still produces ~0.14 M events/s with the default biases. That's what bias tuning would target.
- 10-minute walk, EVT3 (+ `zstd`): ≈ 0.56 (≈0.4) GB at the noise floor (still scene: 0.94 MB/s measured), 1.5 (1.1) GB at 0.6 M/s, 4.4 (3.1) GB at 1.7 M/s.

**Decision confirmed:** EVT3 by default; `zstd` after Stop is optional (1.4×). The rate cap and biases still need the walking rate.

## Consequences

- **Easier:** a 10-minute walk takes well under 1–2 GB; several walks fit on the card; downloads take about a minute.
- **Harder:** two event formats in our tools (EVT2.1 for old files, EVT3 from now on); the camera settings become part of each recording and must be logged in `run.json`; bias and rate-cap choices need the professor's OK, since they shape the data.
- **Revisit:** the RGB-window option (E), if the analysis never uses the time between images; compressing during recording, if long sessions need it.

## Action items (fit into Friday, block 2: power + measurements)

1. [ ] Find the camera sub-device and list its controls: `v4l2-ctl --list-devices`, then `v4l2-ctl -d /dev/v4l-subdevN -l`.
2. [ ] Record 60 s of walking with `evt_format=1` (EVT2.1), then 60 s with `evt_format=2` (EVT3), same route. Compare MB/s. Set it with `v4l2-ctl -d /dev/v4l-subdevN --set-ctrl evt_format=2` **before** streaming.
3. [ ] `zstd -3` both files; note the ratios.
4. [ ] Read `erc_rate`'s range and default; set a cap above the walking rate; check it holds in a fast-head-turn test.
5. [ ] Try 3 bias settings (default, +`bias_refr`, +`bias_diff_on/off`) on a still scene and a walk; keep the one with the least noise and clear edges.
6. [ ] `evtget`: support the EVT3 end marker (`0xE019`); write the format, ERC and bias values into `run.json`. Converter + live view: add an EVT3 decoder.
7. [ ] Ask the professor to approve the ERC cap and bias choice (they shape the data).
