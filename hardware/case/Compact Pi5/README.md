# Compact case for the Pi 5

Three printed parts: **body**, **middle frame** and **sensor head**. The head holds the five cameras, the mux and the IMU.

![The head from behind, with the mux (red) and the IMU (blue)](renders/i3_boards_behind.png)

## Print these

| Part | File |
| --- | --- |
| Fit test for the mux and the IMU, **first** | [Compact Sensor Head INSIDE fit test - print ready.stl](<Compact Sensor Head INSIDE fit test - print ready.stl>) |
| Sensor head | [Compact Sensor Head INSIDE - print ready.stl](<Compact Sensor Head INSIDE - print ready.stl>) |
| Middle frame | [Compact Middle Frame - print ready.stl](<Compact Middle Frame - print ready.stl>) |
| Body | [Compact Body - print ready.stl](<Compact Body - print ready.stl>), then [remove its anchor](<Compact Body - after printing.pdf>) |

Head and fit test: flat on the back, 0.2 mm layers, supports off. This version of the head (2026-12-28) is checked in the 3D model but **not
printed yet**; an earlier one was printed and fits the case.

**Screws in the head.** The mux uses 4 × M3 × 6, the IMU uses 4 × M2.5 × 6, and the thermal boards take 12 × M2.5 self-tapping
screws. The thermal clearance check models an 8 mm shank with a simplified profile. The previously listed nominal 14 mm
length is unverified. Check the actual screw, engagement and clearance to nearby parts on a printed head. The RGB camera
uses 4 × M2 × 6 with nuts. Keep mux screw heads at most 2.4 mm high and IMU screw heads at most 2.0 mm high.

The modeled IMU plug clears the Pi by itself and collides with the AI HAT+ 2.

## Rebuild

Run from this directory. Use a new output directory outside the repository.

```sh
work=$(mktemp -d)
python3 -m venv "$work/venv"
"$work/venv/bin/python" -m pip install manifold3d numpy pillow
"$work/venv/bin/python" build_compact.py --output-dir "$work/compact"
```

The primary rebuild checks the body, middle frame, INSIDE head and fit coupons before exporting five STLs. These include
the Pi and port fit coupon (`Compact Fit Test - print ready.stl`) and the INSIDE head coupon for the mux and IMU.
It verifies each staged STL against its model and publishes the directory after every export succeeds.

## Change the head

[`inside_head.py`](inside_head.py) builds the current head. After changing a dimension, use the same environment to rebuild just
the head and its fit coupon, along with the preview pictures.

```sh
"$work/venv/bin/python" inside_head.py --output-dir "$work/head"
```

Both rebuilds check head fit, cable paths, camera views and support-free printability at 0.2 mm layers. The head-only command
also stages the eight images under `renders/` before publishing its output directory.

The numbers are at the top of the script, in millimetres:

| To change | Number |
| --- | --- |
| Play around the mux, the IMU | `MUX_AIR`, `IMU_AIR` |
| Room for the mux's plugs | `PLUG_GAP`, `MAIN_GAP` |
| Depth of the boards (room for their screw heads) | `MUX_BACK`, `IMU_BACK` |
| Place of the IMU | `IMU_C` |
| Thickness of the middle thermal window | `MID_FLOOR` |
| How far down the RGB camera sits | `RGB_DOWN` |
| Range of the event camera's slot | `SLOT_Z` |
| Size of another mux or IMU board | `MUX`, `MUX_HOLES` in `thermal_head.py`; `IMU`, `IMU_HOLES` |

Then print the fit test before the whole head.

## The other files

| File | Use |
| --- | --- |
| `compact_case.py` | Body and middle frame geometry |
| `build_compact.py` | Full rebuild and validation with the INSIDE head |
| `compact_head.py`, `minimal_head.py`, `thermal_head.py` | Older heads. `inside_head.py` uses parts of them, so keep them |
| `print_check.py` | Finds plastic that would print in mid-air |
| `Compact Sensor Head MINIMAL …` | Head with only the event and RGB cameras |
| `Compact Sensor Head THERMAL …`, `Compact Sensor Head - print ready.stl` | Not used. Do not print them |

Why the head looks the way it does: [design notes](../../../docs/superpowers/specs/2026-12-24-thermal-head-design.md).
