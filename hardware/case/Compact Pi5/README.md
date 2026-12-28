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

**Screws in the head:** mux 4 × M3 × 6, IMU 4 × M2.5 × 6, thermal boards 12 × M2.5 (up to 14 mm long), all self-tapping; RGB camera 4 × M2 × 6 with
nuts. Screw heads of the mux at most 2.4 mm high, of the IMU at most 2.0.

## Change the head

The head is not drawn by hand: [`inside_head.py`](inside_head.py) builds it. Change a number there and run it again. Don't edit the STL files, the
script overwrites them.

```sh
python3 -m venv .venv
.venv/bin/pip install manifold3d numpy pillow
.venv/bin/python inside_head.py
```

It takes a few seconds, checks the new head, and writes both STL files and the pictures `renders/i1` to `i8`. If parts collide, a camera's view is
blocked, a cable has no way through or something would print in mid-air, it stops, says what is wrong, and leaves the head's STL files as they were.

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
| `compact_case.py`, `build_compact.py` | Body and middle frame |
| `compact_head.py`, `minimal_head.py`, `thermal_head.py` | Older heads. `inside_head.py` uses parts of them, so keep them |
| `print_check.py` | Finds plastic that would print in mid-air |
| `Compact Sensor Head MINIMAL …` | Head with only the event and RGB cameras |
| `Compact Sensor Head THERMAL …`, `Compact Sensor Head - print ready.stl` | Not used. Do not print them |

Why the head looks the way it does: [design notes](../../../docs/superpowers/specs/2026-12-24-thermal-head-design.md).
