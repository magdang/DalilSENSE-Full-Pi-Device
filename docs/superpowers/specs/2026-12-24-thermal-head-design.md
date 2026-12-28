# Thermal sensor head for the compact Pi 5 case: short design

**Date:** 2026-12-24 · **Status:** approved by Marco 2026-12-24; side angle then changed to 20° at Marco's request; event camera mount changed 2026-12-26 (last section)

## Why

The students training the neural net need thermal data next to the event and RGB data, from one wearable. The head on
the device today (`Compact Sensor Head MINIMAL`) holds only the event and RGB cameras.

## What gets built

One new printed head, plus a small cover, for the existing compact case. From top to bottom, as worn:

1. RGB and event cameras side by side, lenses level.
2. A thermal dome with three MLX90640 cameras: left, centre and right, 20° apart, so that together they see what the RGB camera sees.
3. Inside the dome, behind the cameras: the SparkFun Qwiic mux. The cover closes the part of the dome below the case.

**Not changing:** case body, middle frame, event camera mount, RGB hole spacing, corner screw positions.
**Not included:** the thermal recording software, a five-camera version, an IMU.

## Approaches considered

| Mux position | Trade-off | Result |
|---|---|---|
| Bracket on the USB side | Simple, but 13 mm wider, exposed cables, blocks the ports | Rejected by Marco |
| **Inside the dome** | Protected, ports free; dome about 10 mm wider | **Chosen by Marco**, as on the Jetson head |

### Side angle

Marco asked for the thermal cameras to catch the same view as the RGB camera (66° × 52.3°). Share of the RGB picture
seen by at least one thermal camera, with 35° × 55° lenses mounted long side upright and the real lens positions:

| Side angle | Thermal span | at 1 m | at 2 m | at 5 m | thermal pixels inside the RGB picture |
|---|---|---|---|---|---|
| 16° | 67° | 97.7 % | 99.8 % | 100 % | 91 % |
| **20° (chosen)** | 75° | 98.3 % | 99.8 % | 100 % | 83 % |
| 36° (first draft) | 107° | 89.3 % | 93.5 % | 95.7 % | 55 % |

16° just reaches the edges; 20° keeps a margin for the RGB camera's ±3° tolerance. At 36° a gap opens between the
thermal views, inside the RGB picture. Very close (0.5 m) the coverage is 92 %, because the thermal cameras sit lower.

## Dimensions (mm)

| Item | Value | Source |
|---|---|---|
| Event camera mount | identical to the current head, 10.55 higher | compared with the current STL's script |
| RGB camera holes | spacing 21 × 12.5 (unchanged); **diameter 2.4, was 1.7** | requested by Marco; board holes are 2.2 |
| RGB screws | M2 × 6 through the board, M2 nut in a pocket at the back (4.3 across flats, 2.6 deep) | Claude's choice |
| RGB ribbon | exits downward, as on the real device | device photo |
| Corner holes | 3.4, for M3, unchanged | current head |
| Thermal boards | 25.4 × 17.8, holes 20.32 × 12.7 | Adafruit drawing, cited in `compact_head.py` |
| Mux | 54.61 × 35.56, holes 49.53 × 30.48 | SparkFun board file, v1.1 |
| Dome | three facets 20° apart; 40.7 long, reaches 26.4 below the case | model |
| Whole device | 109.6 wide, 124.0 tall with the hook, 86.2 deep | draft model |

The RGB and event cameras cannot move higher: the posts on the back of the event camera would hit the middle frame.

## Checked in the draft model

- No collision with the body, middle frame, Pi or AI HAT+ 2.
- All five cameras see freely, with the 55° thermal lens.
- The head is one connected piece.

## To confirm before the final print

1. Mux thickness with connectors (assumed 4.6) and plug space (assumed 7.5).
2. Thermal lens version: the 55° camera is about 16 mm from front to back.
3. The narrower 75° thermal span (107° before), with the students, if they mix this with Jetson data.
4. The adapter's real size (assumed: knob 20 mm across, 25 mm from the wall to the tip of its two fingers; 31 mm is free).
5. The head prints flat on its back and needs supports inside the dome; the open back lets them come out.

## Parts needed

4 × M2 × 6 screws and nuts (RGB), 12 × M2.5 self-tapping screws (thermal), 2 × M3 × 6 and 2 × M3 × 8 self-tapping screws (mux; the longer two also hold the cover), the GoPro-to-1/4" adapter already in use,
3 short Qwiic cables (about 50 mm), 1 Qwiic-to-female-jumper cable to the Pi.

## Done means

- The build script writes print-ready STL files for the head and cover, and repeats the checks above with zero collisions.
- A small test print (RGB mount, one thermal facet, mux corner) fits the real parts before the full head is printed.
- The files sit beside the current head, which stays as it is.

## Change 2026-12-26: the event camera is held by the GoPro-to-1/4" adapter

Marco wants to keep the adapter he uses today (tightened by hand). It did not fit the 8 mm between the camera's wall
and the dome. Of five designs he chose "half and half"; the dome keeps its shape, with the mux inside, as on the Jetson.

| Item | Before | Now |
|---|---|---|
| Event camera | level with the RGB camera | 14 mm higher (10 + 4 spare, asked by Marco) and 5 mm further out (its rear posts pass above the plate); top 7.6 mm above the case's upper edge |
| Dome and mux | 26.4 mm below the case | 9 mm lower: 35.4 mm below the case |
| Wall to dome | 8 mm | 31 mm, for the adapter (25 mm assumed); a low roof closes the gap under it |
| Mux board | 1.0 mm above the plate's underside | 2.2 mm, so its upper screw heads clear the frame ring |
| Whole device | 109.6 × 124.0 × 86.2 | 109.6 × 133.0 × 89.0 |
| RGB picture seen by a thermal camera | 92.5 / 98.3 / 99.8 / 100 % at 0.5 / 1 / 2 / 5 m | 90.6 / 97.7 / 99.6 / 100 % |

The model's checks pass: no collisions (31 parts, the adapter at both ends of its slot included) and all five cameras see freely.
The "Dimensions" and "Checked" sections above describe the first version where they differ from this table.

## Decision 2026-12-28: the head with the mux

Marco chose the mux for the thermal cameras, wired as on the Jetson. So the head to print is `thermal_head.py` (dome on top, mux
inside), not the all-inside head below, which has no room for the mux.

## Change 2026-12-26 (later): all-inside head, chosen by Marco

Marco asked for the thermal, AI and event cameras all inside the case's outline, with a closed back. Script:
`hardware/case/Compact Pi5/inside_head.py`; print file: `Compact Sensor Head INSIDE - print ready.stl`.
The versions above (133 mm, and the dome on top in `thermal_head.py`, 118 mm) are not printed.

| Item | Value |
|---|---|
| Event camera | top right as seen from the front; camera, wall and adapter take 66.5 of the 70.1 mm; 5 mm further out so its rear posts pass over the plate |
| Thermal dome | top left; same three cameras 20° apart; facets 20.6 mm wide (23.6 before), 1.0 mm of plastic each side of the boards |
| AI camera | under the dome, connector edge up (picture turned 180°: flip it in software) |
| Lenses | event to AI: 45.7 mm sideways, 36.6 mm up/down |
| Back plate | closed, 1.2 mm between the 2.4 mm rails; two slots, one for each ribbon |
| Size | sensors and adapter 89.4 × 66.5 mm inside the 96.5 × 70.1 mm plate; 40.4 mm out; head 26.5 cm³ |
| RGB picture seen by a thermal camera | 95.6 / 99.1 / 100 / 100 % at 0.5 / 1 / 2 / 5 m |

Checked in the model: no collisions (21 parts), all five cameras see freely (tightest: left thermal camera, 42° free, 32° needed).

**No mux.** The SparkFun mux (54.6 × 35.6 mm) fits neither the narrower dome nor the back of the plate (the ribbons are
in its way). The three thermal cameras go to three I2C buses on the Pi 5's header: `dtoverlay=i2c1-pi5` (GPIO 2/3),
`i2c2-pi5` (GPIO 4/5), `i2c3-pi5,pins_22_23` (GPIO 22/23), each with `baudrate=400000` (official overlay README).

Open before this head is useful:
1. The three buses are not tested on the Pi (kernel 6.12, AI HAT+ 2 fitted, pull-ups only on GPIO 2/3).
2. `mlxget` opens `/dev/i2c-1` and selects a mux channel; it must read one bus per camera instead.
3. Twelve jumper wires on the header instead of one 4-pin plug: not checked against the 4.5 mm behind the HAT.
4. The closed back plate also closes the air path through the head; the Pi's temperature is not checked.
