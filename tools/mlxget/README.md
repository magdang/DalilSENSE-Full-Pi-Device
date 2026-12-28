# mlxget (Pi)

Records the three MLX90640 thermal cameras behind a TCA9548A mux on the Raspberry Pi 5: the Jetson's wiring, driver and
files. The driver and Melexis code in `jetson/` are unchanged copies from `cmu-impactlab/mlxget` (commit `9fb61af`);
`mlxget_pi.c` around them is new. Design: `docs/superpowers/specs/2026-12-28-thermal-recording-design.md`.

**Not yet run on the Pi with real cameras** (written 2026-12-28, tested with simulated ones). The check is below.

```
make                                      # build on the Pi (only gcc and make needed)
make test                                 # tests with simulated mux and cameras (also works on the Mac)

./mlxget_pi --probe                       # which mux ports have a camera?
./mlxget_pi -o ~/rec/test1 -s 60          # 60 s recording from ports 2, 5, 4 (left, centre, right)
./mlxget_pi -o ~/rec/test2 --ports 0,1,2  # other ports, from left to right; until Ctrl-C
```

The dashboard does this by itself once `mlxget_pi` is built: tick "Thermal cameras", set the ports under "Show settings".

## Wiring

Power off first. One cable from the Pi to the mux's main socket, one from a numbered mux socket to each camera.

| Mux | Qwiic wire | Pi header |
|---|---|---|
| 3.3 V | red | pin 1 |
| GND | black | pin 6 |
| SDA | blue | pin 3 (GPIO 2) |
| SCL | yellow | pin 5 (GPIO 3) |

With the AI HAT+ 2 fitted, use the same pins on top of the HAT. The mux must be at `0x70` (no address jumper changed); every
camera is at `0x33`. In the head (`hardware/case/Compact Pi5/inside_head.py`) the
mux has room for plugs on **one long edge**: sockets 0 to 3, three for the thermal cameras and one for the IMU. So the ports are
not the default 2, 5, 4: set yours on the page, for example `0,1,2`.

## Check on the Pi (about 10 minutes)

1. In `/boot/firmware/config.txt` set `dtparam=i2c_arm=on,i2c_arm_baudrate=400000`, then shut down, wire, power on. Without
   the speed the bus runs at 100 kHz and three cameras reach only about 2 images/s.
2. `ls /dev/i2c-1` shows the bus.
3. In `~/tools/mlxget`: `make`, then `./mlxget_pi --probe`. **Pass:** three ports say `camera`.
4. `sudo systemctl restart dalil-dashboard`, open the page, set "Mux ports, left to right".
   **Pass:** a hand moved from left to right crosses the pictures from left to right, and up is up. If not, change the order of
   the ports or the "Live view rotation" (the default, 90°, is a guess from the head's drawing).
5. Record a minute with all cameras. **Pass:** the page shows about 4.0 images/s per camera and 0 dropped; the table says
   `done`; `sync.csv` has `thermal.port…` columns.

## Files

| File | Contents |
|---|---|
| `data_capture_<port>_<index>_<ms>.json` | 768 temperatures in °C, 24 rows of 32, byte for byte the Jetson's layout |
| `color_capture_<port>_<index>_<ms>.tif` | instead of the JSON with `--format tif`: 32 × 24 display colors, no temperatures |
| `frames.csv` | per image: `idx, port, mono_ns, wall_ms, min_c, max_c, avg_c, sensor_c, file` |
| `run.json` | cameras, images saved, read errors, why it stopped, clocks |

`<ms>` is when the round's last camera was read, one stamp for all cameras, as on the Jetson. The scene is about 0.4 s
older (measured on the Jetson, 2026-11-19); `sync.csv` corrects that, the files keep the stamp.

Exit code: 0 clean, 2 wrong options, 3 images dropped (disk too slow), 4 no camera (the reason is in `--status` and the log).

## Different from the Jetson, on purpose

- **No wrong start images.** In the Jetson's recordings the first three or four images of every camera are wrong (half the pixels
  0 °C, then −34 to 180 °C, some `nan`). Here an image counts only after each half of the sensor was read three times, so a
  recording's first thermal image comes about 1.5 s after Start.
- **Impossible values are not saved.** An image with a value outside −50 to 500 °C, or not a number, is skipped and counted.
- **A stuck or lost camera does not stop the others.** It is left out and tried again after 5 s, then less often (at most every 60 s).
- **Pixels the sensor itself lists as broken** are filled from their neighbours (Melexis' own function).

## Live view file (`--view FILE`)

Replaced after every round. Little-endian: `THV1`, cameras (2 bytes), 32 (2), 24 (2), 0 (2), `mono_ns` (8), picture number (4),
8 zero bytes; then per camera: port (1), state (1: 0 no camera, 1 image, 2 no image this time), 0 (2), lowest and highest
temperature (4 + 4, float), 32 × 24 × 3 bytes RGB. The colors are the Jetson's: OpenCV's JET, each image from its coldest to its
warmest pixel.
