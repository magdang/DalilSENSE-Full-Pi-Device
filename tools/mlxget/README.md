# mlxget (Pi)

Records MLX90640 thermal cameras behind a TCA9548A mux on the Raspberry Pi 5 using the Jetson's file formats.
The Melexis API in `jetson/` comes from `cmu-impactlab/mlxget` (commit `9fb61af`). The Pi bus driver adds
advisory locking and a nonblocking check for new sensor data.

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
| `data_capture_<port>_<index>_<ms>.json` | Jetson layout with `mux_port`, `frame_index`, `timestamp`, `unix_time`, `unix_time_ms`, `avg`, and a flat, row-major `data` array of 768 temperatures in °C |
| `color_capture_<port>_<index>_<ms>.tif` | instead of the JSON with `--format tif`: 32 × 24 display colors, no temperatures |
| `frames.csv` | per image: `idx, port, mono_ns, wall_ms, min_c, max_c, avg_c, sensor_c, file` |
| `run.json` | camera counts and read errors, recording clocks, `stop_reason`, and `timestamp_basis` |

`mono_ns` (monotonic nanoseconds) and `wall_ms` (Unix milliseconds) are sampled after each camera's own read.
The filename's `<ms>` and the JSON's `unix_time_ms` match that row's `wall_ms`. The TIFF DateTime tag uses the
same sample in local time. `run.json` identifies the timestamp basis as `per_camera_after_read`.
The Pi's exposure-to-read delay has yet to be calibrated.

Each image is renamed into place after its temporary file has been written and closed successfully. If the
CSV append fails, the recorder rolls back the partial row and removes that image. These steps handle reported
write errors. An abrupt process or power loss between the two operations can still leave an unindexed image.

| Exit code | Meaning |
|---|---|
| 0 | Clean stop, including Ctrl-C or SIGTERM |
| 1 | Operational failure, such as a busy bus at startup or a write error |
| 2 | Invalid arguments |
| 3 | Images dropped because the writer queue filled |
| 4 | No usable camera at startup, or all selected cameras lost during recording |
| 5 | Free space below `--min-free-gb`, out of space, or disk quota exceeded |

When all selected cameras are lost during recording, queued images are finalized, `run.json` records
`all thermal cameras lost`, and `--status` reports the same error with mode `off`. A live preview that loses
all cameras keeps trying to reconnect.

## Different from the Jetson, on purpose

- **No wrong start images.** In the Jetson's recordings the first three or four images of every camera are wrong (half the pixels
  0 °C, then −34 to 180 °C, some `nan`). Here an image counts only after each half of the sensor was read three times, so a
  recording's first thermal image comes about 1.5 s after Start.
- **Impossible values are not saved.** An image with a value outside −50 to 500 °C, or not a number, is skipped and counted.
- **A stuck or lost camera does not stop the others.** It is left out and tried again after 5 s, then less often (at most every 60 s).
  A port that answers but has no new frame yields its turn immediately. Mux selection and its associated I²C
  transfer are protected by a checked advisory lock. Userspace deadlines bound lock waits and sequences of transfers.
  A transfer already inside the kernel depends on the adapter's timeout.
- **Pixels the sensor itself lists as broken** are filled from their neighbours (Melexis' own function).

## Live view file (`--view FILE`)

Replaced when new images or camera states are available, with updates spaced at least 225 ms apart during capture.
The little-endian header contains `THV1`, camera count (2 bytes), width 32 (2), height 24 (2), reserved (2),
`mono_ns` (8), picture number (4), and 8 reserved bytes. Each camera contains its port (1), state
(1 byte: 0 absent, 1 image available, 2 waiting for an image), reserved (2), min and max (two float32 values),
and 32 × 24 × 3 RGB bytes. A state-only update keeps the previous picture number and timestamp. A fresh
image uses the newest included camera's read timestamp and advances the picture number. The timestamp starts
at the capture start time. Temperature and RGB fields are zero when the camera has no usable image.
Images use the Jetson's OpenCV JET colors scaled from each image's coldest to warmest pixel.

`--status` writes JSON with `mode`, `t_wall_ms`, and an optional `error`. While running it includes `fps`,
`format`, `saved`, `dropped`, `mb_written`, `not_plausible`, `ports_with_a_camera`, and `cameras`.
Each camera reports its `port`, `state`, and `read_errors`. Only cameras in state `ok` report `min_c` and
`max_c`. The rate counts preview updates containing new camera images, even if `--view` is omitted.
