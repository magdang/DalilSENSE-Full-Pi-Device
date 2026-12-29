# evtget

Records the GenX320 event camera on the Raspberry Pi 5 (ADR-001, decision 1).

```
make            # build on the Pi
make test       # check the frame parser, plus the recorder's writer on Linux

./evtget -o ~/rec/test1 -s 60                               # 60 s recording
./evtget -o ~/rec/test2 -s 60 --set-format evt3             # switch the camera to EVT3 first (ADR-002)
./evtget -o ~/rec/test3 --view /dev/shm/evtget_view.bin        # until Ctrl+C, with a live picture (the dashboard's way)
./evtget -o ~/rec/test3 --preview /dev/shm/evtget_latest.bin   # until Ctrl+C, with the raw data for evt_live.py
./evtget -o ~/rec/test4 -s 60 --erc 2000000                  # cap at 2 M events/s
python3 check_raw.py ~/rec/test4 --png view.png              # decode, count, picture of 50 ms
```

Camera controls (`v4l2-ctl -d /dev/v4l-subdev2 -l`): `evt_format` 0/1/2 = EVT2/EVT2.1/EVT3; `erc_enable`, `erc_rate` (0–200,000,000, default 10,000,000); biases `bias_fo` 19–50 (34), `bias_hpf` 0–127 (40), `bias_diff_on` 24–78 (25), `bias_diff` 41–51 (51), `bias_diff_off` 19–127 (28), `bias_refr` 0–127 (10). Settings stay until the Pi restarts; every recording saves them in `run.json`.

Run the pinned driver's `rp5_setup_v4l.sh` on the Pi before capture. By default `evtget` requires a unique enabled GenX320 route to `rp1-cfe-csi2_ch0` and reads `evt_format` from the linked sensor. Use `-d /dev/videoN` to select among detected cameras and `-f evt3|evt21|evt2` when you know the event format. A capture node outside the detected route needs both overrides and must provide tightly packed V4L2 GREY data in one plane. Sensor controls, including `--set-format`, require a linked GenX320 sub-device.

**Region of interest:** `--roi X,Y,W,H` makes the camera report only the events inside one window (`X+W` and `Y+H` at most 319); with `--roni` only the events outside it; `--roi off` uses the whole sensor again. The driver keeps the window until the Pi restarts, so the dashboard always sends one or the other. The driver's `roi_set` control is a block of its own kind (a count and up to 18 windows), which `v4l2-ctl` cannot set; `evtget` checks the block's size first and leaves a driver with another layout alone (`roi_status` in `run.json` says what happened). Not yet tried on the camera (written 2026-12-14 from the driver's source, prophesee-ai/linux-sensor-drivers).

**Rate cap:** use `--erc RATE`, not `--ctrl erc_rate=…`. The driver resets the cap when streaming starts and only accepts a new rate together with `erc_enable` while streaming, so `evtget` applies it right after streaming starts.

Live view while recording, two ways:

- `--view FILE` (the dashboard uses this): `evtget` paints the events itself and replaces `FILE` 30 times a second (`--view-fps`). The file is a 32-byte header and then 320 × 320 bytes, one per pixel: 128 = no event, 255 = brightness up, 0 = brightness down. Header, little-endian: `EVV1`, width (2 bytes), height (2), `mono_ns` of the newest camera buffer in the picture (8), events in the picture (4), picture number (4), 8 zero bytes. The reader only has to show it, so the live view costs the same whether the scene is quiet or busy.
- `--preview FILE`: the raw event data since the last update, about 15 times a second; the reader decodes it: `python3 ../event-camera/evt_live.py /dev/shm/evtget_latest.bin 8000 EVT2.1`.

Output in the folder:

| File | Contents |
|---|---|
| `events.raw` | `% …` header lines, then the camera's event data (only the valid part of each buffer) |
| `frames.csv` | per indexed buffer: `seq, mono_ns, wall_ms, offset, length, events, first_sensor_us, last_sensor_us`. When only an index row fits in the queue, it has length and events 0, sensor times −1, and the offset of the next unwritten byte. |
| `run.json` | format, start/stop times, why it stopped, dropped buffers, camera controls, throttling |

`--status FILE` reports progress every second during capture, including when no buffers arrive. After the writer finishes it publishes a final update with `recording` false, `stop_reason` and `exit_code`. The status byte counts measure payload written by the writer. `run.json` reports queued payload and written bytes separately.

With `--no-header`, `check_raw.py` uses the format in `run.json`. For a standalone EVT3 or EVT2.1 RAW file, provide `--format evt3` or `--format evt21`. The checker reports incomplete trailing words and decodes the complete words.

Exit codes are 0 for a clean stop, 1 for a failure, 2 for invalid options, 3 for dropped data, 4 for a missing, ambiguous or busy camera, and 5 for low storage. Capture stops when free space falls below `--min-free-gb` (default 2).

Pi validation still needs a connected GenX320 on the supported kernel and pinned driver. Verify discovery and routing alongside the RGB camera, driver timestamps through an EVT3 wrap, sustained writes to the target storage, and playback in Prophesee's tools. The single-plane and multi-plane V4L2 capture paths need hardware coverage.
