# evtget

Records the GenX320 event camera on the Raspberry Pi 5 (ADR-001, decision 1).

```
make            # build on the Pi
make test       # check the frame parser (also works on the Mac)

./evtget -o ~/rec/test1 -s 60                               # 60 s recording
./evtget -o ~/rec/test2 -s 60 --set-format evt3             # switch the camera to EVT3 first (ADR-002)
./evtget -o ~/rec/test3 --view /dev/shm/evtget_view.bin        # until Ctrl+C, with a live picture (the dashboard's way)
./evtget -o ~/rec/test3 --preview /dev/shm/evtget_latest.bin   # until Ctrl+C, with the raw data for evt_live.py
./evtget -o ~/rec/test4 -s 60 --erc 2000000                  # cap at 2 M events/s
python3 check_raw.py ~/rec/test4 --png view.png              # decode, count, picture of 50 ms
```

Camera controls (`v4l2-ctl -d /dev/v4l-subdev2 -l`): `evt_format` 0/1/2 = EVT2/EVT2.1/EVT3; `erc_enable`, `erc_rate` (0–200,000,000, default 10,000,000); biases `bias_fo` 19–50 (34), `bias_hpf` 0–127 (40), `bias_diff_on` 24–78 (25), `bias_diff` 41–51 (51), `bias_diff_off` 19–127 (28), `bias_refr` 0–127 (10). Settings stay until the Pi restarts; every recording saves them in `run.json`.

**Region of interest:** `--roi X,Y,W,H` makes the camera report only the events inside one window (`X+W` and `Y+H` at most 319); with `--roni` only the events outside it; `--roi off` uses the whole sensor again. The driver keeps the window until the Pi restarts, so the dashboard always sends one or the other. The driver's `roi_set` control is a block of its own kind (a count and up to 18 windows), which `v4l2-ctl` cannot set; `evtget` checks the block's size first and leaves a driver with another layout alone (`roi_status` in `run.json` says what happened). Not yet tried on the camera (written 2026-12-14 from the driver's source, prophesee-ai/linux-sensor-drivers).

**Rate cap:** use `--erc RATE`, not `--ctrl erc_rate=…`. The driver resets the cap when streaming starts and only accepts a new rate together with `erc_enable` while streaming, so `evtget` applies it right after streaming starts.

Live view while recording, two ways:

- `--view FILE` (the dashboard uses this): `evtget` paints the events itself and replaces `FILE` 30 times a second (`--view-fps`). The file is a 32-byte header and then 320 × 320 bytes, one per pixel: 128 = no event, 255 = brightness up, 0 = brightness down. Header, little-endian: `EVV1`, width (2 bytes), height (2), `mono_ns` of the newest camera buffer in the picture (8), events in the picture (4), picture number (4), 8 zero bytes. The reader only has to show it, so the live view costs the same whether the scene is quiet or busy.
- `--preview FILE`: the raw event data since the last update, about 15 times a second; the reader decodes it: `python3 ../event-camera/evt_live.py /dev/shm/evtget_latest.bin 8000 EVT2.1`.

Output in the folder:

| File | Contents |
|---|---|
| `events.raw` | `% …` header lines, then the camera's event data (only the valid part of each buffer) |
| `frames.csv` | per buffer: `seq, mono_ns, wall_ms, offset, length, events, first_sensor_us, last_sensor_us` |
| `run.json` | format, start/stop times, why it stopped, dropped buffers, camera controls, throttling |

Exit code 0 = clean; 3 = something was dropped (see `run.json`). It stops by itself when free disk space falls below `--min-free-gb` (default 2).

Not yet verified on the camera: the multi-plane path, that Prophesee's tools accept the header, and EVT3.
