# DalilSENSE Pi

**Original work by Marco Casagrande at CMU ImpactLab.** This repository is based on his [original DalilSENSE-Full-Pi-Device repository](https://github.com/cmu-impactlab/DalilSENSE-Full-Pi-Device). It preserves the original commit history and adds recording, verification, and deployment improvements.

**A chest-worn recorder that captures event, RGB and thermal camera data on one clock.** Start it from your phone, walk, download. [Use it](#quick-start).

<p align="center">
  <a href="https://youtu.be/PWtL8BNmdjY"><img src="docs/images/hero.gif" width="640" alt="Animation: the parts of the wearable fly together, one caption at a time"></a><br>
  <em><a href="https://youtu.be/PWtL8BNmdjY">Watch the video (57 seconds)</a>. It shows the device before the thermal cameras.</em>
</p>

Part of DalilSENSE at ImpactLab: wearable sensing that helps blind and low-vision people know what is around them. The thermal cameras are the newest part and have not run on the device yet.

## How it works

| 1. Wear it | 2. Press Start on your phone | 3. Download the recording |
| --- | --- | --- |
| ![The device held in a hand, its two cameras in front](docs/images/step-wear.jpg) | ![The dashboard: sensors, Start button and live views](docs/images/step-record.jpg) | ![The dashboard's list of recordings](docs/images/step-download.jpg) |
| A Raspberry Pi 5 in a printed case, on a chest harness, powered by a USB-C power bank. | The Pi serves a web page with live views and camera settings. | One TAR per recording, with a time-alignment table when RGB frames were saved. |

## What it records

| Camera | You get | Looks like |
| --- | --- | --- |
| **Event**<br>Prophesee GenX320 | Every change in brightness, as it happens | <img src="docs/images/sensor-event.jpg" width="160" alt="Red and blue points outlining a waving hand"> |
| **RGB**<br>Raspberry Pi AI Camera | 4 color images per second (1 to 30) | <img src="docs/images/sensor-rgb.jpg" width="200" alt="A hand in front of an office"> |
| **Thermal**<br>3 × MLX90640 | 4 images per second from each, 32 × 24 temperatures | <img src="docs/images/sensor-thermal.jpg" width="200" alt="Drawing of the head: three thermal cameras above the other two"><br><sub>Drawing. Tested with simulated cameras only: not yet on the device</sub> |

After recording RGB, `sync.csv` lists the nearest saved event buffer and thermal images for every RGB image. A matching timestamp does not establish that the sensors exposed at the same instant.

## Quick start

1. Connect the power bank and wait for the Pi to start.
2. On the same trusted Wi-Fi, open **`http://<hostname>.local`** for your Pi (for example, `http://ershadpi.local`) or use its IP address.
3. Tick the fitted cameras and press **Start recording**.
4. Press **Stop recording**, wait for saving to finish, then choose **Download**.

Leave the Pi powered while the dashboard says **Saving**. The wait can be longer after a large event capture or on slow storage. A normal Stop or service shutdown waits for the recorders to finish writing.

<details>
<summary>Set up a new Pi</summary>

Use Raspberry Pi OS on a Pi 5. The supplied service uses an account named `pi` with `/home/pi` as its home. Run the shell steps while logged in as that user. This procedure still needs a clean-image test on a physical Pi.

**1. Stage the tools from the exact release.**

Use the [deployment bundle](docs/pi-deployment.md) and start in its verified, extracted directory. Alternatively, check out the release tag or commit from the handoff in a Git checkout and start there. Do not copy the tools over an existing installation.

```sh
RELEASE_DIR=$PWD
test ! -e /home/pi/tools && test ! -L /home/pi/tools &&
sudo apt update &&
sudo apt install build-essential python3-numpy python3-pil &&
cp -r tools /home/pi/ &&
sudo usermod -aG video,i2c pi
```

For a fitted **AI Camera**, install:
```sh
sudo apt install python3-picamera2 imx500-all rpicam-apps-lite
```

For fitted **thermal cameras**, follow the [wiring and bus setup](tools/mlxget/README.md) and run `make -C ~/tools/mlxget`. Power off the Pi before connecting or moving any sensor cables.

**2. If a GenX320 is fitted, install its pinned driver and configure the capture pipeline.**

For GenX320, start with a 64-bit Raspberry Pi OS image booted into a packaged Raspberry Pi **6.12** kernel with the exact ABI header package available. Check both before building. If APT cannot supply the exact headers, stop and select an image/kernel pair with matching headers. Record the image and full kernel release for bench sign-off.

```sh
uname -r
apt-cache policy "linux-headers-$(uname -r)"
```

For a Git checkout with no bundled driver tree, initialize and prepare the pinned sources once from the release directory:

```sh
cd "$RELEASE_DIR" &&
git submodule update --init --checkout third_party/rpi-sensor-drivers &&
cd third_party/rpi-sensor-drivers &&
make prepare
```

From either distribution, for a running `6.12.*` kernel with matching headers, build and install:

```sh
sudo apt install "linux-headers-$(uname -r)" device-tree-compiler v4l-utils &&
test -r "/lib/modules/$(uname -r)/build/Makefile" &&
cd "$RELEASE_DIR/third_party/rpi-sensor-drivers" &&
test -d drivers &&
make all &&
sudo make install DTB_OUTPUT=/boot/firmware/overlays &&
install -m 0755 rp5_setup_v4l.sh /home/pi/tools/event-camera/rp5_setup_v4l.sh &&
make -C /home/pi/tools/evtget
```

This builds and installs for the running kernel. After a kernel change, check the new ABI and repeat the build and install before using GenX320 again. Run `make prepare` only on a fresh driver checkout. The explicit overlay destination accounts for the pinned DKMS hook's hard-coded `/boot/overlays` path. [Pinned Prophesee driver](https://github.com/prophesee-ai/rpi-sensor-drivers/tree/8f1293c156c67c601c3a73cfb082449c7843369f)

**3. Apply boot settings and reboot for every sensor combination.**

In `/boot/firmware/config.txt`, put the applicable lines under a final `[all]` section, outside board-specific filters:

- GenX320 on **CAM/DISP1** uses `dtoverlay=genx320`. For **CAM/DISP0**, use `dtoverlay=genx320,cam0` instead.
- For the thermal mux, set `dtparam=i2c_arm=on,i2c_arm_baudrate=400000`.
- For the AI Camera, leave `camera_auto_detect=1` enabled in the effective configuration.

If the older `genx320-live.service` is installed, run `sudo systemctl disable --now genx320-live.service` before proceeding. It opens the same capture node. Run `sudo reboot` after the configuration and group changes, even on a build without GenX320.

**4. Run preflight as `pi` with the dashboard stopped.**

- **GenX320:** Run `/home/pi/tools/event-camera/rp5_setup_v4l.sh` and resolve any routing errors. Use the reported capture node for the following check. Confirm `GREY` and move a hand in view during capture. Check for data rows in `frames.csv` and payload in `events.raw`. The dashboard reruns routing at startup.
- **AI Camera:** Run `rpicam-hello --list-cameras` and confirm that it lists `imx500`. Then run `rpicam-hello -n -t 5000` with the dashboard stopped. Allow the first firmware load to finish before using the dashboard.
- **Thermal:** Check that `/dev/i2c-1` is accessible and run `/home/pi/tools/mlxget/mlxget_pi --probe`. Confirm every fitted camera is found. The mux address is `0x70`, and each camera is at `0x33` on its own channel.

```sh
EVENT_NODE=/dev/videoN   # replace with the GenX320 capture node reported by the setup script
v4l2-ctl -d "$EVENT_NODE" --get-fmt-video
(
    CHECK_DIR=$(mktemp -d) &&
    trap 'rm -r -- "$CHECK_DIR"' EXIT &&
    /home/pi/tools/evtget/evtget -d "$EVENT_NODE" --set-format evt3 -o "$CHECK_DIR" -s 3 &&
    ls -l "$CHECK_DIR" && head "$CHECK_DIR/frames.csv"
)
```

**5. Configure and start the dashboard.**

For sensors that are not fitted, set the corresponding flag in `/etc/default/dalil-dashboard`: `DALIL_EVENT=0`, `DALIL_RGB=0`, or `DALIL_THERMAL=0`. By default the dashboard is reachable on the local network and has no login. Use a trusted private network. The service defaults to `DALIL_BIND=0.0.0.0` and `DALIL_PORT=80`. For example, a Pi at `192.168.1.50` serves `http://192.168.1.50/`. If you set `DALIL_PORT=8080`, use `http://192.168.1.50:8080/`. For local-only operation set `DALIL_BIND=127.0.0.1`.

```sh
sudo cp /home/pi/tools/dashboard/dalil-dashboard.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now dalil-dashboard
systemctl status dalil-dashboard --no-pager
hostname
hostname -I
```

For thermal cameras, set the probed mux ports in physical left-to-right order under **Camera settings** (for example, `0,1,2` if wired that way). Check all fitted previews and make a short recording. Verify the downloaded TAR contains each selected stream's data and settings; `sync.csv` is RGB-anchored and is only written when RGB frames were saved.

If `.local` resolution is unavailable, use the IP from `hostname -I`. If a camera is missing on the page, inspect `journalctl -u dalil-dashboard -b` and the camera's preflight results.

</details>

## What is in here

| Folder | Contents |
| --- | --- |
| [`tools`](tools) | The dashboard and one recorder per camera: [events](tools/evtget/README.md), RGB, [thermal](tools/mlxget/README.md) |
| [`hardware/case`](hardware/case) | The 3D-printed case; the one in use is [`Compact Pi5`](<hardware/case/Compact Pi5/README.md>), with a guide to print and change it |
| [`docs`](docs) | [Specifications, file formats and open work](docs/specifications.md), and the decisions behind them |
| [`demo-video`](demo-video/README.md) | The video above, as code |
| `repos`, `third_party` | The Jetson wearable this follows, and the event camera's driver |

## Credits

Created by the CMU-Q team.

<p>
  <img src="tools/dashboard/logos/impactlab.png" height="44" alt="ImpactLab">&nbsp;&nbsp;&nbsp;
  <img src="tools/dashboard/logos/cmu-qatar.webp" height="30" alt="Carnegie Mellon University Qatar">&nbsp;&nbsp;&nbsp;
  <img src="tools/dashboard/logos/cs-cmu-qatar.webp" height="52" alt="Computer Science, Carnegie Mellon University in Qatar">&nbsp;&nbsp;&nbsp;
  <img src="tools/dashboard/logos/s3d.png" height="42" alt="S3D, Software and Societal Systems Department">
</p>
