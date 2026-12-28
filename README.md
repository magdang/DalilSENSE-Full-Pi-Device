# DalilSENSE Pi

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
| A Raspberry Pi 5 in a printed case, on a chest harness, powered by a USB-C power bank. | The Pi serves a web page with live views and every camera setting. | One file per recording, with a table that matches the cameras in time. |

## What it records

| Camera | You get | Looks like |
| --- | --- | --- |
| **Event**<br>Prophesee GenX320 | Every change in brightness, as it happens | <img src="docs/images/sensor-event.jpg" width="160" alt="Red and blue points outlining a waving hand"> |
| **RGB**<br>Raspberry Pi AI Camera | 4 color images per second (1 to 30) | <img src="docs/images/sensor-rgb.jpg" width="200" alt="A hand in front of an office"> |
| **Thermal**<br>3 × MLX90640 | 4 images per second from each, 32 × 24 temperatures | <img src="docs/images/sensor-thermal.jpg" width="200" alt="Drawing of the head: three thermal cameras above the other two"><br><sub>Drawing. Tested with simulated cameras only: not yet on the device</sub> |

After each recording, `sync.csv` lists for every RGB image the event data and the thermal images of that moment.

## Quick start

1. Connect the power bank and wait for the Pi to start.
2. On the same Wi-Fi, open **http://ershadpi.local**.
3. Tick the cameras and press **Start recording**.
4. Press **Stop recording**, then **Download**.

<details>
<summary>Set up a new Pi</summary>

These steps come from the code and have not been tried on an empty Pi. You need Raspberry Pi OS with **kernel 6.12 or older**, and a user named `pi`.

**1. Install the event camera's driver** in `~/rpi-sensor-drivers`: steps 1 and 2 of [Prophesee's guide](https://github.com/prophesee-ai/rpi-sensor-drivers#readme).

**2. Install what the RGB camera needs.**

```sh
sudo apt install python3-picamera2 python3-numpy python3-pil imx500-all
```

**3. Copy the tools and build the recorders.**

```sh
git clone https://github.com/cmu-impactlab/DalilSENSE-Full-Pi-Device.git
cp -r DalilSENSE-Full-Pi-Device/tools ~/
make -C ~/tools/evtget
make -C ~/tools/mlxget
```

**4. Start the dashboard now and at every boot.**

```sh
sudo cp ~/tools/dashboard/dalil-dashboard.service /etc/systemd/system/
sudo systemctl enable --now dalil-dashboard
```

**5. Wire the thermal cameras**, if you have them: [wiring and first check](tools/mlxget/README.md).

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
