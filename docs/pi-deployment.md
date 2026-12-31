# Deploy a DalilSENSE release

Use the release TAR from the handoff. It contains the recorder and dashboard source, both pinned Prophesee source trees, and a manifest with their revisions. Deployment does not require GitHub access. The Pi still needs its normal package repositories for OS dependencies.

## 1. Prepare the Pi

Start with [Raspberry Pi OS Lite (64-bit), Bookworm, 2026-12-28](https://downloads.raspberrypi.com/raspios_oldstable_lite_arm64/images/raspios_oldstable_lite_arm64-2026-12-28/). The published image lists kernel and headers for `6.12.119+rpt-rpi-2712`; the bundled GenX320 driver cross-built against those headers. A physical Pi 5 reboot and capture check are still part of deployment.

The SHA-256 of `2026-12-28-raspios-bookworm-arm64-lite.img.xz` is `1b00342da50dbc46751d12a841ca5bc79af43bf1f7c57907af4ba07b4a95df62`.

Configure a user named `pi` and the intended private network when preparing the boot media. Fit the cameras with the Pi powered off. Boot the Pi, sign in as `pi`, and transfer the release TAR to `/home/pi`. Use the Pi's IP address if its `.local` name is unavailable.

## 2. Install the staged release

Extract the TAR and change into the `dalilsense-pi-…` directory it creates. Verify its manifest before copying or building anything:

```sh
sha256sum -c SHA256SUMS
cat RELEASE.txt
uname -r
```

From that directory, follow [Set up a new Pi](../README.md#quick-start). The `drivers/` source is already present in the extracted bundle; no `git submodule update` or `make prepare` is needed. Record the actual event CSI connector and thermal mux ports. Retain the release TAR and `RELEASE.txt` with the bench results.

This procedure targets a fresh image. If `/home/pi/tools` already exists, stop the dashboard, back up that tree and the service configuration, then stage the new tools separately before switching. Leave `/home/pi/data` and `/home/pi/.config/dalil` in place.

On an upgrade, check that any dashboard service drop-in leaves `KillMode=mixed` and `TimeoutStopSec=infinity` effective. A finite override can terminate the service while it is still saving a recording. If storage stops responding, a normal shutdown can remain in progress while the writes are blocked.

## 3. Sign off before the field run

After reboot and the per-camera checks, record at least 10 seconds with every fitted sensor selected. Move a high-contrast target in front of the GenX320 while recording. Download the TAR and run the capture check on the Pi or another machine with Python 3. List only the sensors that were supposed to record:

```sh
python3 tools/deploy/verify_capture.py /path/to/recording.tar --sensors evt rgb thermal
```

The check reports missing or failed streams, invalid RAW ranges, missing RGB or thermal frames, and inconsistent RGB sync. Use the [physical acceptance checklist](release-readiness-review.md#physical-acceptance-before-calling-it-install-ready) for the sustained recording, shutdown, Safari, cross-sensor timing, and case fit checks.

### RP1 faults and capture acceptance

Separate RP1 GPIO and CSI failures can share a cause. Check live `/api/status` for `rp1` state and look for `Telemetry stale` in the dashboard. Start blocks RP1-dependent capture when a fresh probe confirms both memory access and DMA are disabled. Treat `unknown` as inconclusive for both clearance and fault diagnosis. There is no automatic reset.

Preserve read-only evidence from status, sensor logs, and kernel logs before recovery. Use a normal supervised reboot only while the recorder is idle and has finished saving. After reboot, verify fresh sensor data and check capture metrics against acceptance thresholds.

RGB uses up to 32 queue slots within a 96 MiB queued-pixel budget and records queue timing in `run.json`. IMU polls about every 25 ms, writes CSV through a bounded asynchronous queue, and records per-chip FIFO and service maxima and gaps.

After smoke checks, make an authorized short all-sensor capture. Check stream loss, queue and FIFO metrics, and that the saved TAR opens and passes capture verification. Soak idle for at least 3 hours, then repeat the capture and checks to look for recurrence of the RP1 fault.

## Build another handoff

Commit the intended release first, then run `sh tools/deploy/build_bundle.sh /path/to/existing/output-directory` from the repository. The packager reads committed `HEAD` and downloads the two pinned upstream revisions; uncommitted files and recordings are excluded.
