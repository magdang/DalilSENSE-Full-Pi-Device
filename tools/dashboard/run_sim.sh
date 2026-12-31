#!/bin/sh
# Run the real dashboard with simulated event, RGB, and thermal cameras.
set -eu

here=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)
make -C "$here/../mlxget" mlxget_sim

state=$(mktemp -d "${TMPDIR:-/tmp}/dalilsense-sim.XXXXXX")
export DALIL_PORT="${DALIL_PORT:-8080}"
export DALIL_BIND=127.0.0.1 DALIL_EVENT=1
export DALIL_DATA="$state/data" DALIL_SETTINGS="$state/settings.json"
export DALIL_EVTGET="$here/../evtget/evtget_sim.py"
export DALIL_SETUP="$state/no-device-setup" DALIL_EVT_DEVICE="simulated"
export DALIL_EVT_VIEW="$state/evt.bin" DALIL_STATUS="$state/evt.json"
export DALIL_RGB=1 DALIL_RGBGET="$here/../rgbget/rgbget_pi.py" DALIL_RGB_ARGS="--fake"
export DALIL_RGB_PREVIEW="$state/rgb.jpg" DALIL_RGB_STATUS="$state/rgb.json"
export DALIL_DETECT_DIR="$state/no-hardware-models"
export DALIL_THERMAL=1 DALIL_MLXGET="$here/../mlxget/mlxget_sim"
export DALIL_THERMAL_VIEW="$state/thermal.bin" DALIL_THERMAL_STATUS="$state/thermal.json"
export DALIL_IMU_ARGS="--fake" DALIL_IMU_STATUS="$state/imu.json"
export DALIL_THERMAL_PORTS=2,5,4 SIM_PORTS=2,5,4

printf 'Simulated DalilSENSE dashboard: http://127.0.0.1:%s/\nRecordings: %s\n' "$DALIL_PORT" "$DALIL_DATA"
exec python3 -u "$here/dashboard.py"
