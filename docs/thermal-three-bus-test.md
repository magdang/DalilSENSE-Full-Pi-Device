# Thermal cameras without the mux: bus test on the Pi 5

**Status:** written 2026-12-26, not run. **Not needed any more:** on 2026-12-28 Marco chose the mux, as on the Jetson
(`docs/superpowers/specs/2026-12-28-thermal-recording-design.md`). Kept in case the all-inside head comes back.

The all-inside head (`hardware/case/Compact Pi5/inside_head.py`) has no room for the mux. Every MLX90640 has the
same address (`0x33`), so each camera needs its own I2C bus. This test shows whether the Pi 5 gives us those buses
with the AI HAT+ 2 fitted. Start with one camera on one new bus.

Source for the overlay names and pins: the official overlay README (`/boot/firmware/overlays/README` on the Pi).

## Planned buses

| Camera | Overlay line in `/boot/firmware/config.txt` | SDA (blue) | SCL (yellow) |
|---|---|---|---|
| 1 | `dtparam=i2c_arm=on,i2c_arm_baudrate=400000` | GPIO 2, pin 3 | GPIO 3, pin 5 |
| 2 | `dtoverlay=i2c2-pi5,baudrate=400000` | GPIO 4, pin 7 | GPIO 5, pin 29 |
| 3 | `dtoverlay=i2c3-pi5,pins_22_23,baudrate=400000` | GPIO 22, pin 15 | GPIO 23, pin 16 |

Power for each camera: red to a 3.3 V pin (1 or 17), black to a ground pin (6, 9, 14, 20, 25, 30, 34 or 39).
GPIO 0 / 1 (pins 27 / 28) stay free: HATs use them for their ID chip.

Which of the two pins is SDA is not stated in the README. Lower number = SDA is the Pi's usual pattern; if the
camera does not answer, swap blue and yellow once.

## Test 1: one camera on bus 2

1. On the Pi, note the buses that exist now, and check the overlay file is there:

   ```bash
   sudo apt install -y i2c-tools
   ```
   ```bash
   i2cdetect -l
   ```
   ```bash
   ls /boot/firmware/overlays/i2c2-pi5.dtbo
   ```

2. Add this line at the end of `/boot/firmware/config.txt`:

   ```
   dtoverlay=i2c2-pi5,baudrate=400000
   ```

3. Shut down and unplug power. Wire one thermal camera with a Qwiic-to-jumper cable:
   red → pin 1, black → pin 9, blue → pin 7, yellow → pin 29. With the AI HAT+ 2 fitted, use the pins on top of the HAT.

4. Power on. List the buses again; the new entry is bus 2. Its number `N` is the number after `i2c-`:

   ```bash
   i2cdetect -l
   ```

5. Scan that bus (replace `N`):

   ```bash
   sudo i2cdetect -y N
   ```

**Pass:** `33` appears in the grid, three scans in a row.

**If it fails:**
- No new bus in step 4: the overlay did not load. Run `dmesg | grep -i i2c` and check the line in `config.txt`.
- New bus but no `33`: swap blue and yellow once; check red is on 3.3 V, not 5 V.
- `33` comes and goes: lower the speed to `baudrate=100000`. Only GPIO 2 / 3 have pull-up resistors on the Pi; the
  other buses rely on the ones on the thermal board.

## Test 2: the HAT and cameras still work

Open the dashboard (`http://ershadpi.local`). Both live views must run, and object detection must still turn on.

## Test 3: all three

Add the other two lines from the table, wire the other two cameras, and repeat steps 4 and 5 for each new bus.
**Pass:** three buses, each showing `33`.

## After a pass

- Write the three bus numbers here.
- Change `mlxget` (`repos/wearable/services/mlxget/MLX90640_I2C_Driver.c`): it opens `/dev/i2c-1` and selects a mux
  channel at `0x70`; it must open one bus per camera instead.
- Check that twelve jumper wires fit behind the HAT in the case (4.5 mm today).
