# ArduPilot on QNX

This fork runs [ArduPilot](https://github.com/ArduPilot/ardupilot) on
**QNX SDP 8.0**, on a **Raspberry Pi 4**. It contains:

- **SITL on QNX**: ArduPilot's standard simulator (`AP_HAL_SITL`) built
  for QNX. It is the same simulator Linux runs, so the two operating systems
  can be compared like for like on the same Pi.
- **`AP_HAL_QNX`**: a hardware abstraction layer for QNX, ported from
  `AP_HAL_Linux`. With it, ArduPilot drives real hardware, the IcePilot HAT
  (see [IcePilot HAT](#icepilot-hat)).

All QNX work is on the `qnx` branch. For ArduPilot itself (vehicles,
documentation, community), see the
[upstream README](https://github.com/ArduPilot/ardupilot#readme).

## Contents

- [What you need](#what-you-need)
- [1. Set up the build machine](#1-set-up-the-build-machine)
- [2. Get the code](#2-get-the-code)
- [3. Build SITL for QNX](#3-build-sitl-for-qnx)
- [4. Prepare the Raspberry Pi](#4-prepare-the-raspberry-pi)
- [5. Copy SITL to the Pi](#5-copy-sitl-to-the-pi)
- [6. Run SITL on QNX](#6-run-sitl-on-qnx)
- [7. Connect a ground station and drive](#7-connect-a-ground-station-and-drive)
- [8. Compare with Linux](#8-compare-with-linux)
- [Troubleshooting](#troubleshooting)
- [IcePilot HAT](#icepilot-hat)
- [Boards in this fork](#boards-in-this-fork)

## What you need

| Item | Notes |
|---|---|
| Build machine | Ubuntu 22.04 or 24.04, x86-64 |
| QNX SDP 8.0 | Installed with the QNX Software Center. A free non-commercial licence is available from QNX |
| Raspberry Pi 4 | 2 GB of RAM or more |
| QNX SD card image | The *QNX Everywhere* Raspberry Pi 4 quick-start image for QNX SDP 8.0 |
| Network | The Pi and the build machine on the same network |
| Ground station (optional) | [QGroundControl](https://qgroundcontrol.com) or [MAVProxy](https://ardupilot.org/mavproxy/) |

## 1. Set up the build machine

1. Install ArduPilot's build prerequisites. The script installs the
   compilers, Python packages (including `empy` 3.3.4) and MAVProxy:

   ```bash
   git clone https://github.com/loulou784/ardupilot.git --branch qnx --depth 1 /tmp/ap-prereqs
   /tmp/ap-prereqs/Tools/environment_install/install-prereqs-ubuntu.sh -y
   ```

   Log out and back in afterwards, so the new `PATH` takes effect.

2. Install QNX SDP 8.0 with the QNX Software Center. This guide assumes the
   default location, `~/qnx800`.

3. Check the QNX compiler. Source the SDP environment in **every new
   terminal** before building:

   ```bash
   source ~/qnx800/qnxsdp-env.sh
   ```

   ```bash
   ntoaarch64-gcc --version
   ```

   It should print `ntoaarch64-gcc (QNX8.0.0-...) 12.2.0`.

## 2. Get the code

```bash
git clone --recurse-submodules --branch qnx https://github.com/loulou784/ardupilot.git
```

```bash
cd ardupilot
```

If you cloned without `--recurse-submodules`, fetch the submodules now:

```bash
git submodule update --init --recursive
```

## 3. Build SITL for QNX

The board is `SITL_aarch64_qnx`: SITL for QNX on 64-bit ARM.

```bash
source ~/qnx800/qnxsdp-env.sh
```

```bash
./waf configure --board SITL_aarch64_qnx
```

Build the Rover. It takes a few minutes the first time:

```bash
./waf rover
```

The result is `build/SITL_aarch64_qnx/bin/ardurover`, a QNX aarch64
executable. Other vehicles build the same way, for example `./waf copter` for
`build/SITL_aarch64_qnx/bin/arducopter`.

Check that it is a QNX binary:

```bash
file build/SITL_aarch64_qnx/bin/ardurover
```

It should say `ARM aarch64` and `interpreter /usr/lib/ldqnx-64.so.2`.

## 4. Prepare the Raspberry Pi

1. Write the QNX quick-start image to an SD card (for example with
   Raspberry Pi Imager, choosing *Use custom*). Boot the Pi with it.
2. Find the Pi on the network. The quick-start image answers to
   `qnxpi.local`:

   ```bash
   ping qnxpi.local
   ```

   If `.local` names don't resolve on your network, use the Pi's IP address
   wherever this guide says `qnxpi.local`.
3. Log in once to check SSH works. The user is `qnxuser`:

   ```bash
   ssh qnxuser@qnxpi.local
   ```

4. Still on the Pi, make a folder for SITL, then log out:

   ```bash
   mkdir -p ~/sitl-rover
   ```

   ```bash
   exit
   ```

## 5. Copy SITL to the Pi

From the `ardupilot` folder on the build machine, copy the binary and the
standard Rover simulation parameters:

```bash
scp build/SITL_aarch64_qnx/bin/ardurover Tools/autotest/default_params/rover.parm qnxuser@qnxpi.local:sitl-rover/
```

The binary is linked dynamically: the QNX SDP has no static `libsocket`. The
libraries it needs (`libsocket`, `libc++`, `libm`) are already part of the
quick-start image.

## 6. Run SITL on QNX

Log in to the Pi:

```bash
ssh qnxuser@qnxpi.local
```

Start the simulated Rover:

```bash
cd ~/sitl-rover && ./ardurover --model rover --speedup 1 --defaults rover.parm -I0
```

| Option | Meaning |
|---|---|
| `--model rover` | Simulate a ground rover with Ackermann steering |
| `--speedup 1` | Run in real time |
| `--defaults rover.parm` | Load the standard SITL Rover parameters |
| `-I0` | Instance 0: MAVLink on TCP port **5760** (instance *N* uses 5760 + 10 × *N*) |

Add `--wipe` to start from default parameters again. Parameters are stored
in `eeprom.bin` and logs in `logs/`, both in the current folder.

It is ready when `bind port 5760 for SERIAL0` appears. It then waits for a
ground station to connect.

> **Keep this SSH session open.** SITL stops by itself when the process that
> started it exits, so closing the session stops the simulator. Press
> **Ctrl-C** to stop it yourself.

For a Copter instead, copy `build/SITL_aarch64_qnx/bin/arducopter` and
`Tools/autotest/default_params/copter.parm` in step 5, then run
`./arducopter --model quad --speedup 1 --defaults copter.parm -I0`.

## 7. Connect a ground station and drive

### With QGroundControl

1. Open **Application Settings → Comm Links → Add**.
2. Choose type **TCP**, server `qnxpi.local`, port `5760`, then
   **Connect**.
3. Wait until the vehicle reports **Ready To Arm**, about 15 seconds after
   connecting, once the EKF has a position.
4. Choose flight mode **Guided** and **Arm**.
5. Click a point on the map near the vehicle and choose **Go to location**.
   The rover drives there.

### With MAVProxy

```bash
mavproxy.py --master tcp:qnxpi.local:5760 --console --map
```

In MAVProxy, once the console shows **Ready to Arm**:

```text
mode guided
arm throttle
```

Then right-click a point on the map and choose **Fly to**. The rover drives
there. Disarm when done:

```text
disarm
```

### What to expect

In our test on a Raspberry Pi 4, the Rover booted with EKF3 aligned and
GPS detected. It was ready to arm about 13 seconds after start, then drove
a 30 m leg in Guided mode in about 10 seconds, at 1.0× real time.

## 8. Compare with Linux

To compare QNX with Linux, run the **same simulator** with the **same
options** on the **same Pi**, booted from a Raspberry Pi OS card instead.

1. Write **Raspberry Pi OS Lite (64-bit)** to a second SD card, boot the Pi
   from it and log in.
2. Install the prerequisites and get the same code, on the Pi:

   ```bash
   git clone --recurse-submodules --branch qnx https://github.com/loulou784/ardupilot.git
   ```

   ```bash
   cd ardupilot && Tools/environment_install/install-prereqs-ubuntu.sh -y
   ```

   Log out and back in afterwards.
3. Build the Linux SITL on the Pi. This takes a while on a Pi 4:

   ```bash
   ./waf configure --board sitl
   ```

   ```bash
   ./waf rover
   ```

4. Run it with the same options as on QNX:

   ```bash
   mkdir -p ~/sitl-rover && cp build/sitl/bin/ardurover Tools/autotest/default_params/rover.parm ~/sitl-rover/
   ```

   ```bash
   cd ~/sitl-rover && ./ardurover --model rover --speedup 1 --defaults rover.parm -I0
   ```

Use the same ground station steps (section 7) and the same mission on both.

**Results:** *to be added.*

| Measure | QNX 8.0 | Raspberry Pi OS |
|---|---|---|
| Main loop rate | | |
| Longest loop time (`MaxT`) | | |
| CPU load | | |
| Time from start to ready to arm | | |

## Troubleshooting

| Problem | Cause and fix |
|---|---|
| `ntoaarch64-gcc: not found`, or configure fails to find a compiler | The SDP environment is not sourced in this terminal. Run `source ~/qnx800/qnxsdp-env.sh`, then configure again |
| `empy` or `em` errors while building | ArduPilot needs `empy` 3.3.4, not 4.x. Run the prerequisite script again (step 1) |
| Build fails right after switching boards or editing a `hwdef.dat` | Run `./waf configure --board ...` again, then build |
| `scp: dest open ... Failure` | QNX doesn't overwrite a running program. Stop SITL on the Pi (Ctrl-C), then copy again |
| SITL stops when you log out | Expected: SITL exits with the process that started it. Keep the SSH session open |
| `bind failed on port 5760` | Another program uses the port, for example another SITL. Stop it, or use `-I1` and connect to port 5770 |
| The ground station never shows *Ready To Arm* | Wait for the EKF and simulated GPS messages, about 15 seconds. Check messages in the ground station for pre-arm failures |

## IcePilot HAT

The IcePilot is a flight-controller HAT for the Raspberry Pi 4. It runs
ArduPilot on QNX through `AP_HAL_QNX` (board `qnx-icepilot`).

**Hardware:** the HAT's KiCad schematic and PCB, a schematic PDF, board
renders and the feature list are in
[github.com/loulou784/IcePilot](https://github.com/loulou784/IcePilot).

**FPGA gateware:** the source, protocol and ready-made bitstreams are in
[github.com/loulou784/icepilot-gateware](https://github.com/loulou784/icepilot-gateware),
shared with the PX4 port. It's the submodule `modules/icepilot-gateware`, and
ArduPilot embeds its bitstream.

**Required QNX drivers:** SITL doesn't need these, but `qnx-icepilot` does:

- **SPI and I²C fixes:** the stock drivers of the QNX Raspberry Pi 4 BSP lose
  transfers. The patches for `spi-bcm2711` and `i2c-bcm2711`, the HAT's SPI
  device configuration and the build and install steps are in
  [libraries/AP_HAL_QNX/bsp/rpi4](libraries/AP_HAL_QNX/bsp/rpi4/README.md).
- **CAN driver:** `dev-can-mcp251xfd` serves the HAT's MCP2517FD as
  `/dev/can1`. It's in
  [libraries/AP_HAL_QNX/drivers/dev-can-mcp251xfd](libraries/AP_HAL_QNX/drivers/dev-can-mcp251xfd/README.md).
- **HAT setup on the stock QNX image:** `icepilot-setup.sh` sets the HAT's
  pins, reloads the FPGA and starts the fixed drivers after a normal boot of
  the stock QNX 8.0 Raspberry Pi 4 image, so no custom boot image is needed.
  It's in [libraries/AP_HAL_QNX/bsp/rpi4](libraries/AP_HAL_QNX/bsp/rpi4/README.md).

This section will cover:

- **Hardware overview and schematic:** in the
  [IcePilot repository](https://github.com/loulou784/IcePilot)
- **Pinout:** *to be added*: connectors, servo channels, power and analog
  inputs
- **QNX boot image:** *to be added*: the custom Raspberry Pi 4 image with
  the IcePilot pin layout and bus drivers set from power-on, and ArduPilot
  started and restarted by SLM
- **Build and install:** *to be added*:
  `./waf configure --board qnx-icepilot` and `./waf rover`, then installing on
  the Pi
- **First setup and calibration:** *to be added*
- **Tested features:** *to be added*

## Boards in this fork

| Board | Runs on | What it is |
|---|---|---|
| `SITL_aarch64_qnx` | QNX aarch64, e.g. Raspberry Pi 4 | ArduPilot's standard simulator for QNX (this guide) |
| `sitl` | Linux | The upstream simulator, for the Linux comparison |
| `qnx` | QNX aarch64 | `AP_HAL_QNX` with no hardware declared: the base for QNX boards |
| `qnx-icepilot` | Raspberry Pi 4 + IcePilot HAT, QNX | `AP_HAL_QNX` with the IcePilot hardware |
| `icepilot` | Raspberry Pi 4 + IcePilot HAT, Linux | `AP_HAL_Linux` with the IcePilot hardware |
