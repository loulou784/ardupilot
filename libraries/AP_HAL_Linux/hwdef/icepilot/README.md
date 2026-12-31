# IcePilot rev A (Linux)

IcePilot is a Raspberry Pi 4 HAT with a Lattice iCE5LP4K FPGA. The FPGA drives the 16
servo outputs, decodes PPM on the RC input, and handles the safety button and LED, the buzzer
and the RGB LED, like the IO coprocessor of a Cube. Its driver is `libraries/AP_IcePilot`,
which only uses `AP_HAL` interfaces, so the same code also serves the QNX HAL.

Hardware: <https://github.com/loulou784/IcePilot>.

## Build

```bash
./waf configure --board icepilot
```

```bash
./waf copter
```

The board uses the `aarch64-linux-gnu` cross toolchain (Debian/Ubuntu package
`g++-aarch64-linux-gnu`). Add `--static` to configure for a binary that does not depend on
the Pi's glibc version.

## Devices

| Function | Device | Bus |
|---|---|---|
| IMU 1 | ICM-40609-D (Invensensev3) | SPI0 CE0, **mode 0 only** |
| IMU 2 | BMI270 | SPI0 CE1 |
| Baro | BMP581 | I2C1 @ 0x47 |
| Compass | MMC5983MA, internal | I2C6 @ 0x30 |
| FPGA | iCE5LP4K: outputs, PPM, safety, buzzer, RGB LED | SPI6 CE0 (GPIO18), 7.8 MHz |
| FPGA control | CRESET_B GPIO6, CDONE GPIO17, flash CS GPIO16 | GPIO |
| GNSS | u-blox CAM-M8Q, PPS on GPIO26 | UART5 (GPIO12/13) |
| CAN | MCP2517FD + TCAN332G, INT on GPIO24 | SPI6 CE1 (GPIO27) |
| ADC | ADS1115 (**not fitted on rev A yet**) | I2C6 @ 0x48 |

IMU rotations were measured on the rev A board, with forward toward the Pi's USB/Ethernet end: ICM-40609 `ROTATION_ROLL_180`, BMI270 `ROTATION_ROLL_180_YAW_270`. MMC5983MA compass `ROTATION_PITCH_180` (from a tumble test against the IMUs).

### FPGA

At startup `AP_IcePilot` reads the FPGA's protocol version and build ID and compares them
with the gateware embedded in ROMFS (submodule `modules/icepilot-gateware`). Only if they differ
(or the FPGA does not answer) does it hold the FPGA in reset, rewrite its configuration flash
over SPI6 with GPIO16 as chip select, and reload it. Then it measures the FPGA clock against
the Pi's: rev A boards run the FPGA on its internal oscillator, which is about 0.3 % fast,
and the pulse widths, PPM values and buzzer tones are corrected for it.

The safety switch works as on a Cube: `BRD_SAFETY_DEFLT` (default 1), `BRD_SAFETYOPTION`,
`BRD_SAFETY_MASK`.

## Raspberry Pi OS setup

`/boot/firmware/config.txt`:

```text
dtparam=spi=on
dtoverlay=spi0-2cs
dtoverlay=icepilot-spi6-can
dtparam=i2c_arm=on
dtoverlay=i2c6
dtoverlay=uart2
dtoverlay=uart3
dtoverlay=uart5
dtoverlay=disable-bt
force_eeprom_read=0
```

- `icepilot-spi6-can` (`icepilot-spi6-can-overlay.dts` next to this file) is `spi6-2cs`
  with the CAN controller given to the kernel: CE0 on GPIO18 is the FPGA (`/dev/spidev6.0`),
  CE1 on GPIO27 the MCP2517FD for the `mcp251xfd` driver (40 MHz oscillator, INT on
  GPIO24, SCLK up to 17 MHz). Build and install it once:

  ```bash
  dtc -@ -I dts -O dtb -o icepilot-spi6-can.dtbo icepilot-spi6-can-overlay.dts
  ```

  ```bash
  sudo cp icepilot-spi6-can.dtbo /boot/firmware/overlays/
  ```

  Without CAN, `dtoverlay=spi6-2cs` works too (the CAN chip is then `/dev/spidev6.1`).
- SPI6 SCLK/MOSI/MISO are GPIO21/20/19 (ALT3); ArduPilot makes them inputs while the FPGA
  configures, then gives them back to SPI6.
- The HAT has no ID EEPROM (GPIO0/1 are UART2).

### CAN

The CAN port (`CAN1` connector) is SocketCAN `can0`, `CAN_P1_DRIVER=1` (DroneCAN) by
default. Bring it up before ArduPilot starts, at the bus's bit rate:

```bash
sudo ip link set can0 up type can bitrate 1000000
```

### GNSS time pulse

The on-board CAM-M8Q's time pulse is on GPIO26. The u-blox driver configures it
(`CONFIGURE_PPS_PIN`) and takes the second's edge through `hal.gpio->attach_interrupt()`,
which the Pi's GPIO driver implements with the kernel's GPIO character device
(`/dev/gpiochip0`) and the kernel's timestamp of each edge.

### Serial ports

| ArduPilot | Port | Pi UART | GPIO |
|---|---|---|---|
| `--serial1` | TELEM1 | UART3 | 4 / 5 |
| `--serial2` | DEBUG / TELEM2 | UART0 (with `disable-bt`) | 14 / 15 |
| `--serial3` | on-board GNSS (CAM-M8Q) | UART5 | 12 / 13 |
| `--serial4` | GPS1 connector | UART2 | 0 / 1 |

The on-board GNSS is `--serial3` so that the first GPS (`GPS1_TYPE` auto, on the first
`SERIALn_PROTOCOL=5` port) finds it with default parameters. A module on the GPS1 connector
is the second GPS: set `GPS2_TYPE=1`.

Check the `/dev/ttyAMA*` name of each UART on the Pi (`ls -l /dev/serial*`, `dmesg | grep tty`):
the numbering depends on the kernel and the overlays.

## Tested

On the rev A HAT, with the QNX HAL prototype that shares this board's glue (the Linux build
has not run on the Pi yet: no Linux SD card):

- FPGA: probe, gateware check, rewrite of the flash when it held other gateware and none
  when it matched, clock measurement (48.13 MHz), RGB and safety LEDs, buzzer, safety
  switch.
- Sensors: both IMUs, the barometer and the compass, with the rotations above. ArduCopter
  starts with all of them healthy, EKF3 aligned on both IMUs.
- GNSS: detected and configured by the u-blox driver (230400 baud, UBX). No fix indoors:
  the receiver heard two satellites at 23-27 dBHz with a high jamming indicator, likely
  the Pi 4's own emissions, so the time pulse has not been seen yet.
- CAN: the MCP2517FD answers on SPI6 CE1 (C1CON and OSC at their reset values, 40 MHz
  oscillator running). The kernel driver and the overlay have not run yet.

## Not done yet

- ADC: the ADS1115 is not fitted on rev A, so there is no board, servo-rail or battery
  voltage. Once fitted, it can use `AnalogIn_ADS1115` (I2C6 @ 0x48).
- PPM input and the servo pulses: need a receiver and a scope.
- The Linux build on the Pi: the GPIO edge interrupts (PPS) and the CAN overlay are
  untested.
- The driver's startup messages are lost: `rcout->init()` runs before the console starts.
