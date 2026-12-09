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

IMU rotations were measured on the rev A board, with forward toward the Pi's USB/Ethernet end: ICM-40609 `ROTATION_ROLL_180`, BMI270 `ROTATION_ROLL_180_YAW_270`. The compass rotation is not measured yet (`ROTATION_NONE`).

### FPGA

At startup `AP_IcePilot` reads the FPGA's protocol version and build ID and compares them
with the gateware embedded in ROMFS (`libraries/AP_IcePilot/gateware`). Only if they differ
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
dtoverlay=spi6-2cs
dtparam=i2c_arm=on
dtoverlay=i2c6
dtoverlay=uart2
dtoverlay=uart3
dtoverlay=uart5
dtoverlay=disable-bt
force_eeprom_read=0
```

- `spi6-2cs` puts CE0 on GPIO18 (FPGA) and CE1 on GPIO27 (CAN). SPI6 SCLK/MOSI/MISO are
  GPIO21/20/19 (ALT3); ArduPilot makes them inputs while the FPGA configures, then gives
  them back to SPI6.
- The HAT has no ID EEPROM (GPIO0/1 are UART2).
- The CAN controller can use the kernel's `mcp251xfd` driver through an overlay (with a
  40 MHz oscillator, INT on GPIO24); ArduPilot then sees it as SocketCAN. Not tested yet.

### Serial ports

| ArduPilot | Port | Pi UART | GPIO |
|---|---|---|---|
| `--serial1` | TELEM1 | UART3 | 4 / 5 |
| `--serial2` | DEBUG / TELEM2 | UART0 (with `disable-bt`) | 14 / 15 |
| `--serial3` | GPS1 | UART2 | 0 / 1 |
| `--serial4` | on-board GNSS | UART5 | 12 / 13 |

Check the `/dev/ttyAMA*` name of each UART on the Pi (`ls -l /dev/serial*`, `dmesg | grep tty`):
the numbering depends on the kernel and the overlays.

## Not done yet

- ADC: the ADS1115 is not fitted on rev A, so there is no board, servo-rail or battery
  voltage. Once fitted, it can use `AnalogIn_ADS1115` (I2C6 @ 0x48).
- The compass rotation, CAN and GNSS PPS.
- This Linux build has not run on the Pi yet (no Linux SD card). The shared
  `AP_IcePilot` driver has, through a QNX HAL prototype with the same glue: on the HAT it
  found the FPGA, rewrote its flash when it held other gateware (and left it alone when it
  matched), measured the clock (48.13 MHz), and drove the RGB and safety LEDs, the buzzer
  and the safety switch. PPM input and the servo pulses still need a receiver and a scope.
- The driver's startup messages are lost: `rcout->init()` runs before the console starts.
