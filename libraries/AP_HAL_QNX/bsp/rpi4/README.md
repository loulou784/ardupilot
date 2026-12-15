# Raspberry Pi 4 BSP driver fixes

`AP_HAL_QNX` reaches the IcePilot HAT's sensors through the QNX SPI and I²C
drivers of the Raspberry Pi 4 BSP, `spi-bcm2711` and `i2c-bcm2711`. The stock
drivers in BSP `BSP_raspberrypi-bcm2711-rpi4_be-800` (SVN 1028919, build 670)
lose transfers, so ArduPilot sees timeouts on almost every short SPI transfer
and intermittent I²C failures under load. Apply these patches and rebuild both
drivers before running the `qnx-icepilot` board. The SITL boards don't need
them.

The BSP sources are Apache 2.0 (BlackBerry Limited). Every change is marked
`IcePilot fix` in the source.

## What the patches fix

`spi-bcm2711.patch` (`xfer.c`, `wait.c`, `dma.c`):

- **Lost completion:** `xfer()` started a transfer, then waited on a condition
  variable without checking whether it was already done. Short transfers fit
  in the FIFO, the interrupt thread often finished them first, and its signal
  was lost: nearly every transfer of 64 bytes or less returned `ETIMEDOUT`
  after about 1 ms. The transfer is now marked pending before it starts, and
  the wait checks that flag before blocking.
- **Timeout:** the timeout multiplied the whole-transfer time by the length
  again (1 kB at 10 MHz waited 42 s). It is now 50 times the transfer time
  plus 1 ms.
- **Overflow:** the transfer time is computed in 64 bits; it overflowed above
  4294 bytes.
- **Shared clock:** the controller has one clock for all its chip selects, and
  the driver set it only when the configured device's rate changed, so a
  device could run at another device's rate. The clock is now set on every
  transfer, for PIO and DMA.

`i2c-bcm2711.patch` (`send.c`, `recv.c`, `wait.c`): the same lost-completion
race. The status is cleared before each transfer, and the wait only blocks
while no result has arrived.

Measured on the Pi after the fix, SPI at 10 MHz: 1 byte about 23 µs, 16 bytes
about 38 µs, with no timeouts.

## Build

Needs QNX SDP 8.0 and the BSP zip from the QNX Software Center.

```bash
source ~/qnx800/qnxsdp-env.sh
mkdir rpi4-bsp && cd rpi4-bsp
unzip ~/qnx800/bsp/BSP_raspberrypi-bcm2711-rpi4_be-800_SVN1028919_JBN670.zip
patch -p1 < <ardupilot>/libraries/AP_HAL_QNX/bsp/rpi4/spi-bcm2711.patch
patch -p1 < <ardupilot>/libraries/AP_HAL_QNX/bsp/rpi4/i2c-bcm2711.patch
make -C src hinstall
make -C src/hardware/spi EXTRA_LIBVPATH=$PWD/prebuilt/aarch64le/usr/lib
make -C src/hardware/i2c EXTRA_LIBVPATH=$PWD/prebuilt/aarch64le/usr/lib
ntoaarch64-strip -o spi-bcm2711 src/hardware/spi/bcm2711/aarch64/le/spi-bcm2711
ntoaarch64-strip -o i2c-bcm2711 src/hardware/i2c/bcm2711/aarch64/le/i2c-bcm2711
```

`make -C src hinstall` installs the BSP's public headers into `install/`;
without it the SPI driver fails on `aarch64/bcm2711.h`. The stripped
drivers, `spi-bcm2711` and `i2c-bcm2711`, are left in `rpi4-bsp/`.

## Bring up the HAT on the stock QNX image

`icepilot-setup.sh` sets up the HAT after the stock QNX 8.0 Raspberry Pi 4
image has booted, so you don't need a custom boot image, and it changes
nothing on the card. It runs everything from one folder:

| File | What it is |
|---|---|
| `spi-bcm2711`, `i2c-bcm2711` | The fixed drivers, built above |
| `spi-icepilot.conf` | The HAT's SPI devices (table below) |
| `icepilot-fpga-boot` | Reloads the FPGA from its flash, then gives SPI6 back to the Pi |
| `dev-can-mcp251xfd` | The CAN driver, from [../../drivers/dev-can-mcp251xfd](../../drivers/dev-can-mcp251xfd/README.md) |
| `devc-serpl011` | The UART driver. The stock image doesn't include it; it comes with the QNX SDP |
| `icepilot-setup.sh` | Runs the steps below |

Build `icepilot-fpga-boot` and the CAN driver, then copy everything to the Pi:

```bash
source ~/qnx800/qnxsdp-env.sh
R=<ardupilot>/libraries/AP_HAL_QNX
qcc -Vgcc_ntoaarch64le -O2 -Wall -Wextra -s -o icepilot-fpga-boot $R/bsp/rpi4/icepilot-fpga-boot.c
make -C $R/drivers/dev-can-mcp251xfd
ssh qnxuser@<pi> mkdir -p /data/icepilot
scp spi-bcm2711 i2c-bcm2711 icepilot-fpga-boot $R/bsp/rpi4/spi-icepilot.conf \
    $R/bsp/rpi4/icepilot-setup.sh $R/drivers/dev-can-mcp251xfd/dev-can-mcp251xfd \
    $QNX_TARGET/aarch64le/sbin/devc-serpl011 \
    qnxuser@<pi>:/data/icepilot/
```

On the first boot of a freshly flashed card, SSH only starts after several
minutes of first-boot setup: "Connection refused" until then is normal.

The HAT has no ID EEPROM, and GPIO0/1 carry UART2, so stop the Pi firmware
from probing them: add this line to `config.txt` on the card's FAT partition.

```text
force_eeprom_read=0
```

After every boot, run the script as root on the Pi:

```bash
cd /data/icepilot && sudo sh icepilot-setup.sh
```

It does what the IcePilot boot image does at startup:

1. Stops the stock `spi-bcm2711`, the stock I2C1 driver, and `io-snd`, the
   audio driver, which holds GPIO18-21 for PCM audio. The stock I2C0 driver
   serves the camera connector and is left alone.
2. Sets the HAT's pins with the stock `gpio-bcm2711` tool: UART2, 3 and 5,
   I2C1, I2C6, SPI0, SPI6 CE1, and the FPGA and CAN control lines. GPIO16,
   the FPGA flash chip select, gets a pull-up. At reset it has a pull-down,
   which would make the FPGA wait as an SPI slave instead of loading.
3. Runs `icepilot-fpga-boot`. If the FPGA doesn't configure, it is held in
   reset with its outputs off, and SPI6 still serves CAN.
4. Starts the fixed SPI driver with `spi-icepilot.conf`, I2C1 and I2C6 at
   400 kHz, UART2, 3 and 5 (`/dev/ser2`, `ser3`, `ser5`), `rpi_gpio` if it
   isn't running, and the CAN driver (`/dev/can1`).

Then start ArduPilot as root, built with `--board qnx-icepilot`:

```bash
sudo ./ardurover --serial0 tcp:0.0.0.0:5760 --serial1 /dev/ser3 --serial3 /dev/ser5 --serial4 /dev/ser2
```

The script only runs once per boot. Nothing restarts the drivers or
ArduPilot if they exit, and a reboot asked by the ground station stops
ArduPilot. The IcePilot boot image runs both under SLM with restarts.

## Install the drivers in /system/bin instead

To use the fixed drivers for everything on the card, not only from the
setup script, copy them over the stock ones, keeping a backup, then reboot:

```bash
scp spi-bcm2711 i2c-bcm2711 qnxuser@<pi>:/tmp/
ssh qnxuser@<pi>
sudo cp /system/bin/spi-bcm2711 /system/bin/spi-bcm2711.stock
sudo cp /system/bin/i2c-bcm2711 /system/bin/i2c-bcm2711.stock
sudo cp /tmp/spi-bcm2711 /tmp/i2c-bcm2711 /system/bin/
sudo shutdown        # on QNX this reboots
```

To go back to the stock drivers, copy the `.stock` files back and reboot.

`/proc/boot` comes before `/system/bin` in `PATH`. If your boot image carries
its own `spi-bcm2711` or `i2c-bcm2711` in `/proc/boot`, that copy runs
instead: put the fixed drivers in the boot image and rebuild it.

## SPI devices for the IcePilot HAT

`spi-icepilot.conf` declares the SPI devices that `AP_HAL_QNX` and the CAN
driver open:

| Device | Bus, chip select | Clock |
|---|---|---|
| `spi0/imu1`, `spi0/imu2` | SPI0, CE0 and CE1 | 10 MHz |
| `spi6/fpga` | SPI6, CE0 | 7.8125 MHz |
| `spi6/can` | SPI6, CE1 (GPIO27) | 10 MHz |
| `spi6/flash` | SPI6, FPGA configuration flash | 10 MHz |

## Check

Check which drivers are running, and with which arguments:

```bash
sudo pidin arg | grep -E "spi-bcm2711|i2c-bcm2711|serpl011|dev-can"
```

The pins can be read back with `gpio-bcm2711 get 0-27`.
