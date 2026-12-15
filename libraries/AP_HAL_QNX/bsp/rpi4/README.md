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

## Install

On the QNX Raspberry Pi 4 image the drivers run from `/system/bin`. Copy the
new ones over the stock ones, keeping a backup, then reboot:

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

Start the fixed driver with it, as root:

```bash
spi-bcm2711 -c spi-icepilot.conf
```

SPI6 also needs GPIO18-21 and 27 set to their SPI function, which the
IcePilot boot image does. The CAN driver is in
[../../drivers/dev-can-mcp251xfd](../../drivers/dev-can-mcp251xfd/README.md).

## Check

After the reboot, check that the new drivers are the ones running:

```bash
sudo pidin arg | grep -E "spi-bcm2711|i2c-bcm2711"
```
