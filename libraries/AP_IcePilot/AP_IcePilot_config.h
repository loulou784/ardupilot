#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

/*
  IcePilot HAT (Raspberry Pi 4 HAT with an iCE5LP4K FPGA) support. A board
  enables it in its hwdef; the defaults below are the rev A wiring.
 */
#ifndef AP_ICEPILOT_ENABLED
#define AP_ICEPILOT_ENABLED 0
#endif

// name of the FPGA in the HAL's SPI device table (Pi SPI6, CE0)
#ifndef AP_ICEPILOT_SPI_DEVICE
#define AP_ICEPILOT_SPI_DEVICE "icepilot_fpga"
#endif

// Pi GPIO numbers: CRESET_B (active low), CDONE, and the chip select of
// the FPGA's configuration flash (only driven while the FPGA is held in reset)
#ifndef AP_ICEPILOT_GPIO_CRESET
#define AP_ICEPILOT_GPIO_CRESET 6
#endif
#ifndef AP_ICEPILOT_GPIO_CDONE
#define AP_ICEPILOT_GPIO_CDONE 17
#endif
#ifndef AP_ICEPILOT_GPIO_FLASH_CS
#define AP_ICEPILOT_GPIO_FLASH_CS 16
#endif

/*
  While the FPGA configures itself from its flash it drives SCK and SI of
  the flash, which share nets with the Pi's SPI6 SCLK, MOSI and MISO. Those
  three pins are made inputs during a reload, then given back to the SPI
  controller with this alternate function (ALT3 = SPI6 on the BCM2711).
  A HAL whose GPIO driver cannot change the pin function sets
  AP_ICEPILOT_GPIO_SPI_SCK to -1: the reload then runs with the pins still
  driven by the SPI controller, through the board's 100 ohm resistors.
 */
#ifndef AP_ICEPILOT_GPIO_SPI_SCK
#define AP_ICEPILOT_GPIO_SPI_SCK 21
#endif
#ifndef AP_ICEPILOT_GPIO_SPI_MOSI
#define AP_ICEPILOT_GPIO_SPI_MOSI 20
#endif
#ifndef AP_ICEPILOT_GPIO_SPI_MISO
#define AP_ICEPILOT_GPIO_SPI_MISO 19
#endif
#ifndef AP_ICEPILOT_GPIO_SPI_ALT
#define AP_ICEPILOT_GPIO_SPI_ALT 3
#endif

/*
  the gateware the firmware carries, in ROMFS: the bitstream, and a text
  file "VVVV BBBB" with its VERSION and BUILD_ID registers in hex. The FPGA
  flash is rewritten at startup only if the FPGA reports different values
 */
#ifndef AP_ICEPILOT_GATEWARE_UPDATE_ENABLED
#define AP_ICEPILOT_GATEWARE_UPDATE_ENABLED AP_ICEPILOT_ENABLED
#endif
#ifndef AP_ICEPILOT_GATEWARE_BIN
#define AP_ICEPILOT_GATEWARE_BIN "icepilot/gateware.bin"
#endif
#ifndef AP_ICEPILOT_GATEWARE_ID
#define AP_ICEPILOT_GATEWARE_ID "icepilot/gateware.id"
#endif
