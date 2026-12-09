/*
  IcePilot FPGA: reset, reload, and update of the gateware in its
  configuration flash (MX25L3233F, 4 MB SPI-NOR).

  The flash shares the Pi's SPI6 bus with the FPGA, with its own chip
  select on a Pi GPIO. It is only ours while CRESET_B is held low: the FPGA
  then keeps its SPI pins high-impedance. When CRESET_B rises, the FPGA
  reads its bitstream from the flash as SPI master (about 50 ms), then puts
  the flash into deep power-down, so any later flash access must start
  with RES (0xAB).

  The firmware carries the gateware in ROMFS, with its VERSION and
  BUILD_ID. At startup the flash is only rewritten if the FPGA does not
  report the same two values (or does not answer at all), and even then
  only if the flash content differs.
 */
#include "AP_IcePilot.h"

#if AP_ICEPILOT_ENABLED

#include <stdio.h>

#include <AP_Math/AP_Math.h>
#include <AP_ROMFS/AP_ROMFS.h>

extern const AP_HAL::HAL &hal;

// CDONE after CRESET_B rises: about 50 ms on rev A
#define ICEPILOT_CDONE_TIMEOUT_MS 500

// SPI-NOR commands
#define FLASH_CMD_RES           0xAB    // release from deep power-down
#define FLASH_CMD_JEDEC_ID      0x9F
#define FLASH_CMD_READ          0x03
#define FLASH_CMD_WREN          0x06
#define FLASH_CMD_RDSR          0x05
#define FLASH_CMD_PAGE_PROGRAM  0x02
#define FLASH_CMD_BLOCK_ERASE   0xD8    // 64 kB
#define FLASH_SR_WIP            0x01
#define FLASH_PAGE_SIZE         256U
#define FLASH_BLOCK_SIZE        65536U
// MX25L3233F maximums: 2 s per 64 kB block erase, 3 ms per page program
#define FLASH_ERASE_TIMEOUT_MS  3000
#define FLASH_PROGRAM_TIMEOUT_MS 10

void AP_IcePilot::_gpio_init()
{
    // CRESET_B high (FPGA running) before the pin becomes an output, so
    // that it does not glitch low
    hal.gpio->write(AP_ICEPILOT_GPIO_CRESET, 1);
    hal.gpio->pinMode(AP_ICEPILOT_GPIO_CRESET, HAL_GPIO_OUTPUT);
    hal.gpio->pinMode(AP_ICEPILOT_GPIO_CDONE, HAL_GPIO_INPUT);
    // the flash chip select floats high (board pull-up) unless we flash
    hal.gpio->pinMode(AP_ICEPILOT_GPIO_FLASH_CS, HAL_GPIO_INPUT);
}

/*
  while the FPGA configures, it drives the flash's SCK and SI, which are
  also the Pi's SPI SCLK and MOSI: make the Pi's pins inputs, then give
  them back to the SPI controller
 */
void AP_IcePilot::_release_spi_pins(bool release)
{
#if AP_ICEPILOT_GPIO_SPI_SCK >= 0
    const uint8_t pins[] { AP_ICEPILOT_GPIO_SPI_SCK, AP_ICEPILOT_GPIO_SPI_MOSI, AP_ICEPILOT_GPIO_SPI_MISO };
    for (uint8_t pin : pins) {
        if (release) {
            hal.gpio->pinMode(pin, HAL_GPIO_INPUT);
        } else {
            hal.gpio->pinMode(pin, HAL_GPIO_ALT, AP_ICEPILOT_GPIO_SPI_ALT);
        }
    }
#endif
}

/*
  pulse CRESET_B and wait for CDONE: the FPGA reloads its gateware from
  the flash. Called with the bus semaphore held, so nothing else uses the
  bus meanwhile
 */
bool AP_IcePilot::_reload()
{
    // the flash CS must be high when CRESET_B rises, or the FPGA waits for
    // a bitstream as an SPI slave; the board pull-up holds it high
    hal.gpio->pinMode(AP_ICEPILOT_GPIO_FLASH_CS, HAL_GPIO_INPUT);
    _release_spi_pins(true);

    hal.gpio->write(AP_ICEPILOT_GPIO_CRESET, 0);
    hal.scheduler->delay(2);
    hal.gpio->write(AP_ICEPILOT_GPIO_CRESET, 1);

    const uint32_t start_ms = AP_HAL::millis();
    bool done = false;
    while (AP_HAL::millis() - start_ms < ICEPILOT_CDONE_TIMEOUT_MS) {
        if (hal.gpio->read(AP_ICEPILOT_GPIO_CDONE)) {
            done = true;
            break;
        }
        hal.scheduler->delay(1);
    }
    const uint32_t load_ms = AP_HAL::millis() - start_ms;
    // the gateware holds its core in reset for a few clocks after CDONE
    hal.scheduler->delay(5);
    _release_spi_pins(false);

    if (done) {
        DEV_PRINTF("IcePilot: FPGA loaded from flash in %u ms\n", unsigned(load_ms));
    } else {
        DEV_PRINTF("IcePilot: FPGA CDONE still low %u ms after reset\n", unsigned(load_ms));
    }
    return done;
}

bool AP_IcePilot::embedded_gateware_id(uint16_t &version, uint16_t &build_id)
{
    uint32_t size;
    const uint8_t *id = AP_ROMFS::find_decompress(AP_ICEPILOT_GATEWARE_ID, size);
    if (id == nullptr) {
        return false;
    }
    // "VVVV BBBB", hex; ROMFS data is null-terminated
    unsigned v, b;
    const bool ok = sscanf((const char *)id, "%x %x", &v, &b) == 2 && v <= 0xFFFF && b <= 0xFFFF;
    AP_ROMFS::free(id);
    if (ok) {
        version = v;
        build_id = b;
    }
    return ok;
}

/*
  compare the FPGA with the gateware in ROMFS, and update the flash if
  they differ. fpga_ok: _probe() passed, so _version and _build_id are the
  FPGA's. Returns whether a working FPGA is there afterwards
 */
bool AP_IcePilot::_check_gateware(bool fpga_ok)
{
#if AP_ICEPILOT_GATEWARE_UPDATE_ENABLED
    uint16_t version, build_id;
    if (!embedded_gateware_id(version, build_id)) {
        DEV_PRINTF("IcePilot: no gateware in this firmware, FPGA not checked\n");
        return fpga_ok;
    }
    if (fpga_ok && _version == version && _build_id == build_id) {
        DEV_PRINTF("IcePilot: FPGA gateware %04x build %04x matches the firmware\n", version, build_id);
        return true;
    }
    if (fpga_ok) {
        DEV_PRINTF("IcePilot: FPGA gateware %04x build %04x, firmware has %04x build %04x: updating\n",
                   _version, _build_id, version, build_id);
    } else {
        DEV_PRINTF("IcePilot: FPGA not working, writing gateware %04x build %04x\n", version, build_id);
    }

    uint32_t size;
    const uint8_t *image = AP_ROMFS::find_decompress(AP_ICEPILOT_GATEWARE_BIN, size);
    if (image == nullptr) {
        DEV_PRINTF("IcePilot: %s missing from ROMFS\n", AP_ICEPILOT_GATEWARE_BIN);
        return fpga_ok;
    }
    const bool written = _update_flash(image, size);
    AP_ROMFS::free(image);

    // load whatever the flash now holds
    if (!_reload() || !_probe()) {
        DEV_PRINTF("IcePilot: FPGA not working after the update\n");
        return false;
    }
    if (!written || _version != version || _build_id != build_id) {
        DEV_PRINTF("IcePilot: FPGA now reports %04x build %04x\n", _version, _build_id);
    }
    return true;
#else
    return fpga_ok;
#endif
}

// one flash command, framed by the flash chip select
bool AP_IcePilot::_flash_cmd(const uint8_t *send, uint32_t send_len, uint8_t *recv, uint32_t recv_len)
{
    hal.gpio->write(AP_ICEPILOT_GPIO_FLASH_CS, 0);
    const bool ok = _dev->transfer(send, send_len, recv, recv_len);
    hal.gpio->write(AP_ICEPILOT_GPIO_FLASH_CS, 1);
    return ok;
}

bool AP_IcePilot::_flash_wait_ready(uint32_t timeout_ms)
{
    const uint8_t cmd = FLASH_CMD_RDSR;
    const uint32_t start_us = AP_HAL::micros();
    do {
        uint8_t sr = 0xFF;
        if (_flash_cmd(&cmd, 1, &sr, 1) && !(sr & FLASH_SR_WIP)) {
            return true;
        }
        hal.scheduler->delay_microseconds(200);
    } while (AP_HAL::micros() - start_us < timeout_ms * 1000U);
    return false;
}

bool AP_IcePilot::_flash_read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    const uint8_t cmd[] { FLASH_CMD_READ, uint8_t(addr >> 16), uint8_t(addr >> 8), uint8_t(addr) };
    return _flash_cmd(cmd, sizeof(cmd), buf, len);
}

/*
  write image at address 0 of the flash, with the FPGA held in reset.
  Leaves the FPGA in reset: the caller reloads it
 */
bool AP_IcePilot::_update_flash(const uint8_t *image, uint32_t size)
{
    // hold the FPGA in reset: its SPI pins go high-impedance
    hal.gpio->write(AP_ICEPILOT_GPIO_CRESET, 0);
    hal.gpio->write(AP_ICEPILOT_GPIO_FLASH_CS, 1);
    hal.gpio->pinMode(AP_ICEPILOT_GPIO_FLASH_CS, HAL_GPIO_OUTPUT);
    hal.scheduler->delay(1);

    bool ok = false;
    uint8_t page[4 + FLASH_PAGE_SIZE];
    uint8_t buf[FLASH_PAGE_SIZE];
    bool same = true;

    do {
        // the FPGA left the flash in deep power-down: wake it (tRES1 30 us)
        const uint8_t res = FLASH_CMD_RES;
        _flash_cmd(&res, 1, nullptr, 0);
        hal.scheduler->delay_microseconds(100);

        const uint8_t jedec_cmd = FLASH_CMD_JEDEC_ID;
        uint8_t jedec[3] {};
        if (!_flash_cmd(&jedec_cmd, 1, jedec, sizeof(jedec)) ||
            jedec[0] == 0x00 || jedec[0] == 0xFF) {
            DEV_PRINTF("IcePilot: no FPGA flash (JEDEC ID %02x %02x %02x)\n", jedec[0], jedec[1], jedec[2]);
            break;
        }
        // the third byte is log2 of the size in bytes on most SPI-NOR
        if (jedec[2] >= 0x10 && jedec[2] <= 0x20 && (1ULL << jedec[2]) < size) {
            DEV_PRINTF("IcePilot: FPGA flash too small for %u bytes\n", unsigned(size));
            break;
        }

        // nothing to write if the flash already holds this image
        for (uint32_t addr = 0; addr < size && same; addr += FLASH_PAGE_SIZE) {
            const uint32_t n = MIN(FLASH_PAGE_SIZE, size - addr);
            same = _flash_read(addr, buf, n) && memcmp(buf, &image[addr], n) == 0;
        }
        if (same) {
            DEV_PRINTF("IcePilot: FPGA flash already holds this gateware, not rewritten\n");
            break;
        }

        DEV_PRINTF("IcePilot: flash %02x %02x %02x, writing %u bytes\n",
                   jedec[0], jedec[1], jedec[2], unsigned(size));
        const uint8_t wren = FLASH_CMD_WREN;
        bool failed = false;
        for (uint32_t addr = 0; addr < size && !failed; addr += FLASH_BLOCK_SIZE) {
            const uint8_t erase[] { FLASH_CMD_BLOCK_ERASE, uint8_t(addr >> 16), uint8_t(addr >> 8), uint8_t(addr) };
            failed = !_flash_cmd(&wren, 1, nullptr, 0) ||
                !_flash_cmd(erase, sizeof(erase), nullptr, 0) ||
                !_flash_wait_ready(FLASH_ERASE_TIMEOUT_MS);
        }
        if (failed) {
            DEV_PRINTF("IcePilot: FPGA flash erase failed\n");
            break;
        }
        for (uint32_t addr = 0; addr < size && !failed; addr += FLASH_PAGE_SIZE) {
            const uint32_t n = MIN(FLASH_PAGE_SIZE, size - addr);
            page[0] = FLASH_CMD_PAGE_PROGRAM;
            page[1] = addr >> 16;
            page[2] = addr >> 8;
            page[3] = addr;
            memcpy(&page[4], &image[addr], n);
            failed = !_flash_cmd(&wren, 1, nullptr, 0) ||
                !_flash_cmd(page, 4 + n, nullptr, 0) ||
                !_flash_wait_ready(FLASH_PROGRAM_TIMEOUT_MS);
        }
        if (failed) {
            DEV_PRINTF("IcePilot: FPGA flash program failed\n");
            break;
        }
        for (uint32_t addr = 0; addr < size && !failed; addr += FLASH_PAGE_SIZE) {
            const uint32_t n = MIN(FLASH_PAGE_SIZE, size - addr);
            failed = !_flash_read(addr, buf, n) || memcmp(buf, &image[addr], n) != 0;
            if (failed) {
                DEV_PRINTF("IcePilot: FPGA flash verify failed at 0x%06x\n", unsigned(addr));
            }
        }
        if (failed) {
            break;
        }
        DEV_PRINTF("IcePilot: FPGA flash written and verified\n");
        ok = true;
    } while (false);

    // the chip select floats high again for the reload
    hal.gpio->pinMode(AP_ICEPILOT_GPIO_FLASH_CS, HAL_GPIO_INPUT);
    return ok;
}

#endif // AP_ICEPILOT_ENABLED
