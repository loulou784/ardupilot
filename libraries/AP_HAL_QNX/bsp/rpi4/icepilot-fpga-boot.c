/*
 * icepilot-fpga-boot: reload the IcePilot FPGA from its flash at boot, then
 * hand SPI6 to spi-bcm2711.
 *
 * The iCE5LP4K loads itself from its SPI flash, as SPI master on the same
 * wires as the Pi's SPI6, so GPIO18-21 must be inputs while it loads (they
 * are at reset, and the stock QNX pin table leaves them alone).  Power-rail
 * order is not guaranteed for the FPGA, so it is always reloaded once here:
 *   1. GPIO18-21 (SPI6) and GPIO16 (flash CS#) are inputs: the FPGA must
 *      see the flash, and GPIO16 low at release would put it in SPI-slave
 *      configuration mode
 *   2. CRESET_B (GPIO6) low for 2 ms, then released (board 10k pull-up)
 *   3. wait up to 500 ms for CDONE (GPIO17) high; retry once
 *   4. GPIO18-21 back to SPI6 (ALT3), for spi-bcm2711 to start after this
 * If the FPGA does not configure, CRESET_B stays low: the FPGA is held in
 * reset with its pins Hi-Z, its servo outputs stay off (SERVO_OE has a
 * pull-down), and SPI6 still works for the CAN controller.
 *
 * Runs as root (it maps the GPIO registers); exit status 0 when CDONE rose.
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <sys/mman.h>

#define GPIO_BASE   0xfe200000u
#define GPFSEL(n)   ((n) / 10)              /* word index */
#define GPSET0      (0x1c / 4)
#define GPCLR0      (0x28 / 4)
#define GPLEV0      (0x34 / 4)

#define FSEL_INPUT  0u
#define FSEL_OUTPUT 1u
#define FSEL_ALT3   7u

#define PIN_CRESET  6
#define PIN_FLASHCS 16
#define PIN_CDONE   17

static volatile uint32_t *gpio;

static void fsel(unsigned pin, unsigned f)
{
    volatile uint32_t *r = &gpio[GPFSEL(pin)];
    const unsigned sh = (pin % 10) * 3;
    *r = (*r & ~(7u << sh)) | (f << sh);
}

static int level(unsigned pin) { return (gpio[GPLEV0] >> pin) & 1; }

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void sleep_ms(unsigned ms)
{
    struct timespec ts = { ms / 1000, (ms % 1000) * 1000000L };
    nanosleep(&ts, NULL);
}

/* one reset pulse; returns the load time in ms, -1 if CDONE did not rise
   within 500 ms, -2 if it did not go low during reset (no FPGA, or CDONE
   stuck high) */
static int load(void)
{
    gpio[GPCLR0] = 1u << PIN_CRESET;        /* level first, then drive it */
    fsel(PIN_CRESET, FSEL_OUTPUT);
    sleep_ms(2);
    const int cdone_in_reset = level(PIN_CDONE);
    fsel(PIN_CRESET, FSEL_INPUT);           /* released: board pull-up */
    const uint64_t t0 = now_ms();
    if (cdone_in_reset) {
        return -2;
    }
    while (now_ms() - t0 < 500) {
        if (level(PIN_CDONE)) {
            return (int)(now_ms() - t0);
        }
        sleep_ms(1);
    }
    return -1;
}

int main(int argc, char **argv)
{
    (void)argc; (void)argv;
    void *p = mmap_device_memory(NULL, 0x100, PROT_READ | PROT_WRITE | PROT_NOCACHE, 0, GPIO_BASE);
    if (p == MAP_FAILED) {
        perror("icepilot-fpga-boot: mmap_device_memory");
        return 2;
    }
    gpio = p;

    for (unsigned pin = 18; pin <= 21; pin++) {
        fsel(pin, FSEL_INPUT);
    }
    fsel(PIN_FLASHCS, FSEL_INPUT);
    fsel(PIN_CDONE, FSEL_INPUT);

    static const char *const why[] = { "", "CDONE did not rise within 500 ms",
                                       "CDONE stayed high during reset (no FPGA?)" };
    int ms = load();
    if (ms < 0) {
        printf("icepilot-fpga-boot: %s, retrying\n", why[-ms]);
        ms = load();
    }
    if (ms < 0) {
        /* hold the FPGA in reset: its pins Hi-Z, outputs off */
        gpio[GPCLR0] = 1u << PIN_CRESET;
        fsel(PIN_CRESET, FSEL_OUTPUT);
        printf("icepilot-fpga-boot: %s; FPGA held in reset (GPIO6 low)\n", why[-ms]);
    } else {
        printf("icepilot-fpga-boot: FPGA configured in %d ms\n", ms);
    }

    for (unsigned pin = 18; pin <= 21; pin++) {
        fsel(pin, FSEL_ALT3);
    }
    return ms < 0 ? 1 : 0;
}
