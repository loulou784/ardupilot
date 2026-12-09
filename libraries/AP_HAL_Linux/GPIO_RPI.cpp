#include <AP_HAL/AP_HAL.h>

#if HAL_LINUX_GPIO_RPI_ENABLED

#include "GPIO.h"
#include "GPIO_RPI.h"
#include "GPIO_RPI_BCM.h"
#include "GPIO_RPI_RP1.h"
#include "Util_RPI.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>
#include <linux/gpio.h>

extern const AP_HAL::HAL& hal;

using namespace Linux;

GPIO_RPI::GPIO_RPI()
{
}

void GPIO_RPI::init()
{
    const LINUX_BOARD_TYPE rpi_version = UtilRPI::from(hal.util)->detect_linux_board_type();

    switch (rpi_version) {
        case LINUX_BOARD_TYPE::RPI_ZERO_1:
        case LINUX_BOARD_TYPE::RPI_2_3_ZERO2:
        case LINUX_BOARD_TYPE::RPI_4:
            gpioDriver = NEW_NOTHROW GPIO_RPI_BCM();
            gpioDriver->init();
            break;
        case LINUX_BOARD_TYPE::RPI_5:
            gpioDriver = NEW_NOTHROW GPIO_RPI_RP1();
            gpioDriver->init();
            break;
        default:
            AP_HAL::panic("Unknown rpi_version, cannot locate peripheral base address");
            return;
    }
}

void GPIO_RPI::pinMode(uint8_t pin, uint8_t output)
{
    gpioDriver->pinMode(pin, output);
}

void GPIO_RPI::pinMode(uint8_t pin, uint8_t output, uint8_t alt)
{
    gpioDriver->pinMode(pin, output, alt);
}

uint8_t GPIO_RPI::read(uint8_t pin)
{
    return gpioDriver->read(pin);
}

void GPIO_RPI::write(uint8_t pin, uint8_t value)
{
    gpioDriver->write(pin, value);
}

void GPIO_RPI::toggle(uint8_t pin)
{
    gpioDriver->toggle(pin);
}

/* Alternative interface: */
AP_HAL::DigitalSource* GPIO_RPI::channel(uint16_t n)
{
    return NEW_NOTHROW DigitalSource(n);
}

bool GPIO_RPI::usb_connected(void)
{
    return false;
}

bool GPIO_RPI::attach_interrupt(uint8_t pin, irq_handler_fn_t fn,
                                INTERRUPT_TRIGGER_TYPE mode)
{
    WITH_SEMAPHORE(_irq_sem);

    // drop the pin's current interrupt, if any
    for (auto &irq : _irq) {
        if (irq.fd >= 0 && irq.pin == pin) {
            close(irq.fd);
            irq.fd = -1;
        }
    }
    if (fn == nullptr || mode == INTERRUPT_NONE) {
        return true;
    }

    struct irq_pin *slot = nullptr;
    for (auto &irq : _irq) {
        if (irq.fd < 0) {
            slot = &irq;
            break;
        }
    }
    if (slot == nullptr) {
        return false;
    }

    // the Pi's GPIO lines are offsets 0-53 (Pi 0-4) or 0-27 (Pi 5) of
    // gpiochip0, numbered as the BCM GPIOs
    const int chip = open("/dev/gpiochip0", O_RDONLY | O_CLOEXEC);
    if (chip < 0) {
        return false;
    }
    struct gpio_v2_line_request req {};
    req.offsets[0] = pin;
    req.num_lines = 1;
    req.event_buffer_size = 16;
    strncpy(req.consumer, "ardupilot", sizeof(req.consumer) - 1);
    req.config.flags = GPIO_V2_LINE_FLAG_INPUT;
    if (mode == INTERRUPT_RISING || mode == INTERRUPT_BOTH) {
        req.config.flags |= GPIO_V2_LINE_FLAG_EDGE_RISING;
    }
    if (mode == INTERRUPT_FALLING || mode == INTERRUPT_BOTH) {
        req.config.flags |= GPIO_V2_LINE_FLAG_EDGE_FALLING;
    }
    const int ret = ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &req);
    close(chip);
    if (ret < 0 || req.fd < 0) {
        return false;
    }
    slot->pin = pin;
    slot->fn = fn;
    slot->fd = req.fd;

    if (!_irq_thread_started) {
        _irq_thread_started = hal.scheduler->thread_create(
            FUNCTOR_BIND_MEMBER(&GPIO_RPI::_irq_thread, void), "gpio_irq",
            4096, AP_HAL::Scheduler::PRIORITY_RCIN, 1);
    }
    return _irq_thread_started;
}

void GPIO_RPI::_irq_thread()
{
    while (true) {
        struct pollfd fds[MAX_IRQ_PINS];
        uint8_t n = 0;
        {
            WITH_SEMAPHORE(_irq_sem);
            for (const auto &irq : _irq) {
                if (irq.fd >= 0) {
                    fds[n].fd = irq.fd;
                    fds[n].events = POLLIN;
                    fds[n].revents = 0;
                    n++;
                }
            }
        }
        if (n == 0) {
            hal.scheduler->delay(100);
            continue;
        }
        // wake now and then to pick up pins attached later
        if (poll(fds, n, 100) <= 0) {
            continue;
        }
        for (uint8_t i = 0; i < n; i++) {
            if (!(fds[i].revents & POLLIN)) {
                continue;
            }
            struct gpio_v2_line_event ev;
            if (::read(fds[i].fd, &ev, sizeof(ev)) != sizeof(ev)) {
                continue;
            }
            // the event's timestamp is CLOCK_MONOTONIC, as AP_HAL's clock:
            // take its age off micros()
            struct timespec ts;
            clock_gettime(CLOCK_MONOTONIC, &ts);
            const uint64_t now_ns = uint64_t(ts.tv_sec) * 1000000000ULL + ts.tv_nsec;
            const uint32_t age_us = now_ns > ev.timestamp_ns ? (now_ns - ev.timestamp_ns) / 1000U : 0;
            const uint32_t timestamp_us = AP_HAL::micros() - age_us;
            const bool high = ev.id == GPIO_V2_LINE_EVENT_RISING_EDGE;

            irq_handler_fn_t fn = nullptr;
            uint8_t pin = 0;
            {
                WITH_SEMAPHORE(_irq_sem);
                for (const auto &irq : _irq) {
                    if (irq.fd == fds[i].fd) {
                        fn = irq.fn;
                        pin = irq.pin;
                    }
                }
            }
            if (fn) {
                fn(pin, high, timestamp_us);
            }
        }
    }
}

#endif  // HAL_LINUX_GPIO_RPI_ENABLED
