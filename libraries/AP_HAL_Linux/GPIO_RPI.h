#pragma once

#include <stdint.h>
#include "AP_HAL_Linux.h"
#include "GPIO_RPI_HAL.h"

/**
 * @brief Check for valid Raspberry Pi pin range
 *
 * @tparam pin
 * @return uint8_t
 */
template <uint8_t pin> constexpr uint8_t RPI_GPIO_()
{
    static_assert(pin > 1 && pin < 32, "Invalid pin value.");
    return pin;
}


namespace Linux {

/**
 * @brief Class for Raspberry PI GPIO control
 *
 */
class GPIO_RPI : public AP_HAL::GPIO {
public:
    GPIO_RPI();
    void    init() override;
    void    pinMode(uint8_t pin, uint8_t output) override;
    void    pinMode(uint8_t pin, uint8_t output, uint8_t alt) override;
    uint8_t read(uint8_t pin) override;
    void    write(uint8_t pin, uint8_t value) override;
    void    toggle(uint8_t pin) override;

    /* Alternative interface: */
    AP_HAL::DigitalSource* channel(uint16_t n) override;

    /* return true if USB cable is connected */
    bool    usb_connected(void) override;

    /*
      edge interrupts, through the kernel's GPIO character device
      (/dev/gpiochip0): a thread waits for the line events and calls the
      handler with the kernel's timestamp of the edge, so the thread's
      latency does not move it (used for a GPS PPS input)
     */
    bool    attach_interrupt(uint8_t pin, irq_handler_fn_t fn,
                             INTERRUPT_TRIGGER_TYPE mode) override;

private:
    GPIO_RPI_HAL* gpioDriver;

    static constexpr uint8_t MAX_IRQ_PINS = 4;
    struct irq_pin {
        int fd = -1;
        uint8_t pin;
        irq_handler_fn_t fn;
    } _irq[MAX_IRQ_PINS];
    HAL_Semaphore _irq_sem;
    bool _irq_thread_started;
    void _irq_thread();
};

}
