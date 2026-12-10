#pragma once

#include "AP_IcePilot_config.h"

#if AP_ICEPILOT_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/Semaphores.h>
#include <AP_HAL/SPIDevice.h>

/*
  The IcePilot HAT's FPGA (iCE5LP4K), an SPI slave on the Pi's SPI6 CE0. It
  drives the 16 servo outputs, decodes the PPM input, reads the safety
  button and drives the safety LED, the RGB LED and the buzzer, like the RC
  coprocessors of other boards (Navio2's RCIO, the Cube's IOMCU).

  This class only uses the AP_HAL SPI and GPIO interfaces, so every HAL
  that runs on the Pi (Linux, QNX) can use it. The HAL glue is small:
  AP_IcePilot_RCOutput as hal.rcout, RC input from get_rcin(), the buzzer
  from set_buzzer_hz(), the safety state from AP_IcePilot_RCOutput.

  At startup, init() checks the FPGA's protocol version and build ID
  against the gateware embedded in ROMFS, and rewrites the FPGA's
  configuration flash only if they differ (see AP_IcePilot_Gateware.cpp).

  All SPI traffic is on the SPI bus thread, in one periodic callback at
  200 Hz: the other threads only set and read the values kept here. Each
  run writes the outputs if they changed (and at least every 20 ms from
  startup, so that the FPGA's 100 ms watchdog neither stops the pulses
  nor drops SERVO_OE, and the safety LED shows LEDS rather than the
  FPGA's own breathing), writes
  CONTROL, LEDS and BUZZER if they changed, and reads STATUS; every other
  run also reads the PPM channels, and twice a second it samples the FPGA's
  clock counter.

  Clock: rev A boards run the FPGA from its internal oscillator, which is
  off by a few tenths of a percent and drifts with temperature. The FPGA
  counts every time in its own clock, so the pulse widths, PPM values and
  buzzer period are scaled here by the measured clock.

  Protocol: docs/spi-protocol.md of the IcePilot gateware, version 2.2.
 */
class AP_IcePilot {
public:
    AP_IcePilot();

    CLASS_NO_COPY(AP_IcePilot);

    static AP_IcePilot *get_singleton() { return _singleton; }

    // finds the FPGA, updates its gateware if needed, and starts the bus
    // callback. Called by the first HAL driver that needs the FPGA, from
    // the main thread while the HAL starts; later calls return the first
    // result. False if there is no working FPGA: then the calls below do
    // nothing
    bool init();
    bool present() const { return _present; }

    // the 16 outputs: pulse width in us, 0 = no pulses. set_output()
    // stages a value, push_outputs() sends all the staged ones at once
    static constexpr uint8_t NUM_OUTPUTS = 16;
    void set_output(uint8_t ch, uint16_t period_us);
    void push_outputs();
    // SERVO_OE (CONTROL.OUT_EN): the FPGA raises it once outputs have
    // been written
    void set_outputs_enabled(bool enabled);

    // the LEDS register bits
    enum class Led : uint8_t {
        SAFETY     = 0,
        RGB_RED    = 1,
        RGB_GREEN  = 2,
        RGB_BLUE   = 3,
    };
    void set_led(Led led, bool on);
    bool get_led(Led led) const;
    void set_rgb(bool red, bool green, bool blue);

    // buzzer tone, 50 % duty; 0 = silent
    void set_buzzer_hz(float hz);

    // debounced safety button, as last read (at 200 Hz)
    bool safety_pressed() const;

    // the PPM channels of the last good frame, in us, and the time the
    // frame was read; false before the first frame
    bool get_rcin(uint16_t *values, uint8_t &num, uint32_t &frame_ms);

    // measured FPGA core clock in Hz, 0 until the first measurement
    float clock_hz() const;

    uint16_t version() const { return _version; }
    uint16_t build_id() const { return _build_id; }
    uint32_t error_count() const { return __atomic_load_n(&_errors, __ATOMIC_RELAXED); }
    uint16_t status() const { return __atomic_load_n(&_status, __ATOMIC_RELAXED); }

    // gateware embedded in the firmware: VERSION and BUILD_ID, false if none
    static bool embedded_gateware_id(uint16_t &version, uint16_t &build_id);

    // the nominal core clock, in which the FPGA counts its microseconds
    static constexpr float NOMINAL_CLOCK_HZ = 48e6f;

private:
    static AP_IcePilot *_singleton;

    // registers (word addresses), protocol 2.2
    enum Reg : uint8_t {
        REG_ID_LO       = 0x00,
        REG_VERSION     = 0x02,
        REG_SCRATCH     = 0x03,
        REG_STATUS      = 0x04,
        REG_CONTROL     = 0x05,
        REG_LEDS        = 0x06,
        REG_BUZZER      = 0x07,
        REG_CLK_CNT_LO  = 0x08,
        REG_BUILD_ID    = 0x0F,
        REG_CH1         = 0x10,
        REG_RCIN_STATUS = 0x20,
    };
    enum StatusBit : uint16_t {
        STATUS_SAFETY_SW      = 1U << 0,
        STATUS_WDT_TRIPPED    = 1U << 1,
        STATUS_SERVO_OE       = 1U << 2,
        STATUS_VALUES_WRITTEN = 1U << 3,
        STATUS_CLK_INTERNAL   = 1U << 4,
        STATUS_VALID_MASK     = 0x001F,
    };

    // register access, with the bus semaphore held
    bool _read(uint8_t reg, uint16_t *values, uint8_t n);
    bool _write(uint8_t reg, const uint16_t *values, uint8_t n);
    // ID, protocol major version and a SCRATCH round trip; fills _version
    // and _build_id
    bool _probe();
    void _timer();
    void _sample_clock(uint32_t now_ms);

    // AP_IcePilot_Gateware.cpp: CRESET, reload, flash update
    void _gpio_init();
    void _release_spi_pins(bool release);
    bool _reload();
    bool _check_gateware(bool fpga_ok);
    bool _update_flash(const uint8_t *image, uint32_t size);
    bool _flash_cmd(const uint8_t *send, uint32_t send_len, uint8_t *recv, uint32_t recv_len);
    bool _flash_wait_ready(uint32_t timeout_ms);
    bool _flash_read(uint32_t addr, uint8_t *buf, uint32_t len);

    AP_HAL::SPIDevice *_dev;
    bool _init_done;
    bool _present;
    uint16_t _version;
    uint16_t _build_id;

    // set by the other threads, sent by the bus thread, under _sem
    HAL_Semaphore _sem;
    uint16_t _staged[NUM_OUTPUTS];
    uint16_t _outputs[NUM_OUTPUTS];
    bool _outputs_changed;
    uint16_t _control;
    uint16_t _leds = 1U << uint8_t(Led::SAFETY);  // the FPGA's reset value
    float _buzzer_hz;
    bool _regs_changed = true;

    // bus thread only
    uint32_t _last_output_write_ms;
    bool _outputs_written;
    uint8_t _tick;
    uint8_t _last_rcin_counter;
    bool _rcin_seen;
    struct {
        uint32_t last_sample_ms;
        uint32_t ref_count;
        uint64_t ref_us;
        uint32_t window_ms;
        bool have_ref;
        bool reported;
    } _clk;

    // FPGA clock / nominal: one FPGA microsecond lasts 1/_clk_scale us
    float _clk_scale = 1.0f;
    bool _clk_valid;

    // read by the bus thread, for the other threads
    uint16_t _status;
    uint32_t _errors;
    uint16_t _rcin_values[NUM_OUTPUTS];
    uint8_t _rcin_num;
    uint32_t _rcin_frame_ms;
    bool _rcin_valid;
};

namespace AP {
    AP_IcePilot &icepilot();
};

#endif // AP_ICEPILOT_ENABLED
