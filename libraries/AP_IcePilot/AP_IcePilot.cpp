#include "AP_IcePilot.h"

#if AP_ICEPILOT_ENABLED

#include <AP_Math/AP_Math.h>

extern const AP_HAL::HAL &hal;

// protocol major version this driver speaks
#define ICEPILOT_PROTOCOL_MAJOR 2
// bus callback period, and the longest gap between output writes
#define ICEPILOT_TIMER_US 5000
#define ICEPILOT_OUTPUT_REFRESH_MS 20
// clock measurement: a sample every 500 ms; the first estimate over 1 s,
// then over 10 s windows, low-pass filtered
#define ICEPILOT_CLK_SAMPLE_MS 500
#define ICEPILOT_CLK_FIRST_WINDOW_MS 1000
#define ICEPILOT_CLK_WINDOW_MS 10000
#define ICEPILOT_CLK_MAX_READ_US 1000
#define ICEPILOT_CLK_MIN_HZ 40e6f
#define ICEPILOT_CLK_MAX_HZ 56e6f

AP_IcePilot *AP_IcePilot::_singleton;

AP_IcePilot::AP_IcePilot()
{
    _singleton = this;
}

/*
  one read of n registers from reg: the command byte, then 2 bytes per
  register, little-endian; MISO carries nothing during the command byte
 */
bool AP_IcePilot::_read(uint8_t reg, uint16_t *values, uint8_t n)
{
    const uint8_t cmd = 0x80 | (reg & 0x7F);
    uint8_t buf[2 * 32];
    if (n > ARRAY_SIZE(buf) / 2 || !_dev->transfer(&cmd, 1, buf, 2 * n)) {
        return false;
    }
    for (uint8_t i = 0; i < n; i++) {
        values[i] = buf[2 * i] | (buf[2 * i + 1] << 8);
    }
    return true;
}

// one write of n registers from reg, auto-incrementing
bool AP_IcePilot::_write(uint8_t reg, const uint16_t *values, uint8_t n)
{
    uint8_t buf[1 + 2 * 32];
    if (n > 32) {
        return false;
    }
    buf[0] = reg & 0x7F;
    for (uint8_t i = 0; i < n; i++) {
        buf[1 + 2 * i] = values[i] & 0xFF;
        buf[2 + 2 * i] = values[i] >> 8;
    }
    return _dev->transfer(buf, 1 + 2 * n, nullptr, 0);
}

/*
  ID "ICEP", a known major version, and a SCRATCH write read back: the
  FPGA is configured with our gateware and the link works both ways
 */
bool AP_IcePilot::_probe()
{
    uint16_t id[3];
    if (!_read(REG_ID_LO, id, 3)) {
        return false;
    }
    if (id[0] != 0x4349 || id[1] != 0x5045) {
        DEV_PRINTF("IcePilot: FPGA ID %04x %04x, expected 4349 5045 \"ICEP\"\n", id[0], id[1]);
        return false;
    }
    _version = id[2];
    if ((_version >> 8) != ICEPILOT_PROTOCOL_MAJOR) {
        DEV_PRINTF("IcePilot: FPGA protocol %u.%u, this firmware needs %u.x\n",
                   _version >> 8, _version & 0xFF, ICEPILOT_PROTOCOL_MAJOR);
        return false;
    }
    const uint16_t pattern[] { 0xA55A, 0x5AA5 };
    for (uint16_t p : pattern) {
        uint16_t back = 0;
        if (!_write(REG_SCRATCH, &p, 1) || !_read(REG_SCRATCH, &back, 1) || back != p) {
            DEV_PRINTF("IcePilot: FPGA SCRATCH wrote %04x, read %04x\n", p, back);
            return false;
        }
    }
    return _read(REG_BUILD_ID, &_build_id, 1);
}

bool AP_IcePilot::init()
{
    if (_init_done) {
        return _present;
    }
    _init_done = true;

    _dev = hal.spi->get_device_ptr(AP_ICEPILOT_SPI_DEVICE);
    if (_dev == nullptr) {
        DEV_PRINTF("IcePilot: no SPI device \"%s\"\n", AP_ICEPILOT_SPI_DEVICE);
        return false;
    }
    _gpio_init();

    {
        WITH_SEMAPHORE(_dev->get_semaphore());
        _dev->set_speed(AP_HAL::Device::SPEED_LOW);

        bool found = _probe();
        if (!found) {
            // not configured, or configured badly: reload it from its flash
            DEV_PRINTF("IcePilot: FPGA not answering, reloading it\n");
            found = _reload() && _probe();
        }
        // compare with the gateware in ROMFS, and reflash only if different
        found = _check_gateware(found);
        if (!found) {
            DEV_PRINTF("IcePilot: no FPGA: no servo outputs, RC input, safety switch, buzzer or LEDs\n");
            return false;
        }

        _dev->set_speed(AP_HAL::Device::SPEED_HIGH);
        if (!_probe()) {
            DEV_PRINTF("IcePilot: FPGA fails at the high SPI speed, staying at the low one\n");
            _dev->set_speed(AP_HAL::Device::SPEED_LOW);
            if (!_probe()) {
                return false;
            }
        }
        uint16_t status = 0;
        _read(REG_STATUS, &status, 1);
        DEV_PRINTF("IcePilot: FPGA protocol %u.%u, build %04x, clock %s\n",
                   _version >> 8, _version & 0xFF, _build_id,
                   (status & STATUS_CLK_INTERNAL) ? "internal oscillator" : "12 MHz + PLL");
    }

    /*
      outputs off until RCOutput writes them; LEDs and buzzer as here.
      The channels (all 0, no pulses) are sent from the start and then
      refreshed, even while safety holds every output at 0: from protocol
      2.2 the FPGA breathes the safety LED while no channel writes arrive,
      and shows LEDS once they do
     */
    _outputs_changed = true;
    _present = true;
    _dev->register_periodic_callback(ICEPILOT_TIMER_US,
                                     FUNCTOR_BIND_MEMBER(&AP_IcePilot::_timer, void));
    return true;
}

void AP_IcePilot::set_output(uint8_t ch, uint16_t period_us)
{
    if (ch < NUM_OUTPUTS) {
        _staged[ch] = period_us;
    }
}

void AP_IcePilot::push_outputs()
{
    if (!_present) {
        return;
    }
    WITH_SEMAPHORE(_sem);
    if (memcmp(_outputs, _staged, sizeof(_outputs)) != 0) {
        memcpy(_outputs, _staged, sizeof(_outputs));
        _outputs_changed = true;
    }
}

void AP_IcePilot::set_outputs_enabled(bool enabled)
{
    WITH_SEMAPHORE(_sem);
    const uint16_t control = enabled ? 1 : 0;
    if (control != _control) {
        _control = control;
        _regs_changed = true;
    }
}

void AP_IcePilot::set_led(Led led, bool on)
{
    WITH_SEMAPHORE(_sem);
    const uint16_t bit = 1U << uint8_t(led);
    const uint16_t leds = on ? (_leds | bit) : (_leds & ~bit);
    if (leds != _leds) {
        _leds = leds;
        _regs_changed = true;
    }
}

bool AP_IcePilot::get_led(Led led) const
{
    return (__atomic_load_n(&_leds, __ATOMIC_RELAXED) >> uint8_t(led)) & 1;
}

void AP_IcePilot::set_rgb(bool red, bool green, bool blue)
{
    WITH_SEMAPHORE(_sem);
    const uint16_t rgb_mask = (1U << uint8_t(Led::RGB_RED)) | (1U << uint8_t(Led::RGB_GREEN)) | (1U << uint8_t(Led::RGB_BLUE));
    const uint16_t leds = (_leds & ~rgb_mask) |
        (red ? (1U << uint8_t(Led::RGB_RED)) : 0) |
        (green ? (1U << uint8_t(Led::RGB_GREEN)) : 0) |
        (blue ? (1U << uint8_t(Led::RGB_BLUE)) : 0);
    if (leds != _leds) {
        _leds = leds;
        _regs_changed = true;
    }
}

void AP_IcePilot::set_buzzer_hz(float hz)
{
    WITH_SEMAPHORE(_sem);
    if (!is_equal(hz, _buzzer_hz)) {
        _buzzer_hz = hz;
        _regs_changed = true;
    }
}

bool AP_IcePilot::safety_pressed() const
{
    return (status() & STATUS_SAFETY_SW) != 0;
}

bool AP_IcePilot::get_rcin(uint16_t *values, uint8_t &num, uint32_t &frame_ms)
{
    WITH_SEMAPHORE(_sem);
    if (!_rcin_valid) {
        return false;
    }
    memcpy(values, _rcin_values, _rcin_num * sizeof(values[0]));
    num = _rcin_num;
    frame_ms = _rcin_frame_ms;
    return true;
}

float AP_IcePilot::clock_hz() const
{
    if (!__atomic_load_n(&_clk_valid, __ATOMIC_RELAXED)) {
        return 0;
    }
    return _clk_scale * NOMINAL_CLOCK_HZ;
}

/*
  measure the FPGA clock against ours: CLK_CNT is snapshotted when CS
  falls, so each sample is timed by the start of its transfer; the middle
  of a quick transfer is used, and a slow (preempted) one is dropped
 */
void AP_IcePilot::_sample_clock(uint32_t now_ms)
{
    if (_clk.have_ref && now_ms - _clk.last_sample_ms < ICEPILOT_CLK_SAMPLE_MS) {
        return;
    }
    _clk.last_sample_ms = now_ms;

    uint16_t cnt[2];
    const uint64_t t0 = AP_HAL::micros64();
    const bool ok = _read(REG_CLK_CNT_LO, cnt, 2);
    const uint64_t t1 = AP_HAL::micros64();
    if (!ok) {
        __atomic_add_fetch(&_errors, 1, __ATOMIC_RELAXED);
        return;
    }
    if (t1 - t0 > ICEPILOT_CLK_MAX_READ_US) {
        return;
    }
    const uint32_t count = cnt[0] | (uint32_t(cnt[1]) << 16);
    const uint64_t t_us = (t0 + t1) / 2;

    if (!_clk.have_ref) {
        _clk.ref_count = count;
        _clk.ref_us = t_us;
        _clk.window_ms = ICEPILOT_CLK_FIRST_WINDOW_MS;
        _clk.have_ref = true;
        return;
    }
    const uint64_t dt_us = t_us - _clk.ref_us;
    if (dt_us < uint64_t(_clk.window_ms) * 1000U) {
        return;
    }
    // the counter wraps every 89 s at 48 MHz, longer than a window
    const uint32_t dcount = count - _clk.ref_count;
    const float hz = float(dcount) * 1e6f / float(dt_us);
    _clk.ref_count = count;
    _clk.ref_us = t_us;
    _clk.window_ms = ICEPILOT_CLK_WINDOW_MS;
    if (hz < ICEPILOT_CLK_MIN_HZ || hz > ICEPILOT_CLK_MAX_HZ) {
        // FPGA reloaded between the samples, or a bad read
        __atomic_add_fetch(&_errors, 1, __ATOMIC_RELAXED);
        return;
    }
    const float scale = hz / NOMINAL_CLOCK_HZ;
    {
        WITH_SEMAPHORE(_sem);
        if (!_clk_valid) {
            _clk_scale = scale;
        } else {
            _clk_scale += 0.3f * (scale - _clk_scale);
        }
        __atomic_store_n(&_clk_valid, true, __ATOMIC_RELAXED);
        // outputs and buzzer are scaled when sent: send them again
        if (_outputs_written) {
            _outputs_changed = true;
        }
        _regs_changed = true;
    }
    if (!_clk.reported) {
        _clk.reported = true;
        DEV_PRINTF("IcePilot: FPGA clock %.4f MHz (%+.2f %%)\n",
                   double(hz * 1e-6f), double((scale - 1.0f) * 100.0f));
    }
}

/*
  the bus callback, at 200 Hz, with the SPI bus semaphore held
 */
void AP_IcePilot::_timer()
{
    const uint32_t now_ms = AP_HAL::millis();
    uint32_t errors = 0;

    /*
      the reserved bits read 0: an FPGA that is not configured (held in
      reset, or reloading) leaves MISO floating, which reads all ones, and
      must not look like a pressed safety button
     */
    uint16_t status;
    if (_read(REG_STATUS, &status, 1) && (status & ~STATUS_VALID_MASK) == 0) {
        /*
          VALUES_WRITTEN clear after outputs were written: the FPGA was
          reloaded (CRESET, or a power glitch) and its registers are back
          to their reset values, so send them all again, and restart the
          clock measurement
         */
        if (_outputs_written && !(status & STATUS_VALUES_WRITTEN)) {
            WITH_SEMAPHORE(_sem);
            _outputs_changed = true;
            _regs_changed = true;
            _clk.have_ref = false;
        }
        __atomic_store_n(&_status, status, __ATOMIC_RELAXED);
    } else {
        errors++;
    }

    // copy what the other threads set, then send it without the lock
    uint16_t outputs[NUM_OUTPUTS];
    uint16_t regs[3];
    bool send_outputs, send_regs;
    {
        WITH_SEMAPHORE(_sem);
        send_outputs = _outputs_changed ||
            (_outputs_written && now_ms - _last_output_write_ms >= ICEPILOT_OUTPUT_REFRESH_MS);
        _outputs_changed = false;
        /*
          one FPGA microsecond is 48 FPGA clocks: scale the widths by the
          measured clock so the pulses last the requested time
         */
        for (uint8_t i = 0; i < NUM_OUTPUTS; i++) {
            outputs[i] = _outputs[i] == 0 ? 0 : uint16_t(MIN(_outputs[i] * _clk_scale + 0.5f, 19999.0f));
        }
        send_regs = _regs_changed;
        _regs_changed = false;
        regs[0] = _control;
        regs[1] = _leds;
        // tone period in FPGA us, 50 to 10000 (100 Hz to 20 kHz); 0 is silent
        uint16_t period = 0;
        if (_buzzer_hz >= 100 && _buzzer_hz <= 20000) {
            period = constrain_int32(int32_t(1e6f * _clk_scale / _buzzer_hz + 0.5f), 50, 10000);
        }
        regs[2] = period;
    }

    if (send_outputs) {
        // the 16 channels in one 33-byte write; it also kicks the watchdog
        if (_write(REG_CH1, outputs, NUM_OUTPUTS)) {
            _outputs_written = true;
            _last_output_write_ms = now_ms;
        } else {
            WITH_SEMAPHORE(_sem);
            _outputs_changed = true;
            errors++;
        }
    }
    if (send_regs) {
        // CONTROL, LEDS and BUZZER are consecutive: one 7-byte write
        if (!_write(REG_CONTROL, regs, ARRAY_SIZE(regs))) {
            WITH_SEMAPHORE(_sem);
            _regs_changed = true;
            errors++;
        }
    }

    // PPM at 100 Hz: RCIN_STATUS and the 16 channels in one read
    if ((_tick++ & 1) == 0) {
        uint16_t rcin[1 + NUM_OUTPUTS];
        // RCIN_STATUS bits 7:5 are reserved, so read 0
        if (_read(REG_RCIN_STATUS, rcin, ARRAY_SIZE(rcin)) && (rcin[0] & 0x00E0) == 0) {
            const uint8_t num = MIN(rcin[0] & 0x1F, NUM_OUTPUTS);
            const uint8_t counter = rcin[0] >> 8;
            /*
              a frame is new when the counter moves; the counter is 0
              and there are no channels until the first good frame
             */
            if (num > 0 && (!_rcin_seen || counter != _last_rcin_counter)) {
                _rcin_seen = true;
                _last_rcin_counter = counter;
                WITH_SEMAPHORE(_sem);
                for (uint8_t i = 0; i < num; i++) {
                    _rcin_values[i] = uint16_t(rcin[1 + i] / _clk_scale + 0.5f);
                }
                _rcin_num = num;
                _rcin_frame_ms = now_ms;
                _rcin_valid = true;
            }
        } else {
            errors++;
        }
    }

    _sample_clock(now_ms);

    if (errors) {
        __atomic_add_fetch(&_errors, errors, __ATOMIC_RELAXED);
    }
}

namespace AP {

AP_IcePilot &icepilot()
{
    static AP_IcePilot icepilot;
    return icepilot;
}

};

#endif // AP_ICEPILOT_ENABLED
