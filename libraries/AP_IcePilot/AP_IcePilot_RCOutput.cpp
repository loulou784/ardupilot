#include "AP_IcePilot_RCOutput.h"

#if AP_ICEPILOT_ENABLED

#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_Math/AP_Math.h>

extern const AP_HAL::HAL &hal;

void AP_IcePilot_RCOutput::init()
{
    AP_IcePilot &fpga = AP::icepilot();
    if (fpga.init()) {
        _fpga = &fpga;
        // safety switch and LED at 10 Hz, as on ChibiOS
        hal.scheduler->register_timer_process(FUNCTOR_BIND_MEMBER(&AP_IcePilot_RCOutput::_safety_update, void));
    }
}

void AP_IcePilot_RCOutput::enable_ch(uint8_t chan)
{
    if (chan < ARRAY_SIZE(_value)) {
        _enabled_mask |= 1U << chan;
        if (!_corked) {
            _send();
        }
    }
}

void AP_IcePilot_RCOutput::disable_ch(uint8_t chan)
{
    if (chan < ARRAY_SIZE(_value)) {
        _enabled_mask &= ~(1U << chan);
        if (!_corked) {
            _send();
        }
    }
}

void AP_IcePilot_RCOutput::write(uint8_t chan, uint16_t period_us)
{
    if (chan < ARRAY_SIZE(_value)) {
        _value[chan] = period_us;
        if (!_corked) {
            _send();
        }
    }
}

uint16_t AP_IcePilot_RCOutput::read(uint8_t chan)
{
    if (chan < ARRAY_SIZE(_value)) {
        return _value[chan];
    }
    return 0;
}

void AP_IcePilot_RCOutput::read(uint16_t *period_us, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        period_us[i] = read(i);
    }
}

void AP_IcePilot_RCOutput::push()
{
    _corked = false;
    _send();
}

/*
  hand the values to the FPGA object, which the SPI bus thread sends: a
  disabled channel, or one that safety holds, sends no pulses (0)
 */
void AP_IcePilot_RCOutput::_send()
{
    if (_fpga == nullptr) {
        return;
    }
    const bool safety_on = _safety_state == AP_HAL::Util::SAFETY_DISARMED;
    for (uint8_t i = 0; i < AP_IcePilot::NUM_OUTPUTS; i++) {
        const uint32_t bit = 1U << i;
        uint16_t v = _value[i];
        if (!(_enabled_mask & bit) || (safety_on && !(_safety_mask & bit))) {
            v = 0;
        }
        _fpga->set_output(i, v);
    }
    _fpga->push_outputs();
    // SERVO_OE once a channel is in use; the FPGA raises it after the
    // first output write
    _fpga->set_outputs_enabled(_enabled_mask != 0);
}

AP_HAL::Util::safety_state AP_IcePilot_RCOutput::safety_switch_state() const
{
    if (_fpga == nullptr) {
        return AP_HAL::Util::SAFETY_NONE;
    }
    return _safety_state;
}

// force the safety switch on, stopping the outputs
bool AP_IcePilot_RCOutput::force_safety_on()
{
    if (_fpga == nullptr) {
        return false;
    }
    _safety_state = AP_HAL::Util::SAFETY_DISARMED;
    return true;
}

// force the safety switch off, letting the outputs run
void AP_IcePilot_RCOutput::force_safety_off()
{
    _safety_state = AP_HAL::Util::SAFETY_ARMED;
}

/*
  at 10 Hz, as AP_HAL_ChibiOS's RCOutput::safety_update(): the button
  (debounced by the FPGA), the safety mask, and the LED. As on ChibiOS, a
  change of safety state applies to the outputs at their next write
 */
void AP_IcePilot_RCOutput::_safety_update()
{
    const uint32_t now = AP_HAL::millis();
    if (now - _safety_update_ms < 100) {
        return;
    }
    _safety_update_ms = now;

    AP_BoardConfig *boardconfig = AP_BoardConfig::get_singleton();
    if (boardconfig) {
        // channels allowed to run with safety on
        _safety_mask = boardconfig->get_safety_mask();
    }

    if (_fpga->safety_pressed()) {
        if (_safety_press_count < UINT8_MAX) {
            _safety_press_count++;
        }
        if (boardconfig && boardconfig->safety_button_handle_pressed(_safety_press_count)) {
            if (_safety_state == AP_HAL::Util::SAFETY_ARMED) {
                _safety_state = AP_HAL::Util::SAFETY_DISARMED;
            } else {
                _safety_state = AP_HAL::Util::SAFETY_ARMED;
            }
        }
    } else {
        _safety_press_count = 0;
    }

    // the LED is active high; ChibiOS's patterns, one bit per 100 ms:
    // 4 blinks, then off, while safety is on; lit while it is off
    _led_counter = (_led_counter + 1) % 16;
    const uint16_t led_pattern = _safety_state == AP_HAL::Util::SAFETY_DISARMED ? 0x5500 : 0xFFFF;
    _fpga->set_led(AP_IcePilot::Led::SAFETY, (led_pattern & (1U << _led_counter)) != 0);
}

#endif // AP_ICEPILOT_ENABLED
