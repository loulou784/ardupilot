#pragma once

#include "AP_IcePilot_config.h"

#if AP_ICEPILOT_ENABLED

#include <AP_HAL/AP_HAL.h>

#include "AP_IcePilot.h"

/*
  hal.rcout for the IcePilot HAT: the FPGA's 16 PWM outputs at 50 Hz, and
  the safety switch, as on a Cube (BRD_SAFETY_DEFLT, BRD_SAFETYOPTION,
  BRD_SAFETY_MASK). Uses only AP_HAL, so any HAL can make it its RCOutput.

  The HAL's Util::safety_switch_state() must return safety_switch_state()
  from here, for the arming checks.
 */
class AP_IcePilot_RCOutput : public AP_HAL::RCOutput {
public:
    static AP_IcePilot_RCOutput *from(AP_HAL::RCOutput *rcout) {
        return static_cast<AP_IcePilot_RCOutput *>(rcout);
    }

    void init() override;
    // protocol 2.x has a fixed 50 Hz frame
    void set_freq(uint32_t chmask, uint16_t freq_hz) override {}
    uint16_t get_freq(uint8_t chan) override { return 50; }
    void enable_ch(uint8_t chan) override;
    void disable_ch(uint8_t chan) override;
    void write(uint8_t chan, uint16_t period_us) override;
    uint16_t read(uint8_t chan) override;
    void read(uint16_t *period_us, uint8_t len) override;
    void cork() override { _corked = true; }
    void push() override;

    bool force_safety_on() override;
    void force_safety_off() override;

    // SAFETY_NONE without an FPGA
    AP_HAL::Util::safety_state safety_switch_state() const;

private:
    void _send();
    void _safety_update();

    AP_IcePilot *_fpga;
    uint16_t _value[AP_IcePilot::NUM_OUTPUTS];
    bool _corked;
    uint32_t _enabled_mask;
    uint32_t _safety_mask;
    AP_HAL::Util::safety_state _safety_state = AP_HAL::Util::SAFETY_DISARMED;
    uint32_t _safety_update_ms;
    uint8_t _safety_press_count;
    uint8_t _led_counter;
};

#endif // AP_ICEPILOT_ENABLED
