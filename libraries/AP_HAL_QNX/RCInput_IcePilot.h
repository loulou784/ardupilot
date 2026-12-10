#pragma once

#include <AP_IcePilot/AP_IcePilot_config.h>

#if AP_ICEPILOT_ENABLED

#include "AP_HAL_QNX.h"

namespace QNX {

/*
  RC input of the IcePilot HAT: PPM decoded by its FPGA (AP_IcePilot), as
  on the Linux icepilot board.

  QNX difference: Linux polls the FPGA from its RCIN thread; AP_HAL_QNX
  has none, and AP_IcePilot already reads the FPGA on the SPI bus thread,
  so this only picks up its latest frame when the vehicle asks
 */
class RCInput_IcePilot : public AP_HAL::RCInput {
public:
    void init() override;
    bool new_input() override;
    uint8_t num_channels() override;
    uint16_t read(uint8_t ch) override;
    uint8_t read(uint16_t* periods, uint8_t len) override;
    const char *protocol() const override { return "PPM"; }

private:
    static constexpr uint8_t MAX_CHANNELS = 16;
    uint16_t _values[MAX_CHANNELS];
    uint8_t _num_channels;
    uint32_t _last_frame_ms;
};

}

#endif // AP_ICEPILOT_ENABLED