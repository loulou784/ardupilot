#pragma once

#include <AP_IcePilot/AP_IcePilot_config.h>

#if AP_ICEPILOT_ENABLED

#include "RCInput.h"

namespace Linux {

/*
  RC input of the IcePilot HAT: PPM decoded by its FPGA (AP_IcePilot),
  polled from the RCIN thread
 */
class RCInput_IcePilot : public RCInput {
public:
    void init() override;
    void _timer_tick() override;
    const char *protocol() const override { return "PPM"; }

private:
    uint32_t _last_frame_ms;
};

}

#endif // AP_ICEPILOT_ENABLED
