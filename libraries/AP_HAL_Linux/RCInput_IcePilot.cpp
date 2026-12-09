#include "RCInput_IcePilot.h"

#if AP_ICEPILOT_ENABLED

#include <AP_IcePilot/AP_IcePilot.h>

using namespace Linux;

void RCInput_IcePilot::init()
{
    // RCOutput::init() has already found the FPGA; this does nothing if so
    AP::icepilot().init();
}

void RCInput_IcePilot::_timer_tick()
{
    uint16_t values[LINUX_RC_INPUT_NUM_CHANNELS];
    uint8_t num;
    uint32_t frame_ms;
    if (AP::icepilot().get_rcin(values, num, frame_ms) && frame_ms != _last_frame_ms) {
        _last_frame_ms = frame_ms;
        _update_periods(values, num);
    }
}

#endif // AP_ICEPILOT_ENABLED
