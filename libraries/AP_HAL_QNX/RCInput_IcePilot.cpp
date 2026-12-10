#include "RCInput_IcePilot.h"

#if AP_ICEPILOT_ENABLED

#include <AP_IcePilot/AP_IcePilot.h>
#include <AP_Math/AP_Math.h>

using namespace QNX;

void RCInput_IcePilot::init()
{
    // RCOutput::init() has already found the FPGA; this does nothing if so
    AP::icepilot().init();
}

bool RCInput_IcePilot::new_input()
{
    uint16_t values[MAX_CHANNELS];
    uint8_t num;
    uint32_t frame_ms;
    if (!AP::icepilot().get_rcin(values, num, frame_ms) || frame_ms == _last_frame_ms) {
        return false;
    }
    _last_frame_ms = frame_ms;
    _num_channels = MIN(num, MAX_CHANNELS);
    memcpy(_values, values, _num_channels * sizeof(_values[0]));
    return true;
}

uint8_t RCInput_IcePilot::num_channels()
{
    return _num_channels;
}

uint16_t RCInput_IcePilot::read(uint8_t ch)
{
    return ch < _num_channels ? _values[ch] : 0;
}

uint8_t RCInput_IcePilot::read(uint16_t* periods, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        periods[i] = read(i);
    }
    return MIN(len, _num_channels);
}

#endif // AP_ICEPILOT_ENABLED