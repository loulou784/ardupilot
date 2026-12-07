#pragma once

#include <AP_HAL/AP_HAL.h>
#include "AP_HAL_QNX_Namespace.h"

class QNX::Util : public AP_HAL::Util {
public:
    uint64_t get_hw_rtc() const override {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        return uint64_t(ts.tv_sec) * 1000000ULL + ts.tv_nsec / 1000ULL;
    }
    void set_hw_rtc(uint64_t time_utc_usec) override {
        struct timespec ts;
        ts.tv_sec = time_utc_usec / 1000000ULL;
        ts.tv_nsec = (time_utc_usec % 1000000ULL) * 1000ULL;
        clock_settime(CLOCK_REALTIME, &ts);
    }
};
