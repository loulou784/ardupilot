#pragma once

#include "AP_HAL_QNX.h"

class QNX::Scheduler : public AP_HAL::Scheduler {
public:
    Scheduler() {}
    void     init() override { _main_thread = pthread_self(); }
    void     delay(uint16_t ms) override {}
    void     delay_microseconds(uint16_t us) override {}
    void     register_timer_process(AP_HAL::MemberProc) override {}
    void     register_io_process(AP_HAL::MemberProc) override {}

    void     register_timer_failsafe(AP_HAL::Proc, uint32_t period_us) override {}

    void     set_system_initialized() override {}
    bool     is_system_initialized() override { return true; }

    void     reboot(bool hold_in_bootloader) override { for (;;); }
    bool     in_main_thread() const override { return pthread_equal(pthread_self(), _main_thread); }

private:
    pthread_t _main_thread;
};
