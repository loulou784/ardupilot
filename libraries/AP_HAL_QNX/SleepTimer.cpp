#include "SleepTimer.h"

#include <time.h>

#include "PulseTimer.h"

using namespace QNX;

namespace {

// the high-resolution timer of one thread
class ThreadTimer {
public:
    bool sleep_us(uint32_t usec);

private:
    enum class State : uint8_t { UNTRIED, OPEN, FAILED };
    State _state = State::UNTRIED;
    PulseTimer _timer;
};

// one per thread, so that one thread's pulse never wakes another
thread_local ThreadTimer thread_timer;

uint64_t now_monotonic_ns()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return uint64_t(ts.tv_sec) * 1000000000ULL + ts.tv_nsec;
}

bool ThreadTimer::sleep_us(uint32_t usec)
{
    if (_state == State::UNTRIED) {
        // on the clock tick, a timer is no better than nanosleep()
        _state = _timer.open() && _timer.high_resolution() ? State::OPEN : State::FAILED;
        if (_state == State::FAILED) {
            _timer.close();
        }
    }
    if (_state != State::OPEN) {
        return false;
    }
    if (usec == 0) {
        return true;
    }

    if (!_timer.arm_at_ns(now_monotonic_ns() + usec * 1000ULL)) {
        return false;
    }
    if (_timer.wait() == PulseTimer::Pulse::ERROR) {
        // stop using this timer, so that a late pulse cannot end a later
        // sleep early
        _state = State::FAILED;
        _timer.close();
        return false;
    }
    return true;
}

}  // namespace

bool SleepTimer::sleep_us(uint32_t usec)
{
    return thread_timer.sleep_us(usec);
}