#pragma once

#include <stdint.h>
#include <time.h>

#include "AP_HAL_QNX.h"

namespace QNX {

/*
  A QNX timer that sends a pulse to a channel of its own, which one thread
  waits on; other threads can wake that thread with a pulse too.

  QNX optimization: kernel timeouts and nanosleep() end on the clock tick
  (1 ms).  A QNX 8 timer with a tolerance below the tick is a
  high-resolution timer: it fires within a few microseconds of the
  requested time.  That needs the high_resolution_timer ability (root has
  it); without it the timer still works, on the tick, with a warning.
 */
class PulseTimer {
public:
    enum class Pulse : uint8_t {
        TIMER,      // the timer expired
        WAKEUP,     // another thread called wakeup()
        ERROR,      // waiting failed; see errno
    };

    ~PulseTimer() { close(); }

    // create the channel, the connection and the timer
    bool open();
    void close();

    bool is_open() const { return _have_timer; }
    bool high_resolution() const { return _high_resolution; }

    // fire once, at the CLOCK_MONOTONIC time ns
    bool arm_at_ns(uint64_t ns);
    // cancel the timer; a pulse already sent stays queued
    bool disarm();

    // from another thread: end the current or next wait() with WAKEUP
    bool wakeup();

    // wait for the next pulse, the timer's or a wakeup
    Pulse wait();

private:
    int _chid = -1;
    int _coid = -1;
    bool _have_timer = false;
    bool _high_resolution = false;
    timer_t _timer {};
};

}