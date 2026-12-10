#pragma once

#include <stdint.h>

namespace QNX {

/*
  QNX optimization: high-resolution sleeps.

  nanosleep() on QNX ends on a clock tick, 1 ms by default, so a 250 us
  sleep takes 1 ms and a 2.5 ms one 3 ms.  Each thread that sleeps here
  gets its own high-resolution timer (see PulseTimer.h), created on its
  first sleep.  Without the high_resolution_timer ability, sleep_us()
  returns false and the caller sleeps with nanosleep(), as on Linux.
 */
class SleepTimer {
public:
    // sleep the calling thread for usec microseconds; false if it cannot
    // use a high-resolution timer, and must sleep some other way
    static bool sleep_us(uint32_t usec);
};

}