#include "CANIface.h"

#if HAL_NUM_CAN_IFACES

#include <devctl.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/can_dcmd.h>
#include <unistd.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Common/ExpandingString.h>
#include <AP_Math/AP_Math.h>

extern const AP_HAL::HAL& hal;

using namespace QNX;

namespace {

/*
  QNX CAN message IDs: a standard 11-bit ID is in bits 28:18 of mid, an
  extended 29-bit ID in bits 28:0 with ext.is_extended_mid set.
 */
void to_qnx(const AP_HAL::CANFrame &f, CAN_MSG &m)
{
    memset(&m, 0, sizeof(m));
    if (f.isExtended()) {
        m.mid = f.id & AP_HAL::CANFrame::MaskExtID;
        m.ext.is_extended_mid = 1;
    } else {
        m.mid = (f.id & AP_HAL::CANFrame::MaskStdID) << 18;
    }
    m.ext.is_remote_frame = f.isRemoteTransmissionRequest() ? 1 : 0;
    m.len = MIN(f.dlc, AP_HAL::CANFrame::NonFDCANMaxDataLen);
    memcpy(m.dat, f.data, m.len);
}

void from_qnx(const CAN_MSG &m, AP_HAL::CANFrame &f)
{
    uint32_t id;
    if (m.ext.is_extended_mid) {
        id = (m.mid & AP_HAL::CANFrame::MaskExtID) | AP_HAL::CANFrame::FlagEFF;
    } else {
        id = (m.mid >> 18) & AP_HAL::CANFrame::MaskStdID;
    }
    if (m.ext.is_remote_frame) {
        id |= AP_HAL::CANFrame::FlagRTR;
    }
    f = AP_HAL::CANFrame(id, m.dat, MIN(m.len, AP_HAL::CANFrame::NonFDCANMaxDataLen));
}

/*
  bit timing for a bit rate from the controller's clock: the smallest
  prescaler giving an exact bit time of 8 to 385 time quanta, sample
  point near 80 %, as dev-can-mcp251xfd computes it
 */
bool compute_timing(uint32_t clock_hz, uint32_t bitrate, CAN_DEVCTL_TIMING &t)
{
    for (uint32_t brp = 1; brp <= 256; brp++) {
        if (clock_hz % (brp * bitrate) != 0) {
            continue;
        }
        const uint32_t ntq = clock_hz / (brp * bitrate);
        if (ntq < 8 || ntq > 385) {
            continue;
        }
        const uint32_t tseg2 = constrain_uint32((ntq + 2) / 5, 1, 128);
        const uint32_t tseg1 = ntq - 1 - tseg2;
        if (tseg1 < 2 || tseg1 > 256) {
            continue;
        }
        memset(&t, 0, sizeof(t));
        t.ref_clock_freq = clock_hz;
        t.bit_rate_prescaler = brp;
        t.time_segment_1 = tseg1;
        t.time_segment_2 = tseg2;
        t.sync_jump_width = tseg2;
        return true;
    }
    return false;
}

// the error word of dev-can-mcp251xfd (drvr1): the chip's C1TREC
constexpr uint32_t TREC_TXBO = 1U << 21;

}

bool CANIface::init(const uint32_t bitrate)
{
    if (_initialized) {
        return true;
    }
    char path[32];
    const unsigned unit = HAL_QNX_CAN_FIRST_UNIT + _index;
    snprintf(path, sizeof(path), "/dev/can%u/tx0", unit);
    _tx_fd = ::open(path, O_RDWR | O_CLOEXEC);
    if (_tx_fd < 0) {
        hal.console->printf("CAN%u: %s: %s\n", _index + 1, path, strerror(errno));
        return false;
    }
    snprintf(path, sizeof(path), "/dev/can%u/rx0", unit);
    _rx_fd = ::open(path, O_RDWR | O_CLOEXEC);
    if (_rx_fd < 0) {
        hal.console->printf("CAN%u: %s: %s\n", _index + 1, path, strerror(errno));
        ::close(_tx_fd);
        _tx_fd = -1;
        return false;
    }
    if (!_set_bitrate(bitrate)) {
        ::close(_tx_fd);
        ::close(_rx_fd);
        _tx_fd = _rx_fd = -1;
        return false;
    }
    bitrate_ = bitrate;

    // frames queued in the driver before now are stale
    CAN_MSG m;
    while (devctl(_rx_fd, CAN_DEVCTL_RX_FRAME_RAW_NOBLOCK, &m, sizeof(m), nullptr) == EOK) {
    }

    char name[] = "can_rx0";
    name[6] += _index;
    if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&CANIface::_rx_thread, void),
                                      name, 4096, AP_HAL::Scheduler::PRIORITY_CAN, 0)) {
        hal.console->printf("CAN%u: no receive thread\n", _index + 1);
        return false;
    }
    _initialized = true;
    return true;
}

bool CANIface::_set_bitrate(uint32_t bitrate)
{
    CAN_DEVCTL_INFO info {};
    int r = devctl(_tx_fd, CAN_DEVCTL_GET_INFO, &info, sizeof(info), nullptr);
    if (r != EOK) {
        hal.console->printf("CAN%u: driver info: %s\n", _index + 1, strerror(r));
        return false;
    }
    if (info.bit_rate == bitrate) {
        return true;
    }
    // the driver's clock, from its current bit timing
    const uint32_t ntq = 1 + info.time_segment_1 + info.time_segment_2;
    const uint32_t clock_hz = info.bit_rate * info.bit_rate_prescaler * ntq;
    CAN_DEVCTL_TIMING t;
    if (clock_hz == 0 || !compute_timing(clock_hz, bitrate, t)) {
        hal.console->printf("CAN%u: no bit timing for %u bit/s from %u Hz\n",
                            _index + 1, unsigned(bitrate), unsigned(clock_hz));
        return false;
    }
    r = devctl(_tx_fd, CAN_DEVCTL_SET_TIMING, &t, sizeof(t), nullptr);
    if (r != EOK) {
        hal.console->printf("CAN%u: setting %u bit/s: %s\n", _index + 1, unsigned(bitrate), strerror(r));
        return false;
    }
    return true;
}

int16_t CANIface::send(const AP_HAL::CANFrame& frame, uint64_t tx_deadline, CanIOFlags flags)
{
    if (!_initialized) {
        return -1;
    }
    // frame callbacks and frames forwarded from other interfaces
    AP_HAL::CANIface::send(frame, tx_deadline, flags);

    _stats.tx_requests++;
    if (frame.isCanFDFrame() || frame.isErrorFrame() || frame.dlc > AP_HAL::CANFrame::NonFDCANMaxDataLen) {
        _stats.tx_rejected++;
        return -1;
    }
    const uint64_t now = AP_HAL::micros64();
    if (tx_deadline != 0 && now > tx_deadline) {
        _stats.tx_timedout++;
        return -1;
    }

    CAN_MSG m;
    to_qnx(frame, m);
    const int r = devctl(_tx_fd, CAN_DEVCTL_TX_FRAME_RAW, &m, sizeof(m), nullptr);
    if (r == EAGAIN) {
        // the driver's queue is full: try again later
        _stats.tx_overflow++;
        _tx_full_us = now;
        return 0;
    }
    if (r != EOK) {
        _stats.tx_rejected++;
        return -1;
    }
    _stats.tx_success++;
    _stats.last_transmit_us = now;

    if (flags & Loopback) {
        // the driver does not report transmissions, so a frame sent with
        // Loopback comes back as soon as it is queued
        CanRxItem item;
        item.frame = frame;
        item.timestamp_us = now;
        item.flags = Loopback;
        add_to_rx_queue(item);
        if (_event != nullptr) {
            _event->signal();
        }
    }
    return 1;
}

bool CANIface::add_to_rx_queue(const CanRxItem &rx_item)
{
    WITH_SEMAPHORE(_rx_sem);
    if (!_rx_queue.push(rx_item)) {
        _stats.rx_overflow++;
        return false;
    }
    return true;
}

int16_t CANIface::receive(AP_HAL::CANFrame& out_frame, uint64_t& out_timestamp_us, CanIOFlags& out_flags)
{
    if (!_initialized) {
        return -1;
    }
    CanRxItem item;
    {
        WITH_SEMAPHORE(_rx_sem);
        if (!_rx_queue.pop(item)) {
            return 0;
        }
    }
    out_frame = item.frame;
    out_timestamp_us = item.timestamp_us;
    out_flags = item.flags;
    // frame callbacks
    return AP_HAL::CANIface::receive(out_frame, out_timestamp_us, out_flags);
}

void CANIface::_rx_thread()
{
    uint32_t errors_in_a_row = 0;
    while (true) {
        CAN_MSG m;
        const int r = devctl(_rx_fd, CAN_DEVCTL_RX_FRAME_RAW_BLOCK, &m, sizeof(m), nullptr);
        if (r != EOK) {
            // the driver gone or restarting: do not spin
            _stats.rx_errors++;
            if (errors_in_a_row++ == 0) {
                hal.console->printf("CAN%u: receiving: %s\n", _index + 1, strerror(r));
            }
            hal.scheduler->delay(100);
            continue;
        }
        errors_in_a_row = 0;
        CanRxItem item;
        from_qnx(m, item.frame);
        item.timestamp_us = AP_HAL::micros64();
        item.flags = 0;
        _stats.rx_received++;
        add_to_rx_queue(item);
        if (_event != nullptr) {
            _event->signal();
        }
    }
}

bool CANIface::select(bool &read, bool &write, const AP_HAL::CANFrame* const pending_tx,
                      uint64_t blocking_deadline)
{
    const bool want_read = read;
    const bool want_write = write && pending_tx != nullptr;
    read = false;
    write = false;
    if (!_initialized) {
        return false;
    }
    while (true) {
        if (want_read) {
            WITH_SEMAPHORE(_rx_sem);
            read = _rx_queue.available() > 0;
        }
        const uint64_t now = AP_HAL::micros64();
        if (want_write) {
            write = now - _tx_full_us >= 1000;
        }
        if (read || write) {
            return true;
        }
        if (blocking_deadline <= now || _event == nullptr) {
            return false;
        }
        IGNORE_RETURN(_event->wait(MIN(blocking_deadline - now, 1000U)));
    }
}

bool CANIface::set_event_handle(AP_HAL::BinarySemaphore *handle)
{
    _event = handle;
    return true;
}

void CANIface::clear_rx()
{
    WITH_SEMAPHORE(_rx_sem);
    _rx_queue.clear();
}

void CANIface::_update_errors()
{
    // at most every 100 ms: a devctl() to the driver each time
    const uint32_t now_ms = AP_HAL::millis();
    if (_tx_fd < 0 || now_ms - _last_error_poll_ms < 100) {
        return;
    }
    _last_error_poll_ms = now_ms;
    struct can_devctl_error e {};
    if (devctl(_tx_fd, CAN_DEVCTL_ERROR, &e, sizeof(e), nullptr) == EOK) {
        _trec = e.drvr1;
    }
}

bool CANIface::is_busoff() const
{
    const_cast<CANIface*>(this)->_update_errors();
    return (_trec & TREC_TXBO) != 0;
}

uint32_t CANIface::getErrorCount() const
{
    return _stats.rx_errors + _stats.tx_rejected + _stats.tx_timedout;
}

#if !defined(HAL_BOOTLOADER_BUILD)
void CANIface::get_stats(ExpandingString &str)
{
    _update_errors();
    CAN_DEVCTL_STATS ds {};
    if (_tx_fd >= 0) {
        devctl(_tx_fd, CAN_DEVCTL_GET_STATS, &ds, sizeof(ds), nullptr);
    }
    str.printf("tx_requests:    %u\n"
               "tx_rejected:    %u\n"
               "tx_overflow:    %u\n"
               "tx_success:     %u\n"
               "tx_timedout:    %u\n"
               "rx_received:    %u\n"
               "rx_overflow:    %u\n"
               "rx_errors:      %u\n"
               "busoff:         %u\n"
               "tec/rec:        %u/%u\n"
               "drv_tx_frames:  %u\n"
               "drv_rx_frames:  %u\n"
               "drv_hw_rx_ovf:  %u\n"
               "drv_bus_errors: %u\n",
               unsigned(_stats.tx_requests), unsigned(_stats.tx_rejected),
               unsigned(_stats.tx_overflow), unsigned(_stats.tx_success),
               unsigned(_stats.tx_timedout), unsigned(_stats.rx_received),
               unsigned(_stats.rx_overflow), unsigned(_stats.rx_errors),
               unsigned((_trec & TREC_TXBO) != 0),
               unsigned((_trec >> 8) & 0xFF), unsigned(_trec & 0xFF),
               unsigned(ds.transmitted_frames), unsigned(ds.received_frames),
               unsigned(ds.hw_receive_overflows), unsigned(ds.total_frame_errors));
}
#endif

#endif // HAL_NUM_CAN_IFACES
