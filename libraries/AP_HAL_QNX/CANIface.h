#pragma once

#include "AP_HAL_QNX.h"

#if HAL_NUM_CAN_IFACES

#include <AP_HAL/CANIface.h>
#include <AP_HAL/utility/RingBuffer.h>

#include "Semaphores.h"

/*
  The units of the QNX CAN drivers: interface i of ArduPilot is
  /dev/can<HAL_QNX_CAN_FIRST_UNIT + i>.  QNX numbers dev-can-* units from
  1, as dev-can-mcp251xfd does by default.
 */
#ifndef HAL_QNX_CAN_FIRST_UNIT
#define HAL_QNX_CAN_FIRST_UNIT 1
#endif

namespace QNX {

/*
  CAN through a QNX CAN driver in raw-frame mode (dev-can-mcp251xfd, or
  any dev-can-* driver started with its raw-frame option): frames go out
  with the CAN_DEVCTL_TX_FRAME_RAW devctl() on /dev/canN/tx0, and a
  thread blocks in CAN_DEVCTL_RX_FRAME_RAW_BLOCK on /dev/canN/rx0 and
  queues what comes in.  Classic CAN only.
 */
class CANIface : public AP_HAL::CANIface {
public:
    CANIface(int index) : _index(index) {}

    bool init(const uint32_t bitrate) override;

    int16_t send(const AP_HAL::CANFrame& frame, uint64_t tx_deadline,
                 CanIOFlags flags) override;

    int16_t receive(AP_HAL::CANFrame& out_frame, uint64_t& out_timestamp_us,
                    CanIOFlags& out_flags) override;

    bool select(bool &read, bool &write,
                const AP_HAL::CANFrame* const pending_tx,
                uint64_t blocking_deadline) override;

    bool set_event_handle(AP_HAL::BinarySemaphore *handle) override;

    bool is_busoff() const override;
    uint32_t getErrorCount() const override;
    void clear_rx() override;
    bool is_initialized() const override { return _initialized; }

#if !defined(HAL_BOOTLOADER_BUILD)
    void get_stats(ExpandingString &str) override;
    const bus_stats_t *get_statistics(void) const override { return &_stats; }
#endif

protected:
    int8_t get_iface_num() const override { return _index; }
    bool add_to_rx_queue(const CanRxItem &rx_item) override;

private:
    bool _set_bitrate(uint32_t bitrate);
    void _rx_thread();
    void _update_errors();

    const uint8_t _index;
    bool _initialized;
    int _tx_fd = -1;
    int _rx_fd = -1;

    // the driver's transmit queue was full at this time: writes are not
    // ready again until the next frame received or 1 ms later
    uint64_t _tx_full_us;

    HAL_Semaphore _rx_sem;
    ObjectBuffer<CanRxItem> _rx_queue{128};
    AP_HAL::BinarySemaphore *_event;

    uint32_t _trec;             // last C1TREC-style error word of the driver
    uint32_t _last_error_poll_ms;
    bus_stats_t _stats;
};

}

#endif // HAL_NUM_CAN_IFACES
