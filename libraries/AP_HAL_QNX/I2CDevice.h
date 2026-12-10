#pragma once

#include <inttypes.h>

#include <AP_HAL/HAL.h>
#include <AP_HAL/I2CDevice.h>

#include "Semaphores.h"

#ifndef HAL_QNX_I2C_MAX_BUSES
#define HAL_QNX_I2C_MAX_BUSES 16
#endif

namespace QNX {

class I2CBus;

class I2CDevice : public AP_HAL::I2CDevice {
public:
    static I2CDevice *from(AP_HAL::I2CDevice *dev)
    {
        return static_cast<I2CDevice*>(dev);
    }

    I2CDevice(I2CBus &bus, uint8_t address);
    ~I2CDevice() { }

    void set_address(uint8_t address) override { _address = address; }
    void set_retries(uint8_t retries) override { _retries = retries; }

    // the bus clock is set per bus, in I2CDeviceManager::get_device_ptr()
    bool set_speed(enum Device::Speed speed) override { return true; }

    bool transfer(const uint8_t *send, uint32_t send_len,
                  uint8_t *recv, uint32_t recv_len) override;

    bool read_registers_multiple(uint8_t first_reg, uint8_t *recv,
                                 uint32_t recv_len, uint8_t times) override;

    AP_HAL::Semaphore *get_semaphore() override;

    AP_HAL::Device::PeriodicHandle register_periodic_callback(
        uint32_t period_usec, AP_HAL::Device::PeriodicCb) override;
    bool adjust_periodic_callback(
        AP_HAL::Device::PeriodicHandle h, uint32_t period_usec) override;
    bool unregister_callback(AP_HAL::Device::PeriodicHandle h) override;

    void set_split_transfers(bool set) override { _split_transfers = set; }

protected:
    I2CBus &_bus;
    uint8_t _address;
    uint8_t _retries = 0;
    bool _split_transfers = false;
};

class I2CDeviceManager : public AP_HAL::I2CDeviceManager {
public:
    static I2CDeviceManager *from(AP_HAL::I2CDeviceManager *i2c_mgr)
    {
        return static_cast<I2CDeviceManager*>(i2c_mgr);
    }

    I2CDeviceManager() { }

    AP_HAL::I2CDevice *get_device_ptr(uint8_t bus, uint8_t address,
                                     uint32_t bus_clock=400000,
                                     bool use_smbus = false,
                                     uint32_t timeout_ms=4) override;

    // stop all bus threads and wait for them
    void teardown();

    uint32_t get_bus_mask(void) const override;
    uint32_t get_bus_mask_external(void) const override;
    uint32_t get_bus_mask_internal(void) const override;

protected:
    /*
      QNX difference: a bus is opened on first use and stays open, where
      Linux closes it with its last device: a bus whose thread runs
      callbacks must not be freed under it.
     */
    I2CBus *_buses[HAL_QNX_I2C_MAX_BUSES] {};
    Semaphore _buses_semaphore;
};

}