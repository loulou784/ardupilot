#pragma once

#include <inttypes.h>

#include <AP_HAL/HAL.h>
#include <AP_HAL/SPIDevice.h>

#include "Semaphores.h"

#ifndef HAL_QNX_SPI_MAX_BUSES
#define HAL_QNX_SPI_MAX_BUSES 8
#endif

namespace QNX {

class SPIBus;

struct SPIDesc {
    /*
      QNX difference: io-spi names each device node in its configuration,
      so the board gives the node, where Linux opens
      /dev/spidev<bus>.<subdev>.  bus and subdev are the numbers in the
      device ID, as on Linux.
     */
    SPIDesc(const char *name_, uint16_t bus_, uint16_t subdev_, const char *node_,
            uint32_t mode_, uint8_t bits_per_word_, int16_t cs_pin_,
            uint32_t lowspeed_, uint32_t highspeed_)
        : name(name_), bus(bus_), subdev(subdev_), node(node_), mode(mode_)
        , bits_per_word(bits_per_word_), cs_pin(cs_pin_), lowspeed(lowspeed_)
        , highspeed(highspeed_)
    {
    }

    const char *name;
    uint16_t bus;
    uint16_t subdev;
    const char *node;
    uint32_t mode;
    uint8_t bits_per_word;
    int16_t cs_pin;
    uint32_t lowspeed;
    uint32_t highspeed;
};

class SPIDevice : public AP_HAL::SPIDevice {
public:
    SPIDevice(SPIBus &bus, SPIDesc &device_desc, int fd);
    virtual ~SPIDevice();

    bool set_speed(AP_HAL::Device::Speed speed) override;

    bool transfer(const uint8_t *send, uint32_t send_len,
                  uint8_t *recv, uint32_t recv_len) override;
    bool transfer_fullduplex(const uint8_t *send, uint8_t *recv,
                             uint32_t len) override;
    bool transfer_fullduplex(uint8_t *send_recv, uint32_t len) override;

    AP_HAL::Semaphore *get_semaphore() override;

    AP_HAL::Device::PeriodicHandle register_periodic_callback(
        uint32_t period_usec, AP_HAL::Device::PeriodicCb) override;
    bool adjust_periodic_callback(
        AP_HAL::Device::PeriodicHandle h, uint32_t period_usec) override;
    bool unregister_callback(AP_HAL::Device::PeriodicHandle h) override;

protected:
    SPIBus &_bus;
    SPIDesc &_desc;
    const int _fd;
    AP_HAL::DigitalSource *_cs = nullptr;
    uint32_t _speed;
    uint32_t _last_error_ms = 0;

    // one exchange of len bytes, with CS held: send_len bytes from send,
    // then zeros; the first skip bytes received are dropped, the rest
    // stored in recv
    bool _exchange(const uint8_t *send, uint32_t send_len,
                   uint8_t *recv, uint32_t skip, uint32_t len);

    // select and deselect the device, if using a GPIO chip select
    void _cs_assert();
    void _cs_release();
};

class SPIDeviceManager : public AP_HAL::SPIDeviceManager {
public:
    friend class SPIDevice;

    static SPIDeviceManager *from(AP_HAL::SPIDeviceManager *spi_mgr)
    {
        return static_cast<SPIDeviceManager*>(spi_mgr);
    }

    SPIDeviceManager() { }

    AP_HAL::SPIDevice *get_device_ptr(const char *name) override;

    // stop all bus threads and wait for them
    void teardown();

    uint8_t get_count() override;
    const char *get_device_name(uint8_t idx) override;

protected:
    // as for I2C, a bus is opened on first use and stays open
    SPIBus *_buses[HAL_QNX_SPI_MAX_BUSES] {};
    Semaphore _buses_semaphore;

    static const uint8_t _n_device_desc;
    static SPIDesc _device[];
};

}