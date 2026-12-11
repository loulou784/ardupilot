#pragma once

#include "AP_HAL_QNX.h"

#ifndef HAL_QNX_ADS1115_ENABLED
#define HAL_QNX_ADS1115_ENABLED 0
#endif

#if HAL_QNX_ADS1115_ENABLED

#include <AP_ADC/AP_ADC_ADS1115.h>

#define ADS1115_ADC_MAX_CHANNELS 6

/*
  analog inputs read from a TI ADS1115 through AP_ADC_ADS1115, as on
  Linux.  Pins are the driver's channel numbers: 0 = AIN1-AIN3,
  1 = AIN2-AIN3, 2..5 = AIN0..AIN3 single-ended.  Values are in volts
 */
class QNX::AnalogSource_ADS1115 : public AP_HAL::AnalogSource {
public:
    friend class QNX::AnalogIn_ADS1115;
    AnalogSource_ADS1115(int16_t pin);
    float read_average() override;
    float read_latest() override;
    bool set_pin(uint8_t p) override;
    float voltage_average() override;
    float voltage_latest() override;
    float voltage_average_ratiometric() override;
private:
    int16_t _pin;
    float _value;
};

class QNX::AnalogIn_ADS1115 : public AP_HAL::AnalogIn {
public:
    AnalogIn_ADS1115();

    void init() override;
    AP_HAL::AnalogSource *channel(int16_t n) override;

    // the board's 5V and servo rails, when the board wires them to the ADC
    float board_voltage() override;
    float servorail_voltage() override;

private:
    uint8_t _channels_number;
    void _update();

    AP_ADC_ADS1115 *_adc;
    AnalogSource_ADS1115 *_channels[ADS1115_ADC_MAX_CHANNELS];
    uint32_t _last_update_timestamp;
    float _board_voltage;
    float _servorail_voltage;
    HAL_Semaphore _semaphore;
};

#endif // HAL_QNX_ADS1115_ENABLED
