#include "AnalogIn_ADS1115.h"

#if HAL_QNX_ADS1115_ENABLED

using namespace QNX;

extern const AP_HAL::HAL &hal;

AnalogSource_ADS1115::AnalogSource_ADS1115(int16_t pin):
    _pin(pin),
    _value(0.0f)
{
}

bool AnalogSource_ADS1115::set_pin(uint8_t pin)
{
    _pin = pin;
    return true;
}

float AnalogSource_ADS1115::read_average()
{
    return read_latest();
}

float AnalogSource_ADS1115::read_latest()
{
    return _value;
}

float AnalogSource_ADS1115::voltage_average()
{
    return _value;
}

float AnalogSource_ADS1115::voltage_latest()
{
    return _value;
}

float AnalogSource_ADS1115::voltage_average_ratiometric()
{
    return _value;
}

AnalogIn_ADS1115::AnalogIn_ADS1115()
{
    _adc = NEW_NOTHROW AP_ADC_ADS1115();
    _channels_number = _adc->get_channels_number();
}

AP_HAL::AnalogSource* AnalogIn_ADS1115::channel(int16_t pin)
{
    WITH_SEMAPHORE(_semaphore);
    for (uint8_t j = 0; j < _channels_number; j++) {
        if (_channels[j] == nullptr) {
            _channels[j] = NEW_NOTHROW AnalogSource_ADS1115(pin);
            return _channels[j];
        }
    }

    DEV_PRINTF("Out of analog channels\n");
    return nullptr;
}

void AnalogIn_ADS1115::init()
{
    if (!_adc->init()) {
        DEV_PRINTF("ADS1115: no ADC on I2C bus %u\n", unsigned(ADS1115_I2C_BUS));
        return;
    }

    hal.scheduler->register_timer_process(FUNCTOR_BIND_MEMBER(&AnalogIn_ADS1115::_update, void));
}

float AnalogIn_ADS1115::board_voltage()
{
#ifdef HAL_QNX_ADS1115_BOARD_VOLTAGE_PIN
    return _board_voltage;
#else
    // not measured
    return 5.0f;
#endif
}

float AnalogIn_ADS1115::servorail_voltage()
{
    return _servorail_voltage;
}

void AnalogIn_ADS1115::_update()
{
    if (AP_HAL::micros() - _last_update_timestamp < 100000) {
        return;
    }

    adc_report_s reports[ADS1115_ADC_MAX_CHANNELS];

    const size_t rc = _adc->read(reports, ADS1115_ADC_MAX_CHANNELS);

    WITH_SEMAPHORE(_semaphore);
    for (size_t i = 0; i < rc; i++) {
        const float volts = reports[i].data / 1000;
        for (uint8_t j = 0; j < _channels_number; j++) {
            AnalogSource_ADS1115 *source = _channels[j];
            if (source != nullptr && reports[i].id == source->_pin) {
                source->_value = volts;
            }
        }
#ifdef HAL_QNX_ADS1115_BOARD_VOLTAGE_PIN
        if (reports[i].id == HAL_QNX_ADS1115_BOARD_VOLTAGE_PIN) {
            _board_voltage = volts * HAL_QNX_ADS1115_BOARD_VOLTAGE_SCALE;
        }
#endif
#ifdef HAL_QNX_ADS1115_SERVORAIL_PIN
        if (reports[i].id == HAL_QNX_ADS1115_SERVORAIL_PIN) {
            _servorail_voltage = volts * HAL_QNX_ADS1115_SERVORAIL_SCALE;
        }
#endif
    }

    _last_update_timestamp = AP_HAL::micros();
}

#endif // HAL_QNX_ADS1115_ENABLED
