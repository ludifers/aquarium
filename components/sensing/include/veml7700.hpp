#pragma once
// VEML7700 ambient light sensor driver (I2C, address 0x10).
// Settings verified in the hardware test: gain x1, 100 ms integration
// -> 0.0672 lux per count, ~0.07 .. 4400 lux range.
#include <cstdint>
#include "driver/i2c_master.h"
#include "esp_err.h"

class Veml7700 {
public:
    esp_err_t init();               // creates the I2C bus + device and powers the sensor on
    esp_err_t powerOn();            // (re)writes the config register; use to recover
    esp_err_t readLux(float& lux);  // retries transient bus errors internally

private:
    esp_err_t writeReg(uint8_t reg, uint16_t val);
    esp_err_t readReg(uint8_t reg, uint16_t& val);

    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t dev_ = nullptr;
};
