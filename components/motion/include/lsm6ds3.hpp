#pragma once
// LSM6DS3TR-C 6-axis IMU over I2C (accel +-4 g, gyro +-2000 dps, 104 Hz).
#include "driver/i2c_master.h"
#include "imu.hpp"

class Lsm6ds3 : public Imu {
public:
    esp_err_t init() override;
    bool read(ImuSample& out) override;
    const char* name() const override { return "LSM6DS3TR-C"; }

private:
    esp_err_t probe(uint8_t addr);
    esp_err_t writeReg(uint8_t reg, uint8_t val);

    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t dev_ = nullptr;
    int logCount_ = 0;
};
