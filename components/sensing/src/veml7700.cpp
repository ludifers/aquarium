#include "veml7700.hpp"

#include "board_config.hpp"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "veml7700";

namespace {
constexpr uint8_t ADDR = 0x10;
constexpr uint8_t REG_CONF = 0x00;
constexpr uint8_t REG_ALS = 0x04;
constexpr uint16_t CONF_GAIN1_IT100_ON = 0x0000;
constexpr float LUX_PER_COUNT = 0.0672f;
constexpr int TIMEOUT_MS = 50;
}  // namespace

esp_err_t Veml7700::init()
{
    if (dev_) return powerOn();   // already set up: just retry talking to the chip

    i2c_master_bus_config_t bc = {};
    bc.i2c_port = board::SENSOR_I2C_PORT;
    bc.sda_io_num = board::SENSOR_SDA;
    bc.scl_io_num = board::SENSOR_SCL;
    bc.clk_source = I2C_CLK_SRC_DEFAULT;
    bc.glitch_ignore_cnt = 7;
    bc.flags.enable_internal_pullup = true;
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bc, &bus_), TAG, "bus");

    i2c_device_config_t dc = {};
    dc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dc.device_address = ADDR;
    dc.scl_speed_hz = board::SENSOR_I2C_HZ;
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus_, &dc, &dev_), TAG, "device");

    return powerOn();
}

esp_err_t Veml7700::powerOn()
{
    esp_err_t err = writeReg(REG_CONF, CONF_GAIN1_IT100_ON);
    if (err == ESP_OK) vTaskDelay(pdMS_TO_TICKS(120));   // first conversion needs one integration period
    return err;
}

esp_err_t Veml7700::writeReg(uint8_t reg, uint16_t val)
{
    uint8_t buf[3] = {reg, static_cast<uint8_t>(val & 0xFF), static_cast<uint8_t>(val >> 8)};
    return i2c_master_transmit(dev_, buf, sizeof buf, TIMEOUT_MS);
}

esp_err_t Veml7700::readReg(uint8_t reg, uint16_t& val)
{
    uint8_t d[2] = {};
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < 3 && err != ESP_OK; ++i) {
        err = i2c_master_transmit_receive(dev_, &reg, 1, d, 2, TIMEOUT_MS);
        if (err != ESP_OK) vTaskDelay(pdMS_TO_TICKS(5));
    }
    val = static_cast<uint16_t>(d[0] | (d[1] << 8));
    return err;
}

esp_err_t Veml7700::readLux(float& lux)
{
    uint16_t raw = 0;
    ESP_RETURN_ON_ERROR(readReg(REG_ALS, raw), TAG, "read ALS");
    lux = raw * LUX_PER_COUNT;
    return ESP_OK;
}
