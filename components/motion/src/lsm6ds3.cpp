#include "lsm6ds3.hpp"

#include "board_config.hpp"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "lsm6ds3";

namespace {
constexpr uint8_t WHO_AM_I  = 0x0F;
constexpr uint8_t CTRL1_XL  = 0x10;
constexpr uint8_t CTRL2_G   = 0x11;
constexpr uint8_t CTRL3_C   = 0x12;
constexpr uint8_t OUTX_L_G  = 0x22;   // gyro XYZ then accel XYZ, 12 bytes contiguous
constexpr int TIMEOUT_MS = 20;

constexpr float ACC_G_PER_LSB   = 0.122f / 1000.0f;   // +-4 g
constexpr float GYRO_DPS_PER_LSB = 70.0f / 1000.0f;   // +-2000 dps
}  // namespace

esp_err_t Lsm6ds3::writeReg(uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(dev_, buf, sizeof buf, TIMEOUT_MS);
}

esp_err_t Lsm6ds3::probe(uint8_t addr)
{
    i2c_device_config_t dc = {};
    dc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dc.device_address = addr;
    dc.scl_speed_hz = board::IMU_I2C_HZ;
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus_, &dc, &dev_), TAG, "add device");

    uint8_t reg = WHO_AM_I, id = 0;
    esp_err_t err = i2c_master_transmit_receive(dev_, &reg, 1, &id, 1, TIMEOUT_MS);
    if (err == ESP_OK && (id == 0x6A || id == 0x69)) {
        ESP_LOGI(TAG, "found at 0x%02X (WHO_AM_I 0x%02X)", addr, id);
        return ESP_OK;
    }
    if (err == ESP_OK) ESP_LOGW(TAG, "0x%02X answered with unexpected WHO_AM_I 0x%02X", addr, id);
    i2c_master_bus_rm_device(dev_);
    dev_ = nullptr;
    return ESP_ERR_NOT_FOUND;
}

esp_err_t Lsm6ds3::init()
{
    i2c_master_bus_config_t bc = {};
    bc.i2c_port = board::IMU_I2C_PORT;
    bc.sda_io_num = board::IMU_SDA;
    bc.scl_io_num = board::IMU_SCL;
    bc.clk_source = I2C_CLK_SRC_DEFAULT;
    bc.glitch_ignore_cnt = 7;
    bc.flags.enable_internal_pullup = true;
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bc, &bus_), TAG, "bus");

    // SA0/SDO selects the address; breakouts differ, so try both.
    if (probe(0x6A) != ESP_OK && probe(0x6B) != ESP_OK) {
        ESP_LOGE(TAG, "no LSM6DS3 on SDA=%d SCL=%d", board::IMU_SDA, board::IMU_SCL);
        return ESP_ERR_NOT_FOUND;
    }

    ESP_RETURN_ON_ERROR(writeReg(CTRL3_C, 0x01), TAG, "reset");
    vTaskDelay(pdMS_TO_TICKS(20));
    ESP_RETURN_ON_ERROR(writeReg(CTRL3_C, 0x44), TAG, "ctrl3");   // BDU + auto-increment
    ESP_RETURN_ON_ERROR(writeReg(CTRL1_XL, 0x48), TAG, "accel");  // 104 Hz, +-4 g
    ESP_RETURN_ON_ERROR(writeReg(CTRL2_G, 0x4C), TAG, "gyro");    // 104 Hz, +-2000 dps
    return ESP_OK;
}

bool Lsm6ds3::read(ImuSample& out)
{
    uint8_t reg = OUTX_L_G, d[12];
    if (i2c_master_transmit_receive(dev_, &reg, 1, d, sizeof d, TIMEOUT_MS) != ESP_OK) return false;
    auto s16 = [&](int i) { return static_cast<int16_t>(d[i] | (d[i + 1] << 8)); };

    // Chip-frame values, then mapped to the device frame (see board_config.hpp).
    const float g[3] = {s16(0) * GYRO_DPS_PER_LSB, s16(2) * GYRO_DPS_PER_LSB, s16(4) * GYRO_DPS_PER_LSB};
    const float a[3] = {s16(6) * ACC_G_PER_LSB, s16(8) * ACC_G_PER_LSB, s16(10) * ACC_G_PER_LSB};
    const auto& m = board::IMU_AXIS_MAP;
    out.ax = a[m[0].axis] * m[0].sign; out.ay = a[m[1].axis] * m[1].sign; out.az = a[m[2].axis] * m[2].sign;
    out.gx = g[m[0].axis] * m[0].sign; out.gy = g[m[1].axis] * m[1].sign; out.gz = g[m[2].axis] * m[2].sign;

    // Every ~2 s, log the mapped accel so mounting orientation can be checked.
    if (++logCount_ >= 200) {
        logCount_ = 0;
        ESP_LOGI(TAG, "accel x=%+.2f y=%+.2f z=%+.2f g", out.ax, out.ay, out.az);
    }
    return true;
}
