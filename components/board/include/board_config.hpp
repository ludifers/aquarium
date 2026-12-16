#pragma once
// ---------------------------------------------------------------------------
// Board configuration: the ONLY place that knows about pins and bus settings.
// Porting to a custom PCB means editing this file and nothing else.
// Values verified by the hardware test program (reference/hw_test/).
// ---------------------------------------------------------------------------
#include "driver/gpio.h"
#include "driver/spi_common.h"
#include "driver/i2c_types.h"

namespace board {

// ---- ST7789 LCD (SPI) ----
inline constexpr spi_host_device_t LCD_SPI_HOST = SPI2_HOST;
inline constexpr gpio_num_t LCD_MOSI = GPIO_NUM_11;   // "DIN"
inline constexpr gpio_num_t LCD_SCLK = GPIO_NUM_12;   // "CLK"
inline constexpr gpio_num_t LCD_CS   = GPIO_NUM_10;
inline constexpr gpio_num_t LCD_DC   = GPIO_NUM_13;
inline constexpr gpio_num_t LCD_RST  = GPIO_NUM_14;
inline constexpr gpio_num_t LCD_BL   = GPIO_NUM_15;
inline constexpr int  LCD_SPI_HZ     = 40 * 1000 * 1000;  // hw test used 20 MHz; 40 MHz doubles frame rate
inline constexpr bool LCD_INVERT     = true;              // this panel needs color inversion
// Landscape orientation (hw test rotation 1)
inline constexpr bool LCD_SWAP_XY    = true;
inline constexpr bool LCD_MIRROR_X   = false;
inline constexpr bool LCD_MIRROR_Y   = true; // flipped 180 deg from hw test (2026-12-09)
inline constexpr int  LCD_WIDTH      = 320;   // after rotation
inline constexpr int  LCD_HEIGHT     = 240;

// ---- VEML7700 light sensor (I2C) ----
inline constexpr i2c_port_num_t SENSOR_I2C_PORT = I2C_NUM_0;
inline constexpr gpio_num_t SENSOR_SDA = GPIO_NUM_5;
inline constexpr gpio_num_t SENSOR_SCL = GPIO_NUM_4;
inline constexpr uint32_t   SENSOR_I2C_HZ = 50000;

// ---- LSM6DS3TR-C IMU (own I2C bus) ----
inline constexpr i2c_port_num_t IMU_I2C_PORT = I2C_NUM_1;
inline constexpr gpio_num_t IMU_SDA = GPIO_NUM_6;
inline constexpr gpio_num_t IMU_SCL = GPIO_NUM_7;
inline constexpr uint32_t   IMU_I2C_HZ = 400000;
// Chip axis -> device axis (x = screen right, y = screen up, z = out of screen).
// Depends on how the breakout is mounted; fix here if tilt goes the wrong way.
struct AxisMap { int axis; float sign; };
inline constexpr AxisMap IMU_AXIS_MAP[3] = {{0, -1.0f}, {1, -1.0f}, {2, 1.0f}};  // chip sits rotated 180 deg vs the (flipped) LCD

// ---- MAX98357A amplifier (I2S) ----
inline constexpr gpio_num_t AMP_LRC  = GPIO_NUM_17;
inline constexpr gpio_num_t AMP_BCLK = GPIO_NUM_16;
inline constexpr gpio_num_t AMP_DIN  = GPIO_NUM_18;

// ---- On-board BOOT button (active low). Test input until the IMU arrives. ----
inline constexpr gpio_num_t BUTTON_BOOT = GPIO_NUM_0;

}  // namespace board
