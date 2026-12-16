// Aquarium monitor: VEML7700 light sensor + ST7789 LCD + MAX98357A speaker
//
// Wiring (ESP32-S3):
//   Sensor: SDA=5  SCL=4
//   LCD:    DIN=11 CLK=12 CS=10 DC=13 RST=14 BL=15
//   Amp:    LRC=16 BCLK=17 DIN=18
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "lcd.h"
#include "audio.h"

#define SDA_PIN       5
#define SCL_PIN       4
#define VEML7700_ADDR 0x10
#define REG_CONF      0x00
#define REG_ALS       0x04

// Gain x1, integration time 100 ms -> 0.0672 lux per count (max ~4400 lux)
#define LUX_PER_COUNT 0.0672f

// Bright/dark switching points (gap between them stops flickering)
#define BRIGHT_ABOVE  30.0f
#define DARK_BELOW    15.0f

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t veml;

static esp_err_t veml_write(uint8_t reg, uint16_t val)
{
    uint8_t buf[3] = { reg, val & 0xFF, val >> 8 };
    return i2c_master_transmit(veml, buf, 3, 100);
}

static esp_err_t veml_read(uint8_t reg, uint16_t *val)
{
    uint8_t d[2] = {0};
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < 3 && err != ESP_OK; i++) {   // retry glitches
        err = i2c_master_transmit_receive(veml, &reg, 1, d, 2, 100);
        if (err != ESP_OK) vTaskDelay(pdMS_TO_TICKS(10));
    }
    *val = d[0] | (d[1] << 8);
    return err;
}

static void sensor_start(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = VEML7700_ADDR,
        .scl_speed_hz = 50000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &veml));

    while (veml_write(REG_CONF, 0x0000) != ESP_OK) {  // gain x1, 100ms, power on
        printf("Light sensor not responding, check wiring... retrying\n");
        lcd_show_lux(0, false);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    vTaskDelay(pdMS_TO_TICKS(150));
}

static void chime_startup(void) { audio_beep(523, 120); audio_beep(659, 120); audio_beep(784, 200); }
static void chime_bright(void)  { audio_beep(600, 150); audio_beep(900, 250); }
static void chime_dark(void)    { audio_beep(900, 150); audio_beep(600, 250); }

void app_main(void)
{
    lcd_start();
    audio_start();
    chime_startup();
    sensor_start();

    int state = -1;   // -1 unknown, 0 dark, 1 bright
    while (1) {
        uint16_t als;
        if (veml_read(REG_ALS, &als) == ESP_OK) {
            float lux = als * LUX_PER_COUNT;

            int new_state = state;
            if (lux > BRIGHT_ABOVE) new_state = 1;
            else if (lux < DARK_BELOW) new_state = 0;
            else if (state == -1) new_state = lux >= (BRIGHT_ABOVE + DARK_BELOW) / 2;

            if (new_state != state) {
                if (state != -1) {                 // no chime on first reading
                    if (new_state) chime_bright(); else chime_dark();
                }
                state = new_state;
                printf("Now %s\n", state ? "BRIGHT" : "DARK");
            }

            printf("Lux: %.1f  %s\n", lux, state ? "BRIGHT" : "DARK");
            lcd_show_lux(lux, true);
            lcd_show_status(state ? "BRIGHT" : "DARK", state);
        } else {
            printf("Read failed\n");
            lcd_show_lux(0, false);
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
