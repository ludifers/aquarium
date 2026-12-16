#include "display.hpp"

#include "board_config.hpp"
#include <cmath>
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_log.h"

static const char* TAG = "display";

static constexpr size_t BAND_BYTES = board::LCD_WIDTH * Display::BAND_HEIGHT * sizeof(uint16_t);

int Display::width() const { return board::LCD_WIDTH; }
int Display::height() const { return board::LCD_HEIGHT; }

bool IRAM_ATTR Display::onTransferDone(esp_lcd_panel_io_handle_t, esp_lcd_panel_io_event_data_t*, void* ctx)
{
    auto* self = static_cast<Display*>(ctx);
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(self->freeBufs_, &woken);
    return woken == pdTRUE;
}

esp_err_t Display::init()
{
    // Backlight via LEDC PWM (dimmable). It stays off until the first frame is
    // drawn, so no power-on garbage is visible. 20 kHz is above audible range,
    // avoiding coil whine that some backlight circuits produce at low PWM rates.
    ledc_timer_config_t lt = {};
    lt.speed_mode = LEDC_LOW_SPEED_MODE;
    lt.duty_resolution = LEDC_TIMER_10_BIT;
    lt.timer_num = LEDC_TIMER_0;
    lt.freq_hz = 20000;
    lt.clk_cfg = LEDC_AUTO_CLK;
    ESP_RETURN_ON_ERROR(ledc_timer_config(&lt), TAG, "ledc timer");
    ledc_channel_config_t lc = {};
    lc.gpio_num = board::LCD_BL;
    lc.speed_mode = LEDC_LOW_SPEED_MODE;
    lc.channel = LEDC_CHANNEL_0;
    lc.timer_sel = LEDC_TIMER_0;
    lc.duty = 0;
    ESP_RETURN_ON_ERROR(ledc_channel_config(&lc), TAG, "ledc channel");

    spi_bus_config_t bus = {};
    bus.mosi_io_num = board::LCD_MOSI;
    bus.miso_io_num = -1;
    bus.sclk_io_num = board::LCD_SCLK;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = BAND_BYTES;
    ESP_RETURN_ON_ERROR(spi_bus_initialize(board::LCD_SPI_HOST, &bus, SPI_DMA_CH_AUTO), TAG, "spi bus");

    esp_lcd_panel_io_spi_config_t io = {};
    io.cs_gpio_num = board::LCD_CS;
    io.dc_gpio_num = board::LCD_DC;
    io.spi_mode = 0;
    io.pclk_hz = board::LCD_SPI_HZ;
    io.trans_queue_depth = 4;
    io.on_color_trans_done = &Display::onTransferDone;
    io.user_ctx = this;
    io.lcd_cmd_bits = 8;
    io.lcd_param_bits = 8;
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)board::LCD_SPI_HOST, &io, &io_),
                        TAG, "panel io");

    esp_lcd_panel_dev_config_t pc = {};
    pc.reset_gpio_num = board::LCD_RST;
    pc.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
    pc.bits_per_pixel = 16;
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_st7789(io_, &pc, &panel_), TAG, "st7789");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(panel_), TAG, "reset");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(panel_), TAG, "init");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_invert_color(panel_, board::LCD_INVERT), TAG, "invert");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_swap_xy(panel_, board::LCD_SWAP_XY), TAG, "swap");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_mirror(panel_, board::LCD_MIRROR_X, board::LCD_MIRROR_Y), TAG, "mirror");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(panel_, true), TAG, "display on");

    // Band buffers must be DMA-capable internal RAM (PSRAM would halve throughput).
    for (auto& b : bufs_) {
        b = static_cast<uint16_t*>(heap_caps_aligned_alloc(64, BAND_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
        ESP_RETURN_ON_FALSE(b, ESP_ERR_NO_MEM, TAG, "band buffer alloc");
    }
    freeBufs_ = xSemaphoreCreateCountingStatic(2, 2, &freeBufsStorage_);

    ESP_LOGI(TAG, "ST7789 %dx%d @ %d MHz, 2 x %u B band buffers", board::LCD_WIDTH, board::LCD_HEIGHT,
             board::LCD_SPI_HZ / 1000000, (unsigned)BAND_BYTES);
    return ESP_OK;
}

uint16_t* Display::acquireBand()
{
    xSemaphoreTake(freeBufs_, portMAX_DELAY);
    uint16_t* b = bufs_[next_];
    next_ ^= 1;
    return b;
}

esp_err_t Display::pushBand(int y, int rows, uint16_t* buf)
{
    esp_err_t err = esp_lcd_panel_draw_bitmap(panel_, 0, y, board::LCD_WIDTH, y + rows, buf);
    if (err != ESP_OK) {
        xSemaphoreGive(freeBufs_);   // transfer never started; release the buffer
        ESP_LOGE(TAG, "draw_bitmap failed: %s", esp_err_to_name(err));
    }
    return err;
}

void Display::waitIdle()
{
    // Take both buffers (= all transfers complete), then give them back.
    xSemaphoreTake(freeBufs_, portMAX_DELAY);
    xSemaphoreTake(freeBufs_, portMAX_DELAY);
    xSemaphoreGive(freeBufs_);
    xSemaphoreGive(freeBufs_);
}

void Display::setBacklight(bool on)
{
    backlightOn_ = on;
    applyBacklight();
}

void Display::setBrightness(float level)
{
    level = level < 0 ? 0 : (level > 1 ? 1 : level);
    if (std::fabs(level - brightness_) < 0.005f) return;   // avoid needless register writes
    brightness_ = level;
    applyBacklight();
}

void Display::applyBacklight()
{
    // Perceived brightness is non-linear; squaring gives a smoother-looking fade.
    const uint32_t duty = backlightOn_ ? static_cast<uint32_t>(brightness_ * brightness_ * 1023.0f) : 0;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}
