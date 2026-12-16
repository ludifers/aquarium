#pragma once
// ST7789 display driver with double-buffered, DMA-driven band transfers.
//
// The frame is sent as horizontal bands. While DMA sends one band buffer to the
// panel, the CPU renders the next band into the other buffer. A counting
// semaphore (given from the SPI "transfer done" ISR) tracks free buffers, so
// the renderer only blocks when it is genuinely ahead of the SPI bus.
#include <cstdint>
#include "esp_err.h"
#include "esp_lcd_panel_io.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

class Display {
public:
    static constexpr int BAND_HEIGHT = 24;   // 320x24x2 = 15 KB per buffer

    esp_err_t init();

    int width() const;
    int height() const;

    // Blocks until a band buffer is free (its previous DMA transfer finished).
    uint16_t* acquireBand();
    // Queues an asynchronous transfer of `rows` rows starting at y. Returns immediately.
    esp_err_t pushBand(int y, int rows, uint16_t* buf);
    // Blocks until all queued transfers are done.
    void waitIdle();

    void setBacklight(bool on);
    void setBrightness(float level);   // 0..1, PWM-dimmed backlight

private:
    static bool onTransferDone(esp_lcd_panel_io_handle_t, esp_lcd_panel_io_event_data_t*, void* ctx);

    esp_lcd_panel_io_handle_t io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    uint16_t* bufs_[2] = {nullptr, nullptr};
    int next_ = 0;
    float brightness_ = 1.0f;
    bool backlightOn_ = false;
    void applyBacklight();
    SemaphoreHandle_t freeBufs_ = nullptr;
    StaticSemaphore_t freeBufsStorage_;
};
