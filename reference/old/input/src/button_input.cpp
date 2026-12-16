#include "button_input.hpp"

#include "board_config.hpp"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "events.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "button";

namespace {
constexpr int POLL_MS = 10;
constexpr int DEBOUNCE_MS = 30;
constexpr int LONG_PRESS_MS = 700;
constexpr int DOUBLE_GAP_MS = 350;

void task(void*)
{
    bool stable = false, lastRaw = false;
    int64_t rawChangedAt = 0, pressedAt = 0, releasedAt = 0;
    bool longFired = false;
    int clicks = 0;

    while (true) {
        const int64_t now = esp_timer_get_time() / 1000;
        const bool raw = gpio_get_level(board::BUTTON_BOOT) == 0;   // active low

        // Debounce: accept a level only after it has been stable for DEBOUNCE_MS.
        if (raw != lastRaw) { lastRaw = raw; rawChangedAt = now; }
        if (raw != stable && now - rawChangedAt >= DEBOUNCE_MS) {
            stable = raw;
            if (stable) { pressedAt = now; longFired = false; }
            else {
                releasedAt = now;
                if (!longFired) clicks++;
            }
        }

        // Long press fires while still held (feels immediate).
        if (stable && !longFired && now - pressedAt >= LONG_PRESS_MS) {
            longFired = true;
            clicks = 0;
            events::post({EventType::Shake, 1.0f});
        }

        // Resolve clicks once no further press can follow.
        if (!stable && clicks > 0 && now - releasedAt >= DOUBLE_GAP_MS) {
            events::post({EventType::Tap});   // light is now driven by the real sensor
            clicks = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}
}  // namespace

namespace button_input {

esp_err_t start()
{
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = 1ULL << board::BUTTON_BOOT;
    cfg.mode = GPIO_MODE_INPUT;
    cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    ESP_RETURN_ON_ERROR(gpio_config(&cfg), TAG, "gpio");
    BaseType_t ok = xTaskCreatePinnedToCore(task, "button", 3072, nullptr, 3, nullptr, 0);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "task");
    ESP_LOGI(TAG, "BOOT button: tap=short press, shake=hold");
    return ESP_OK;
}

}  // namespace button_input
