#include "light_monitor.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include "esp_check.h"
#include "esp_log.h"
#include "events.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "veml7700.hpp"

static const char* TAG = "light";

namespace light_monitor {
namespace {

constexpr int PERIOD_MS = 100;
constexpr int RETRY_MS = 5000;

Config s_cfg;
Veml7700 s_sensor;
std::atomic<float> s_daylight{1.0f};
std::atomic<float> s_lux{100.0f};
std::atomic<bool> s_available{false};

void task(void*)
{
    bool initialized = false;
    float logLux = 0;
    bool haveFilter = false;
    bool isDark = false;            // reported state (behaviour starts "bright")
    float candidateTime = 0;        // how long the opposite condition has held
    int failures = 0;
    int logCounter = 0;
    float held = 1.0f, shown = 1.0f, fadeFrom = 1.0f, fadeT = 1.0f;
    const float dt = PERIOD_MS / 1000.0f;
    const float alpha = 1.0f - std::exp(-dt / s_cfg.filterTauS);

    while (true) {
        if (!initialized) {
            initialized = (s_sensor.init() == ESP_OK);
            if (!initialized) {
                s_available = false;
                ESP_LOGW(TAG, "VEML7700 not found; assuming daylight, retrying in %d s", RETRY_MS / 1000);
                vTaskDelay(pdMS_TO_TICKS(RETRY_MS));
                continue;
            }
            ESP_LOGI(TAG, "VEML7700 ready");
        }

        float raw;
        if (s_sensor.readLux(raw) != ESP_OK) {
            // Transient glitches are tolerated; persistent failure triggers a re-init
            // (the hardware test showed the chip can drop off the bus on a bad contact).
            if (++failures == 10) {
                ESP_LOGW(TAG, "sensor stopped responding; re-initialising");
                s_available = false;
                s_sensor.powerOn();
            }
            vTaskDelay(pdMS_TO_TICKS(failures > 10 ? 1000 : PERIOD_MS));
            continue;
        }
        if (failures >= 10) ESP_LOGI(TAG, "sensor recovered");
        failures = 0;
        s_available = true;

        // --- filter in log space ---
        const float l = std::log10(std::max(raw, 0.05f));
        logLux = haveFilter ? logLux + alpha * (l - logLux) : l;
        haveFilter = true;
        const float filtered = std::pow(10.0f, logLux);
        s_lux = filtered;

        const float lo = std::log10(s_cfg.nightLux), hi = std::log10(s_cfg.dayLux);
        const float measured = std::clamp((logLux - lo) / (hi - lo), 0.0f, 1.0f);

        // --- hysteresis + dwell (lights off must last darkDwellS, lights on only dwellS) ---
        const bool wantsChange = isDark ? (filtered > s_cfg.brightAboveLux) : (filtered < s_cfg.darkBelowLux);
        candidateTime = wantsChange ? candidateTime + dt : std::max(0.0f, candidateTime - 2 * dt);   // a brief dip only sets it back a little
        if (candidateTime >= (isDark ? s_cfg.dwellS : s_cfg.darkDwellS)) {
            isDark = !isDark;
            candidateTime = 0;
            fadeFrom = shown;   // start the slow fade from whatever is on screen now
            fadeT = 0;
            ESP_LOGI(TAG, "room is now %s (%.1f lux)", isDark ? "DARK" : "BRIGHT", filtered);
            events::post({isDark ? EventType::LightDark : EventType::LightBright, filtered});
        }

        // --- reported daylight ---
        // The scene is either full day or full night, and only changes when the
        // dwell confirms the switch: then it fades over fadeS. The live reading
        // never moves it directly, so nothing changes until the wait is over.
        fadeT = std::min(fadeT + dt / s_cfg.fadeS, 1.0f);
        held = fadeFrom + ((isDark ? 0.0f : 1.0f) - fadeFrom) * fadeT;
        shown = held;
        (void)measured;
        s_daylight = shown;

        if (++logCounter % 50 == 0)
            ESP_LOGI(TAG, "raw=%.1f filtered=%.1f lux daylight=%.2f %s", raw, filtered, s_daylight.load(),
                     isDark ? "DARK" : "BRIGHT");

        vTaskDelay(pdMS_TO_TICKS(PERIOD_MS));
    }
}

}  // namespace

esp_err_t start(const Config& cfg)
{
    s_cfg = cfg;
    BaseType_t ok = xTaskCreatePinnedToCore(task, "light", 4096, nullptr, 4, nullptr, 0);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

float daylight() { return s_daylight.load(); }
float lux() { return s_lux.load(); }
bool available() { return s_available.load(); }

}  // namespace light_monitor
