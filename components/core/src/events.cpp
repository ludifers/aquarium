#include "events.hpp"

#include <atomic>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

static const char* TAG = "events";

namespace {
constexpr int DEPTH = 16;
StaticQueue_t s_queueStorage;
uint8_t s_queueBuffer[DEPTH * sizeof(Event)];
QueueHandle_t s_queue = nullptr;
std::atomic<uint32_t> s_dropped{0};
}  // namespace

const char* toString(EventType t)
{
    switch (t) {
        case EventType::Tap:         return "TAP";
        case EventType::Shake:       return "SHAKE";
        case EventType::LightDark:   return "LIGHT_DARK";
        case EventType::Moved: return "MOVED";
        case EventType::LightBright: return "LIGHT_BRIGHT";
    }
    return "?";
}

namespace events {

void init()
{
    if (!s_queue) s_queue = xQueueCreateStatic(DEPTH, sizeof(Event), s_queueBuffer, &s_queueStorage);
}

bool post(const Event& e)
{
    if (s_queue && xQueueSend(s_queue, &e, 0) == pdTRUE) {
        ESP_LOGI(TAG, "posted %s", toString(e.type));
        return true;
    }
    s_dropped++;
    ESP_LOGW(TAG, "dropped %s (queue full)", toString(e.type));
    return false;
}

bool poll(Event& out) { return s_queue && xQueueReceive(s_queue, &out, 0) == pdTRUE; }

uint32_t dropped() { return s_dropped.load(); }

}  // namespace events
