// Virtual Aquarium - ESP32-S3 desktop companion
// Restart (2026-12-15): particle water + night mode + the octopus, rebuilt
// from scratch in stages (old code is in reference/old/). Stage 1: it floats.
//
// Task layout (see docs/ARCHITECTURE.md):
//   render  (core 1, prio 5): fixed-rate loop -> night mode -> draw upright tank frame
//   present (core 0, prio 5): finished frame -> bands -> DMA
//   water   (core 0, prio 3): particle water physics, in parallel with drawing
//   light   (core 0, prio 4): VEML7700 10 Hz -> filter -> daylight + dark/bright events
//   motion  (core 0, prio 4): IMU 100 Hz -> gravity + shake detection
#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "gravity_tank.hpp"
#include "display.hpp"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "events.hpp"
#include "light_monitor.hpp"
#include "lsm6ds3.hpp"
#include "motion.hpp"
#include "octopus.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rng.hpp"
#include "freertos/queue.h"

static const char* TAG = "app";

namespace {

constexpr int TARGET_FPS = 30;
// Without the real IMU: synthetic tilts (no shakes).
constexpr bool FAKE_IMU_SHAKES = false;
// Night lamp: a shake lights the tank for this long (overrides the dark).
constexpr float LAMP_HOLD_S = 60.0f;
// The octopus swims on its own once the tank has been still this long.
constexpr float STILL_BEFORE_SWIM_S = 2.0f;
// The octopus falls asleep this long after the last shake: in a dark room / in any light.
constexpr float SLEEP_DARK_S = 30.0f;
constexpr float SLEEP_ANY_S = 1800.0f;
// Shaking must last this long to wake it (tilts can briefly look like shakes).
constexpr float WAKE_SHAKE_S = 0.5f;

Display g_display;
GravityTank g_tank;
Octopus g_octopus;
Rng g_rng;
Lsm6ds3 g_imu;
FakeImu g_fakeImu(FAKE_IMU_SHAKES);   // fallback if the real IMU is missing

// ---- water physics (core 0) ----
// The particle water is the heaviest computation (~25 ms per step), so it runs
// on core 0 alongside the present task, which mostly waits on SPI DMA. Core 1
// draws the latest finished water shape meanwhile.
void waterTask(void*)
{
    TickType_t wake = xTaskGetTickCount();
    int64_t last = esp_timer_get_time(), busy = 0;
    int n = 0;
    while (true) {
        const int64_t t0 = esp_timer_get_time();
        const float dt = std::min((t0 - last) / 1e6f, 0.05f);
        last = t0;
        // Device frame is y-up, screen is y-down; x is mirrored on purpose
        // (tilting right sends everything left).
        // While shaken, the water is thrown every which way (a fast back-and-forth
        // shake would otherwise cancel out between steps).
        {
            static bool wasShaking = false;
            if (motion::shaking() != wasShaking) {
                wasShaking = motion::shaking();
                ESP_LOGI("water", "shake mode %s (accel %.2f g)", wasShaking ? "ON" : "OFF",
                         std::hypot(motion::dynamicAccelX(), motion::dynamicAccelY()));
            }
        }
        g_tank.setAgitation(motion::shaking() ? std::clamp(std::hypot(motion::dynamicAccelX(), motion::dynamicAccelY()), 0.7f, 2.0f) : 0.0f);
        g_tank.simulate(dt, -motion::gravityX(), -motion::gravityY(), -motion::dynamicAccelX(), -motion::dynamicAccelY());
        busy += esp_timer_get_time() - t0;
        if (++n == 150) { ESP_LOGI(TAG, "water sim %.1f ms/step", busy / 150000.0f); busy = 0; n = 0; }
        // Always yield at least 2 ms, so core 0's idle task (watchdog) and
        // lower-priority work still run when a step takes the whole period.
        if (xTaskDelayUntil(&wake, pdMS_TO_TICKS(1000 / TARGET_FPS)) == pdFALSE) {
            vTaskDelay(pdMS_TO_TICKS(2));
            wake = xTaskGetTickCount();
        }
    }
}

// ---- two-stage frame pipeline ----
// render  (core 1): simulate, draw the upright tank into a free frame buffer.
// present (core 0): copy that frame to the screen band by band (DMA).
// Two buffers let core 1 draw frame N+1 while core 0 is still sending frame N,
// so drawing time and SPI time overlap and the panel stays at 30 fps.
struct FrameJob {
    int buf;
};
uint16_t* g_frames[2] = {nullptr, nullptr};
QueueHandle_t g_jobs = nullptr;       // render -> present
QueueHandle_t g_freeBufs = nullptr;   // present -> render (indices of reusable buffers)

void presentTask(void*)
{
    const int W = g_display.width(), H = g_display.height();
    bool backlightOn = false;
    FrameJob job;
    while (true) {
        xQueueReceive(g_jobs, &job, portMAX_DELAY);
        for (int y = 0; y < H; y += Display::BAND_HEIGHT) {
            uint16_t* band = g_display.acquireBand();
            std::memcpy(band, g_frames[job.buf] + y * W, sizeof(uint16_t) * W * Display::BAND_HEIGHT);
            g_display.pushBand(y, Display::BAND_HEIGHT, band);
        }
        xQueueSend(g_freeBufs, &job.buf, portMAX_DELAY);   // fully copied into bands: reusable
        if (!backlightOn) {          // first frame is on its way: now show it
            g_display.waitIdle();
            g_display.setBacklight(true);
            backlightOn = true;
        }
    }
}

struct FrameStats {
    int frames = 0;
    int64_t renderUs = 0;      // CPU time spent simulating + drawing (core 1)
    int64_t worstFrameUs = 0;
    int64_t windowStart = 0;
};

void renderTask(void*)
{
    const TickType_t period = pdMS_TO_TICKS(1000 / TARGET_FPS);
    TickType_t lastWake = xTaskGetTickCount();
    int64_t lastUs = esp_timer_get_time();
    FrameStats st;
    st.windowStart = lastUs;
    float lamp = 0, lampHold = 0;
    float still = 0;   // seconds since the tank was last moved
    float shakeHeld = 0;    // seconds of continuous shaking
    float sinceShake = 0;   // seconds since the last shake (only a shake wakes the octopus)
    bool dark = false; // the light sensor says the room is dark
    const int W = g_display.width(), H = g_display.height();

    while (true) {
        int buf;
        xQueueReceive(g_freeBufs, &buf, portMAX_DELAY);   // waits only if present is 2 frames behind
        const int64_t frameStart = esp_timer_get_time();
        // Clamp dt so a stall (e.g. debugger, flash write) can't jump the scene.
        float dt = std::min((frameStart - lastUs) / 1e6f, 0.1f);
        lastUs = frameStart;

        // ---- night mode ----
        // The room light (light sensor) sets the day/night look. A real shake
        // (the one that wakes the octopus) switches the tank lamp on quickly and
        // overrides the dark; LAMP_HOLD_S later it fades out slowly. Tilting
        // never brightens the tank. In a lit room the room light wins anyway.
        Event ev;
        while (events::poll(ev)) {
            if (ev.type == EventType::Shake || ev.type == EventType::Moved) still = 0;   // pauses swimming
        }
        lampHold = std::max(0.0f, lampHold - dt);
        still = motion::shaking() ? 0.0f : still + dt;
        // Only a real, sustained shake wakes the octopus: a quick or hard tilt
        // can look like a shake for a moment, so the shaking must last a while.
        shakeHeld = motion::shaking() ? shakeHeld + dt : std::max(0.0f, shakeHeld - dt);
        sinceShake = shakeHeld > WAKE_SHAKE_S ? 0.0f : sinceShake + dt;
        if (shakeHeld > WAKE_SHAKE_S) lampHold = LAMP_HOLD_S;   // a waking shake lights the tank
        // Dark room straight from the light sensor's current reading (with a
        // little hysteresis), so day/night can never get stuck.
        const float dl = light_monitor::daylight();
        if (dl < 0.08f) dark = true;
        else if (dl > 0.25f) dark = false;
        lamp = lampHold > 0 ? std::min(1.0f, lamp + dt / 1.0f)     // on in ~1 s
                            : std::max(0.0f, lamp - dt / 15.0f);   // out over ~15 s
        g_tank.setDaylight(std::max(light_monitor::daylight(), lamp));

        // The screen is the glass of a sealed tank; real gravity (from the IMU, any
        // direction) decides where the water goes. Device frame is y-up, screen is
        // y-down; left/right is mirrored on purpose (tilting right sends the water left).
        const float accX = motion::dynamicAccelX(), accY = -motion::dynamicAccelY();
        g_tank.update(dt, -motion::gravityX(), -motion::gravityY(), -accX, accY);
        // The octopus floats in it; a shake pushes it the way it pushes the water.
        // When nobody has moved the tank for a moment, it swims on its own.
        // Sleep: in a dark room a minute after the last shake, or in any light
        // 30 minutes after it. Only a shake wakes it (tilting doesn't).
        // Once asleep it stays asleep until a shake: tilting the tank can swing
        // the light sensor toward the room light, which must not wake it.
        g_octopus.setAsleep(g_octopus.asleep() ? sinceShake > 0
                                               : (dark && sinceShake > SLEEP_DARK_S) || sinceShake > SLEEP_ANY_S);
        g_octopus.update(dt, g_tank, accX, -accY, motion::shakeLevel(), still > STILL_BEFORE_SWIM_S);
        // Dim the backlight at night (never fully off), following the scene's eased daylight.
        g_display.setBrightness(0.25f + 0.75f * g_tank.daylight());

        // ---- draw the upright tank, back to front ----
        gfx::Canvas c{g_frames[buf], W, 0, H};
        g_tank.draw(c);
        g_octopus.draw(c);
        // TEMPORARY (user asked; remove when told): live lux reading, top left.
        {
            char luxText[16], stateText[24];
            snprintf(luxText, sizeof luxText, "%.1f LUX", light_monitor::lux());
            snprintf(stateText, sizeof stateText, "%s %d %s", dark ? "NIGHT" : "DAY", static_cast<int>(sinceShake),
                     g_octopus.asleep() ? "SLEEP" : "AWAKE");
            c.fillRect(2, 2, 6 * 2 * static_cast<int>(std::max(strlen(luxText), strlen(stateText))) + 4, 36, gfx::rgb(0, 0, 0));
            c.text(4, 4, 2, gfx::rgb(255, 255, 255), luxText);
            c.text(4, 20, 2, gfx::rgb(255, 255, 255), stateText);
        }
        // Pixel-art look: every 2x2 block takes its top-left pixel.
        for (int r = 0; r < H; r += 2) {
            uint16_t* row = c.px + r * W;
            for (int x = 0; x < W; x += 2) row[x + 1] = row[x];
            std::copy(row, row + W, row + W);
        }

        const FrameJob job{buf};
        xQueueSend(g_jobs, &job, portMAX_DELAY);

        // ---- statistics ----
        const int64_t work = esp_timer_get_time() - frameStart;
        st.renderUs += work;
        st.worstFrameUs = std::max(st.worstFrameUs, work);
        st.frames++;
        const int64_t now = esp_timer_get_time();
        if (now - st.windowStart >= 5000000) {
            ESP_LOGI(TAG, "fps=%.1f draw=%.1fms worst=%.1fms up=%+.0fdeg heap_int=%u psram=%u stack_free=%u",
                     st.frames * 1e6f / (now - st.windowStart), st.renderUs / 1000.0f / st.frames,
                     st.worstFrameUs / 1000.0f, g_tank.upAngle() * 57.3f,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                     (unsigned)uxTaskGetStackHighWaterMark(nullptr));
            st = FrameStats{};
            st.windowStart = now;
        }

        // Fixed frame rate. If a frame overran, don't try to "catch up" with a burst.
        if (xTaskDelayUntil(&lastWake, period) == pdFALSE) lastWake = xTaskGetTickCount();
    }
}

}  // namespace

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "Virtual Aquarium starting (restart: water + night mode)");

    const uint32_t seed = esp_random();
    ESP_LOGI(TAG, "world seed: 0x%08" PRIx32 " (set a fixed seed to reproduce a run)", seed);
    g_rng = Rng(seed);

    ESP_ERROR_CHECK(g_display.init());
    // Two 150 KB tank frames: one in internal RAM, the second wherever it fits (PSRAM).
    const size_t frameBytes = size_t(g_display.width()) * g_display.height() * sizeof(uint16_t);
    for (auto& f : g_frames) {
        f = static_cast<uint16_t*>(heap_caps_malloc(frameBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        if (!f || heap_caps_get_free_size(MALLOC_CAP_INTERNAL) < 100 * 1024) {   // keep internal RAM for the system
            heap_caps_free(f);
            f = static_cast<uint16_t*>(heap_caps_malloc(frameBytes, MALLOC_CAP_SPIRAM));
        }
        ESP_ERROR_CHECK(f ? ESP_OK : ESP_ERR_NO_MEM);
    }
    g_jobs = xQueueCreate(2, sizeof(FrameJob));
    g_freeBufs = xQueueCreate(2, sizeof(int));
    for (int i = 0; i < 2; i++) xQueueSend(g_freeBufs, &i, 0);
    g_tank.init(seed ^ 0xA5A5A5A5u);
    g_octopus.init(GravityTank::W * 0.5f, GravityTank::H * 0.65f);   // starts in the water

    events::init();
    if (motion::start(&g_imu) != ESP_OK) {
        ESP_LOGW(TAG, "real IMU unavailable; falling back to FakeImu");
        if (motion::start(&g_fakeImu) != ESP_OK) ESP_LOGW(TAG, "motion unavailable; scene stays level");
    }
    // Calibrated to this tank's spot (2026-12-15): the room reads ~3.4 lux lit
    // and ~0.1 lux dark (the sensor sits low/shaded), far below the defaults.
    light_monitor::Config light;
    light.darkBelowLux = 3.0f;     // user: under 3 lux is night
    light.brightAboveLux = 3.1f;   // day again just above the night line
    light.nightLux = 2.95f;   // scene look: a clean switch at the 3 lux line,
    light.dayLux = 3.05f;     // full day above it, full night below (no half-dark in between)
    light.dwellS = 22.0f;     // above 3 lux for 22 s, then fade to day (it stays asleep)
    light.darkDwellS = 22.0f; // under 3 lux for 22 s, then fade to night
    light.fadeS = 8.0f;       // fade takes 8 s: full night (and asleep) by ~30 s
    if (light_monitor::start(light) != ESP_OK) ESP_LOGW(TAG, "light monitor unavailable; staying in daytime");

    // Core 1 runs the world and draws; core 0 sends frames to the panel and runs the water physics.
    xTaskCreatePinnedToCore(presentTask, "present", 4096, nullptr, 5, nullptr, 0);
    xTaskCreatePinnedToCore(waterTask, "water", 4096, nullptr, 3, nullptr, 0);   // below present/motion
    xTaskCreatePinnedToCore(renderTask, "render", 8192, nullptr, 5, nullptr, 1);
}
