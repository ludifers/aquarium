// Virtual Aquarium - ESP32-S3 desktop companion
// Stage 5: + synthesized sound effects (non-blocking audio task).
// Extra:   + IMU abstraction (FakeImu for now), tilt -> water slosh physics.
//
// Task layout (see docs/ARCHITECTURE.md):
//   render  (core 1, prio 5): fixed-rate loop -> update world -> draw upright tank frame
//   present (core 0, prio 5): finished frame -> bands -> DMA
//   water   (core 0, prio 3): particle water physics, in parallel with drawing
//   light   (core 0, prio 4): VEML7700 10 Hz -> filter -> daylight + dark/bright events
//   audio   (core 0, prio 6): sound queue -> synth -> I2S
//   motion  (core 0, prio 4): IMU 100 Hz -> tilt + shake/tap detection
//   (later) sensors / audio / imu tasks on core 0, talking via the event bus.
#include <cinttypes>
#include <cstdio>
#include <cstring>

#include "gravity_tank.hpp"
#include "audio.hpp"
#include "behavior.hpp"
#include "display.hpp"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "events.hpp"
#include "fish.hpp"
#include "light_monitor.hpp"
#include "lsm6ds3.hpp"
#include "motion.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rng.hpp"
#include "freertos/queue.h"

static const char* TAG = "app";

namespace {

constexpr int TARGET_FPS = 30;
// Compressed behaviour timings for testing (boredom in ~30 s instead of 5 min).
constexpr bool FAST_BEHAVIOR_TEST = false;
// Until the real IMU arrives: synthetic tilts/nudges. Shakes off so they don't
// constantly wake the fish (set true to exercise shake detection end-to-end).
constexpr bool FAKE_IMU_SHAKES = false;

Display g_display;
GravityTank g_tank;
Fish g_fish;
Behavior g_behavior(FAST_BEHAVIOR_TEST ? BehaviorConfig::fastTest() : BehaviorConfig{});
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
    float lamp = 0;
    const int W = g_display.width(), H = g_display.height();

    while (true) {
        int buf;
        xQueueReceive(g_freeBufs, &buf, portMAX_DELAY);   // waits only if present is 2 frames behind
        const int64_t frameStart = esp_timer_get_time();
        // Clamp dt so a stall (e.g. debugger, flash write) can't teleport the fish.
        float dt = std::min((frameStart - lastUs) / 1e6f, 0.1f);
        lastUs = frameStart;

        // ---- simulate ----
        Event ev;
        while (events::poll(ev)) {
            g_behavior.onEvent(ev, g_rng);
        }
        g_behavior.update(dt, g_rng);
        g_fish.setExpression(g_behavior.expression());
        if (FishAction a = g_behavior.takeAction(); a != FishAction::None) g_fish.doAction(a, g_rng);
        audio::play(g_behavior.takeSound());
        // Tank lamp: in a dark room, waking the octopus (a shake) switches the lamp
        // on quickly; once it dozes off again (1 min without a shake) the lamp fades
        // out slowly. In a lit room the room light wins anyway.
        {
            const auto s = g_behavior.state();
            const bool lampOn = g_behavior.dark() && (s == Behavior::State::Awake || s == Behavior::State::Waking);
            lamp = lampOn ? std::min(1.0f, lamp + dt / 1.0f)     // on in ~1 s
                          : std::max(0.0f, lamp - dt / 15.0f);   // out over ~15 s
            g_tank.setDaylight(std::max(light_monitor::daylight(), lamp));
        }

        // The screen is the glass of a sealed tank; real gravity (from the IMU, any
        // direction) decides where the water, bubbles and octopus go.
        // Device frame is y-up, screen is y-down, hence the sign flips.
        const float accX = motion::dynamicAccelX(), accY = -motion::dynamicAccelY();
        // Mirrored left/right on purpose: tilting right sends everything left, so
        // the tank "creates" gravity instead of just following it.
        g_tank.setObstacle(g_fish.position().x, g_fish.position().y, 22.0f);   // water flows around the octopus
        g_tank.update(dt, -motion::gravityX(), -motion::gravityY(), -accX, accY);
        audio::setDaylight(g_tank.daylight());
        // Dim the backlight at night (never fully off), following the scene's eased daylight.
        g_display.setBrightness(0.25f + 0.75f * g_tank.daylight());
        g_fish.setShake({-accX, accY}, motion::shakeLevel());   // mirrored like the water
        g_fish.update(dt, g_rng);
        if (g_fish.wantsBubble()) {
            Vec2 m = g_fish.mouth();
            g_tank.spawnBubble(m.x, m.y, 2.5f);
        }

        // ---- draw the upright tank, back to front ----
        gfx::Canvas c{g_frames[buf], W, 0, H};
        g_tank.draw(c);
        g_fish.draw(c);
        g_tank.drawBubbles(c);
        g_fish.drawEmotes(c);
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
    ESP_LOGI(TAG, "Virtual Aquarium starting (stage 6: real IMU)");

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
    g_fish.init(g_tank.bounds(), g_rng);
    g_fish.setTank(&g_tank);
    g_behavior.init(g_rng);

    events::init();
    if (audio::start() != ESP_OK) ESP_LOGW(TAG, "audio unavailable; continuing silently");
    if (motion::start(&g_imu) != ESP_OK) {
        ESP_LOGW(TAG, "real IMU unavailable; falling back to FakeImu");
        if (motion::start(&g_fakeImu) != ESP_OK) ESP_LOGW(TAG, "motion unavailable; scene stays level");
    }
    if (light_monitor::start() != ESP_OK) ESP_LOGW(TAG, "light monitor unavailable; staying in daytime");

    // Core 1 runs the world and draws; core 0 sends frames to the panel and runs the water physics.
    xTaskCreatePinnedToCore(presentTask, "present", 4096, nullptr, 5, nullptr, 0);
    xTaskCreatePinnedToCore(waterTask, "water", 4096, nullptr, 3, nullptr, 0);   // below present/motion/audio
    xTaskCreatePinnedToCore(renderTask, "render", 8192, nullptr, 5, nullptr, 1);
}
