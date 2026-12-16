#include "audio.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include "board_config.hpp"
#include "driver/i2s_std.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char* TAG = "audio";

namespace audio {
namespace {

constexpr int RATE = 16000;
constexpr int CHUNK = 256;                 // frames per I2S write (16 ms)
constexpr float MASTER_VOLUME = 0.55f;     // headroom: the amp runs from 3.3 V
constexpr float TWO_PI = 6.2831853f;

enum Wave : uint8_t { SINE, TRI, SOFTSQ };

struct Note {
    float f0, f1;     // start / end frequency (Hz); f0 == 0 is a rest
    uint16_t ms;
    Wave wave;
    float vol;
};

struct SoundDef {
    const Note* notes;
    uint8_t count;
    uint16_t cooldownMs;
    bool important;   // bypasses the global gap
};

// ---- sound designs ----
constexpr Note CHIRP[]    = {{1200, 1650, 60, SINE, 0.8f}, {0, 0, 30, SINE, 0}, {1500, 2050, 80, SINE, 0.8f}};
constexpr Note BLOOP[]    = {{520, 240, 130, SINE, 0.7f}};
constexpr Note YAWN[]     = {{480, 680, 320, TRI, 0.7f}, {680, 300, 750, TRI, 0.6f}};
constexpr Note SNORE[]    = {{110, 145, 600, TRI, 0.45f}, {0, 0, 220, SINE, 0}, {145, 95, 700, TRI, 0.35f}};
constexpr Note SURPRISE[] = {{380, 1400, 120, SINE, 0.9f}, {1400, 1250, 90, SINE, 0.8f}};
constexpr Note GIGGLE[]   = {{1300, 1350, 50, SINE, 0.7f}, {0, 0, 20, SINE, 0}, {1700, 1750, 50, SINE, 0.7f},
                             {0, 0, 20, SINE, 0},          {1300, 1350, 50, SINE, 0.7f}, {1900, 2100, 90, SINE, 0.7f}};
constexpr Note CURIOUS[]  = {{700, 700, 110, SOFTSQ, 0.55f}, {0, 0, 40, SINE, 0}, {780, 1250, 190, SOFTSQ, 0.55f}};
constexpr Note SIGH[]     = {{620, 340, 650, TRI, 0.6f}};
constexpr Note WAKEUP[]   = {{660, 660, 90, SINE, 0.7f}, {830, 830, 90, SINE, 0.7f}, {990, 990, 90, SINE, 0.7f},
                             {1320, 1360, 160, SINE, 0.7f}};
constexpr Note SLEEP[]    = {{990, 990, 170, TRI, 0.55f}, {830, 830, 170, TRI, 0.5f}, {660, 660, 170, TRI, 0.45f},
                             {495, 480, 380, TRI, 0.4f}};
constexpr Note GRUMBLE[]  = {{230, 180, 240, TRI, 0.6f}, {200, 150, 320, TRI, 0.55f}};

#define DEF(arr, cd, imp) {arr, static_cast<uint8_t>(sizeof(arr) / sizeof(arr[0])), cd, imp}
constexpr SoundDef DEFS[static_cast<int>(Sound::Count)] = {
    {nullptr, 0, 0, false},       // None
    DEF(CHIRP, 8000, false),
    DEF(BLOOP, 6000, false),
    DEF(YAWN, 10000, false),
    DEF(SNORE, 8000, false),
    DEF(SURPRISE, 1000, true),
    DEF(GIGGLE, 4000, true),
    DEF(CURIOUS, 6000, false),
    DEF(SIGH, 15000, false),
    DEF(WAKEUP, 3000, true),
    DEF(SLEEP, 5000, true),
    DEF(GRUMBLE, 3000, false),
};
#undef DEF

constexpr int64_t GLOBAL_GAP_US = 600 * 1000;

i2s_chan_handle_t s_tx = nullptr;
QueueHandle_t s_queue = nullptr;
std::atomic<float> s_volume{MASTER_VOLUME};
int64_t s_lastPlay[static_cast<int>(Sound::Count)] = {};
int64_t s_lastAny = 0;

inline float osc(Wave w, float phase)
{
    switch (w) {
        case SINE:   return std::sin(phase);
        case TRI:    return 2.0f / 3.14159265f * std::asin(std::sin(phase));
        case SOFTSQ: return 0.8f * std::sin(phase) + 0.2f * std::sin(3 * phase);   // a bit "buzzier"
    }
    return 0;
}

void render(const SoundDef& def, float pitch)
{
    static int16_t buf[CHUNK * 2];
    const float vol = s_volume.load();
    float phase = 0;
    size_t written;

    for (int n = 0; n < def.count; ++n) {
        const Note& note = def.notes[n];
        const int total = RATE * note.ms / 1000;
        const int attack = RATE * 6 / 1000;                       // 6 ms: avoids clicks
        const int release = std::max(1, total / 4);               // plucky decay at the end
        for (int done = 0; done < total;) {
            const int frames = std::min(CHUNK, total - done);
            for (int i = 0; i < frames; ++i) {
                const int k = done + i;
                int16_t v = 0;
                if (note.f0 > 0) {
                    const float t = k / float(total);
                    // Exponential sweep sounds more natural than linear for pitch.
                    const float f = note.f0 * std::pow(note.f1 / note.f0, t) * pitch;
                    phase += TWO_PI * f / RATE;
                    if (phase > TWO_PI) phase -= TWO_PI;
                    float env = 1.0f;
                    if (k < attack) env = k / float(attack);
                    else if (k > total - release) env = (total - k) / float(release);
                    v = static_cast<int16_t>(osc(note.wave, phase) * env * note.vol * vol * 32767.0f);
                }
                buf[2 * i] = buf[2 * i + 1] = v;
            }
            i2s_channel_write(s_tx, buf, frames * 4, &written, portMAX_DELAY);
            done += frames;
        }
    }
    // Trailing silence flushes the DMA buffers so the amp doesn't hold the last sample.
    for (auto& s : buf) s = 0;
    i2s_channel_write(s_tx, buf, sizeof buf, &written, portMAX_DELAY);
}

void task(void*)
{
    Sound s;
    while (true) {
        if (xQueueReceive(s_queue, &s, portMAX_DELAY) != pdTRUE) continue;
        const SoundDef& def = DEFS[static_cast<int>(s)];
        if (!def.count) continue;
        // +-6% random pitch so repeated sounds feel alive.
        const float pitch = 0.94f + (esp_random() % 1200) / 10000.0f;
        render(def, pitch);
    }
}

}  // namespace

const char* toString(Sound s)
{
    static const char* names[] = {"NONE", "CHIRP", "BLOOP", "YAWN", "SNORE", "SURPRISE", "GIGGLE",
                                  "CURIOUS", "SIGH", "WAKEUP", "SLEEPTUNE", "GRUMBLE"};
    return names[static_cast<int>(s)];
}

esp_err_t start()
{
    i2s_chan_config_t ch = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    ch.auto_clear = true;   // send silence when we have nothing to play
    ESP_RETURN_ON_ERROR(i2s_new_channel(&ch, &s_tx, nullptr), TAG, "channel");

    i2s_std_config_t cfg = {};
    cfg.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(RATE);
    cfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
    cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
    cfg.gpio_cfg.bclk = board::AMP_BCLK;
    cfg.gpio_cfg.ws = board::AMP_LRC;
    cfg.gpio_cfg.dout = board::AMP_DIN;
    cfg.gpio_cfg.din = I2S_GPIO_UNUSED;
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_tx, &cfg), TAG, "std mode");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(s_tx), TAG, "enable");

    s_queue = xQueueCreate(4, sizeof(Sound));
    ESP_RETURN_ON_FALSE(s_queue, ESP_ERR_NO_MEM, TAG, "queue");
    // Priority above the light task: a late audio buffer is audible, a late sensor read is not.
    BaseType_t ok = xTaskCreatePinnedToCore(task, "audio", 4096, nullptr, 6, nullptr, 0);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "task");
    ESP_LOGI(TAG, "MAX98357A ready (%d Hz)", RATE);
    return ESP_OK;
}

bool play(Sound s)
{
    if (!s_queue || s == Sound::None) return false;
    const int idx = static_cast<int>(s);
    const SoundDef& def = DEFS[idx];
    const int64_t now = esp_timer_get_time();

    if (s_lastPlay[idx] && now - s_lastPlay[idx] < def.cooldownMs * 1000LL) return false;
    if (!def.important && now - s_lastAny < GLOBAL_GAP_US) return false;
    if (xQueueSend(s_queue, &s, 0) != pdTRUE) return false;

    s_lastPlay[idx] = now;
    s_lastAny = now;
    ESP_LOGI(TAG, "play %s", toString(s));
    return true;
}

void setDaylight(float d)
{
    d = d < 0 ? 0 : (d > 1 ? 1 : d);
    s_volume = MASTER_VOLUME * (0.35f + 0.65f * d);
}

}  // namespace audio
