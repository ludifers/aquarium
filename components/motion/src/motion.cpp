#include "motion.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include "esp_log.h"
#include "esp_timer.h"
#include "events.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "motion";

namespace motion {
namespace {

constexpr int PERIOD_MS = 10;
constexpr float DT = PERIOD_MS / 1000.0f;
constexpr float MAX_TILT = 0.79f;            // clamp to +-45 degrees (tiltRad only)
constexpr float DEG2RAD = 0.0174532925f;

// Gravity estimate: a complementary filter. The gyro rotates the estimate
// instantly as the board turns (so a tilt is never mistaken for movement),
// and the accelerometer slowly corrects gyro drift (time constant ~0.5 s).
constexpr float GRAVITY_CORRECTION = 0.02f;

// Shake detection works on linear acceleration only (accel minus gravity):
// tilting, however fast, leaves it near zero; a real shake is a sustained,
// strong back-and-forth.
constexpr float SHAKE_ON = 0.9f;             // smoothed |linear accel| in g
constexpr float SHAKE_HOLD_S = 0.3f;         // must last this long
// One shake = one event: after firing, the board must calm down (below
// SHAKE_OFF for SHAKE_REARM_S) before another shake can count.
constexpr float SHAKE_OFF = 0.25f;
constexpr float SHAKE_REARM_S = 0.5f;
// Any movement (tilting, turning, picking it up): rotation faster than
// MOVE_DPS or linear acceleration above MOVE_G, held for MOVE_HOLD_S so
// desk vibrations and sensor noise don't count.
constexpr float MOVE_DPS = 25.0f;
constexpr float MOVE_G = 0.15f;
constexpr float MOVE_HOLD_S = 0.12f;
constexpr int64_t MOVE_COOLDOWN_US = 1000000;

Imu* s_imu = nullptr;
std::atomic<float> s_tilt{0.0f};
std::atomic<float> s_intensity{0.0f};
std::atomic<float> s_level{0.0f};
std::atomic<float> s_dynX{0.0f}, s_dynY{0.0f};
std::atomic<float> s_gravX{0.0f}, s_gravY{-1.0f};
std::atomic<bool> s_shaking{false};
std::atomic<bool> s_available{false};

// One gravity estimate: gyro prediction (with a chosen sign convention) plus
// slow accelerometer correction.
struct GravityFilter {
    float x = 0, y = -1, z = 0;
    float err = 0;   // running mismatch vs the accelerometer while rotating
    void step(const ImuSample& s, float sign)
    {
        const float wx = sign * s.gx * DEG2RAD, wy = sign * s.gy * DEG2RAD, wz = sign * s.gz * DEG2RAD;
        const float cx = wy * z - wz * y, cy = wz * x - wx * z, cz = wx * y - wy * x;
        x -= cx * DT; y -= cy * DT; z -= cz * DT;
        x += GRAVITY_CORRECTION * (s.ax - x);
        y += GRAVITY_CORRECTION * (s.ay - y);
        z += GRAVITY_CORRECTION * (s.az - z);
    }
};

void task(void*)
{
    // The gyro's sign convention (chip axes vs our mapped frame) is learned at
    // run time: both conventions are tracked, and whichever agrees better with
    // the accelerometer during rotations wins. A wrong sign would make every
    // tilt look like violent movement (and wake the octopus).
    GravityFilter fp, fm;                // +gyro and -gyro conventions
    bool useMinus = false;
    float gx = 0, gy = -1, gz = 0;       // chosen gravity estimate (device frame, g)
    float energy = 0, above = 0, peak = 0;
    bool armed = true;
    float calm = 0;
    TickType_t wake = xTaskGetTickCount();
    int logCounter = 0;
    bool first = true;
    float rot = 0, moveHeld = 0;
    int64_t lastMove = 0;

    while (true) {
        ImuSample s;
        if (s_imu->read(s)) {
            s_available = true;
            if (first) {   // start at the real orientation, not a guess (avoids a fake shake at boot)
                fp.x = fm.x = s.ax; fp.y = fm.y = s.ay; fp.z = fm.z = s.az;
                first = false;
            }
            // Predict with the gyro (a world-fixed vector seen from the body turns
            // by -omega), correct slowly toward the accelerometer.
            fp.step(s, +1.0f);
            fm.step(s, -1.0f);
            const float rate = std::sqrt(s.gx * s.gx + s.gy * s.gy + s.gz * s.gz);
            if (rate > 40.0f) {   // only rotations tell the conventions apart
                auto mis = [&](const GravityFilter& f) {
                    const float a = s.ax - f.x, b = s.ay - f.y, c = s.az - f.z;
                    return std::sqrt(a * a + b * b + c * c);
                };
                fp.err += 0.01f * (mis(fp) - fp.err);
                fm.err += 0.01f * (mis(fm) - fm.err);
                const bool minus = fm.err < fp.err * 0.7f ? true : fp.err < fm.err * 0.7f ? false : useMinus;
                if (minus != useMinus) {
                    useMinus = minus;
                    ESP_LOGI(TAG, "gyro sign convention: %s (mismatch %.2f vs %.2f g)", minus ? "inverted" : "normal",
                             fp.err, fm.err);
                }
            }
            const GravityFilter& g = useMinus ? fm : fp;
            gx = g.x; gy = g.y; gz = g.z;

            s_tilt = std::clamp(std::atan2(gx, -gy), -MAX_TILT, MAX_TILT);
            s_gravX = gx; s_gravY = gy;

            // Linear acceleration = what's left after removing gravity.
            const float dx = s.ax - gx, dy = s.ay - gy, dz = s.az - gz;
            s_dynX = dx; s_dynY = dy;
            energy += 0.08f * (std::sqrt(dx * dx + dy * dy + dz * dz) - energy);   // ~120 ms smoothing
            s_intensity = energy;
            peak = std::max(peak, energy);

            // Movement (wakes the octopus, counts as activity).
            rot += 0.2f * (rate - rot);
            moveHeld = (rot > MOVE_DPS || energy > MOVE_G) ? moveHeld + DT : 0.0f;
            const int64_t nowUs = esp_timer_get_time();
            if (moveHeld >= MOVE_HOLD_S && nowUs - lastMove > MOVE_COOLDOWN_US) {
                lastMove = nowUs;
                events::post({EventType::Moved, rot});
            }

            above = energy > SHAKE_ON ? above + DT : 0.0f;
            const bool shaking = above >= SHAKE_HOLD_S;
            s_shaking = shaking;
            s_level = shaking ? energy : 0.0f;
            calm = energy < SHAKE_OFF ? calm + DT : 0.0f;
            if (!armed && calm >= SHAKE_REARM_S) armed = true;
            if (armed && shaking) {
                armed = false;
                ESP_LOGI(TAG, "SHAKE (intensity %.2f)", energy);
                events::post({EventType::Shake, energy});
            }

            if (++logCounter % 500 == 0) {
                ESP_LOGI(TAG, "tilt=%+.1f deg linear accel now=%.2f peak(5s)=%.2f g (shake threshold %.2f for %.2fs)",
                         s_tilt.load() * 57.2958f, energy, peak, SHAKE_ON, SHAKE_HOLD_S);
                peak = 0;
            }
        } else {
            s_available = false;
        }
        xTaskDelayUntil(&wake, pdMS_TO_TICKS(PERIOD_MS));
    }
}
}  // namespace

esp_err_t start(Imu* imu)
{
    if (!imu) return ESP_ERR_INVALID_ARG;
    esp_err_t err = imu->init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "%s init failed (%s); running without motion", imu->name(), esp_err_to_name(err));
        return err;
    }
    s_imu = imu;
    BaseType_t ok = xTaskCreatePinnedToCore(task, "motion", 4096, nullptr, 4, nullptr, 0);
    if (ok != pdPASS) return ESP_ERR_NO_MEM;
    ESP_LOGI(TAG, "motion processing started with %s", imu->name());
    return ESP_OK;
}

float tiltRad() { return s_tilt.load(); }
bool available() { return s_available.load(); }
float shakeIntensity() { return s_intensity.load(); }
bool shaking() { return s_shaking.load(); }
float shakeLevel() { return s_level.load(); }
float dynamicAccelX() { return s_dynX.load(); }
float dynamicAccelY() { return s_dynY.load(); }
float gravityX() { return s_gravX.load(); }
float gravityY() { return s_gravY.load(); }

}  // namespace motion
