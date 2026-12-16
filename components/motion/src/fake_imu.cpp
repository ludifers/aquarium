#include "imu.hpp"

#include <cmath>
#include "esp_log.h"
#include "esp_random.h"

static const char* TAG = "fake_imu";

namespace {
constexpr float DT = 0.01f;   // called at 100 Hz
constexpr float DEG = 3.14159265f / 180.0f;

inline float smoothstep(float t) { return t * t * (3 - 2 * t); }
}  // namespace

esp_err_t FakeImu::init()
{
    seed_ = esp_random() | 1u;
    segLen_ = 3.0f;
    kind_ = 1;
    ESP_LOGI(TAG, "synthetic IMU active (shakes %s)", shakes_ ? "on" : "off");
    return ESP_OK;
}

void FakeImu::nextSegment()
{
    auto rnd = [&] { seed_ ^= seed_ << 13; seed_ ^= seed_ >> 17; seed_ ^= seed_ << 5; return (seed_ >> 8) / 16777216.0f; };
    rollFrom_ = roll_;
    segT_ = 0;
    const float r = rnd();

    if (shakes_ && r < 0.08f) {                 // vigorous shake
        kind_ = 3; segLen_ = 1.2f; rollTo_ = roll_;
    } else if (r < 0.30f) {                     // quick nudge: small fast tilt and back -> sloshing
        kind_ = 2; segLen_ = 0.5f; rollTo_ = roll_ + (rnd() < 0.5f ? -1 : 1) * (8 + 8 * rnd());
    } else if (r < 0.65f || std::fabs(roll_) > 1.0f) {
        // Tilt to a new angle, or level out again (so it doesn't stay tilted forever).
        kind_ = 0;
        segLen_ = 0.8f + 1.5f * rnd();
        rollTo_ = (std::fabs(roll_) > 1.0f && rnd() < 0.6f) ? 0.0f : (rnd() < 0.5f ? -1 : 1) * (12 + 23 * rnd());
    } else {                                    // hold still
        kind_ = 1; segLen_ = 2.0f + 4.0f * rnd(); rollTo_ = roll_;
    }
}

bool FakeImu::read(ImuSample& out)
{
    t_ += DT;
    segT_ += DT;
    if (segT_ >= segLen_) nextSegment();

    const float k = segT_ / segLen_;
    float shake = 0;
    switch (kind_) {
        case 0: roll_ = rollFrom_ + (rollTo_ - rollFrom_) * smoothstep(k); break;
        case 1: break;
        case 2: roll_ = rollFrom_ + (rollTo_ - rollFrom_) * std::sin(k * 3.14159265f); break;  // out and back
        case 3: shake = 1.6f * std::sin(t_ * 2 * 3.14159265f * 7.0f); break;                   // 7 Hz, +-1.6 g
    }

    // Gravity in the device frame for a roll about the viewing axis, plus noise.
    auto noise = [&] { seed_ ^= seed_ << 13; seed_ ^= seed_ >> 17; seed_ ^= seed_ << 5; return ((seed_ >> 8) / 16777216.0f - 0.5f) * 0.02f; };
    out.ax = std::sin(roll_ * DEG) + shake + noise();
    out.ay = -std::cos(roll_ * DEG) + noise();
    out.az = 0.0f + noise();
    out.gx = out.gy = 0;
    out.gz = 0;
    return true;
}
