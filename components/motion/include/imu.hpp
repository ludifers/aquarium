#pragma once
// IMU abstraction. The motion pipeline only sees this interface, so the fake
// generator used during development and the real chip (stage 6) are
// interchangeable without touching gesture detection or the scene.
#include "esp_err.h"

struct ImuSample {
    float ax, ay, az;   // acceleration in g (device frame: x = screen right, y = screen up, z = out of screen)
    float gx, gy, gz;   // angular rate in deg/s
};

class Imu {
public:
    virtual ~Imu() = default;
    virtual esp_err_t init() = 0;
    virtual bool read(ImuSample& out) = 0;
    virtual const char* name() const = 0;
};

// Synthetic IMU: scripted tilts, nudges and (optionally) shakes with sensor
// noise, so the full motion pipeline can be developed before hardware arrives.
class FakeImu : public Imu {
public:
    explicit FakeImu(bool generateShakes = false) : shakes_(generateShakes) {}
    esp_err_t init() override;
    bool read(ImuSample& out) override;
    const char* name() const override { return "FakeImu"; }

private:
    void nextSegment();

    bool shakes_;
    float t_ = 0;
    float segT_ = 0, segLen_ = 0;
    float rollFrom_ = 0, rollTo_ = 0;   // degrees
    int kind_ = 0;                      // 0 move, 1 hold, 2 nudge, 3 shake
    float roll_ = 0;
    unsigned seed_ = 12345;
};
