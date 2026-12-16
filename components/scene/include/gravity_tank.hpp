#pragma once
// A sealed tank (the screen is the glass) full of real particle water that
// obeys the gravity measured by the IMU, in any direction.
//
// The water is ~360 particles simulated with Position Based Fluids (Macklin &
// Mueller 2013): each frame every particle falls with gravity, then a few
// solver iterations nudge particles apart until the water is (nearly)
// incompressible. Because it's real mass with momentum, everything emerges by
// itself: water pours straight down when gravity changes, a mass left in a
// corner hangs, falls and crashes, waves slosh, splashes fly and rejoin.
//
// Drawing: every particle splats a soft blob into a coarse field (one value
// per 4x4 px, smoothly interpolated); above a threshold is water. Nearby blobs merge,
// so the particles read as one continuous body of water. A thin band just
// inside the edge is the lit surface; fast impacts and flying spray churn up
// whitewater (per-particle foam that fades); light shimmers in shallow water.
//
// The octopus is a round obstacle the water flows around, and the tank can
// tell it how submerged it is and how the water around it is moving.
//
// Positions are screen pixels. "Up" means against gravity.
#include <array>
#include <atomic>
#include <cstdint>
#include "aquarium.hpp"   // Bounds
#include "gfx.hpp"
#include "rng.hpp"

class GravityTank {
public:
    static constexpr int W = 320, H = 240;

    void init(uint32_t seed);
    // The water physics. Runs on its own task (core 0) in parallel with
    // drawing; publishes a new water shape for draw() when each step is done.
    // gravity/accel in screen directions (+x right, +y down), in g.
    void simulate(float dt, float gravX, float gravY, float accelX, float accelY);
    // Everything else (render task): light, "up".
    void update(float dt, float gravX, float gravY, float accelX, float accelY);
    void draw(gfx::Canvas& c);          // air + water

    Bounds bounds() const { return {30.0f, 30.0f, W - 30.0f, H - 30.0f}; }

    // The octopus: a circle the water must flow around.
    void setObstacle(float x, float y, float r) { obX_ = x; obY_ = y; obR_ = r; }
    // Distance (px) below the water surface along "up" at a point; < 0 = in air.
    float waterDepth(float x, float y) const;
    // Fraction 0..1 of a ring of radius r around (x, y) that is in water.
    float submerged(float x, float y, float r) const;
    // Average velocity (px/s) of the water within r of (x, y); false if none.
    bool flowAt(float x, float y, float r, float& vx, float& vy) const;

    float upX() const { return upX_; }   // unit vector against gravity
    float upY() const { return upY_; }
    float upAngle() const;               // rotation that turns screen-up into up
    void debugStats(char* out, int len) const;

    void setDaylight(float target) { daylightTarget_ = target; }
    // How hard the tank is being shaken (0 = not): throws the water every way.
    void setAgitation(float a) { agitation_ = a; }
    float daylight() const { return daylight_; }

private:
    static constexpr int MAXP = 480;
    // Neighbours kept per particle. Must comfortably exceed the real count even
    // when compressed: a truncated list drops the same side every time, which
    // biases the forces (the water drifts sideways and collapses).
    static constexpr int MAXN = 48;
    static constexpr int FW = W / 4, FH = H / 4;  // field resolution (4x4 px cells)

    void stepFluid(float dt, float gx, float gy);
    void findNeighbours();
    void buildField(uint16_t* out, uint8_t* foamOut);
    bool wet(float x, float y) const;
    void applyPalette();

    // particles
    int n_ = 0;
    float agitation_ = 0;   // set by the water task itself
    float flipTimer_ = 0, flipAngle_ = 0, flipMix_ = 0;
    int lastFlip_ = 0;      // last direction picked (0 down, 1/3 sides, 2 up)   // haywire gravity while shaken
    Rng splashRng_{0x5eed1234u};
    float x_[MAXP], y_[MAXP], vx_[MAXP], vy_[MAXP], px_[MAXP], py_[MAXP], lam_[MAXP];
    float foam_[MAXP] = {};   // 0..1 whitewater: raised by impacts and spray, fades
    uint16_t nb_[MAXP][MAXN];
    uint8_t nbCount_[MAXP];   // pairs stored under particle i (each pair once)
    uint8_t nbTotal_[MAXP];   // all neighbours of i (for spray detection)
    float rho0_ = 1;
    // spatial grid (cell = interaction radius)
    static constexpr int GCW = 13, GCH = 10;
    uint16_t cellStart_[GCW * GCH + 1];
    uint16_t sorted_[MAXP];
    // field for drawing / wet tests: double buffered (sim writes one, draw reads the other)
    uint16_t fields_[2][FW * FH];
    uint8_t foamFields_[2][FW * FH];   // whitewater, same cells and buffering
    std::atomic<int> front_{0};
    const uint16_t* field() const { return fields_[front_.load(std::memory_order_acquire)]; }

    const uint8_t* foamField() const { return foamFields_[front_.load(std::memory_order_acquire)]; }

    float upX_ = 0, upY_ = -1;
    float time_ = 0;   // for the light shimmer
    struct Star { float x, y, phase, bright; };
    std::array<Star, 60> stars_{};
    std::atomic<float> obX_{-1000}, obY_{-1000}, obR_{0};

    Rng rng_;

    float daylight_ = 1, daylightTarget_ = 1, appliedDaylight_ = -1;
    std::array<gfx::Color, 64> waterLut_{};   // shallow .. deep (along gravity)
    gfx::Color air_{}, surface_{}, foamCol_{}, caustic_{};
};
