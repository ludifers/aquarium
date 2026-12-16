#pragma once
// The aquarium environment: water, surface shimmer, sand, rocks, plants,
// bubbles and drifting particles. Everything is procedural (no bitmaps).
//
// update() advances simulation once per frame and precomputes anything that
// would otherwise be recalculated per band (plant segment positions, surface
// wave), so the draw*() calls - executed once per band - stay cheap.
#include <array>
#include "gfx.hpp"
#include "rng.hpp"

struct Bounds {
    float left, top, right, bottom;
};

class Aquarium {
public:
    static constexpr int W = 320;
    static constexpr int H = 240;
    static constexpr int SAND_Y = 204;      // average sand surface
    static constexpr int WATER_LEVEL = 30;  // resting water surface (air above)

    void init(uint32_t seed);
    void update(float dt);

    // Area the fish may swim in.
    Bounds swimBounds() const { return {28.0f, WATER_LEVEL + 30.0f, W - 28.0f, SAND_Y - 22.0f}; }

    // Device tilt (radians, + = right side lowered). Drives the water surface
    // slope + slosh, bubble drift, plant lean and particle drift.
    void setTilt(float rad) { tiltTarget_ = rad; }
    // Water surface height at screen column x (for keeping the fish submerged).
    float surfaceAt(float x) const;

    // Draw layers (back to front). Call each once per band.
    void drawBackground(gfx::Canvas& c);   // water, rays, sand, rocks
    void drawBackPlants(gfx::Canvas& c);
    void drawFrontPlants(gfx::Canvas& c);
    void drawBubbles(gfx::Canvas& c);      // bubbles + particles (in front of fish)

    // Spawn a bubble at a position (used later by the fish).
    void spawnBubble(float x, float y, float r);

    // Day/night: target 0 (night) .. 1 (day). The scene eases towards it over
    // several seconds so sensor changes never cause a visible jump.
    void setDaylight(float target) { daylightTarget_ = target; }
    float daylight() const { return daylight_; }

private:
    static constexpr int MAX_SEGS = 22;
    struct Plant {
        float x, height, thickness, phase, speed, amp;
        int segs;
        bool front;
        gfx::Color dayDark, dayLight;   // base palette
        gfx::Color dark, light;         // current (day/night blended)
        float sx[MAX_SEGS], sy[MAX_SEGS], sr[MAX_SEGS];   // precomputed each frame
    };
    struct Bubble {
        float x, baseX, y, r, vy, phase;
        bool active;
    };
    struct Particle {
        float x, y, vx, vy;
        uint8_t alpha;
    };
    struct Rock {
        float x, y, rx, ry;
        gfx::Color dayBase, dayTop;
        gfx::Color base, top;
    };

    void drawPlant(gfx::Canvas& c, const Plant& p);
    void applyPalette();   // recompute blended colors for the current daylight
    void updateWater(float dt);
    void ripple(float x, float amount);

    // ---- water surface simulation ----
    // Two layers: (1) the overall slope is an underdamped spring chasing the
    // gravity-level target -> realistic slosh after a tilt; (2) a 1D wave
    // equation over NCOL columns adds travelling ripples that reflect off the
    // tank walls (excited by slosh, bubble pops and random drips).
    static constexpr int NCOL = 41;                 // one column every 8 px
    float tilt_ = 0, tiltTarget_ = 0, plantTilt_ = 0;
    float slope_ = 0, slopeVel_ = 0;
    std::array<float, NCOL> h_{}, hv_{};
    std::array<int16_t, W> surfY_{};
    int surfMin_ = WATER_LEVEL, surfMax_ = WATER_LEVEL;
    std::array<gfx::Color, 100> air_{};

    float daylight_ = 1.0f, daylightTarget_ = 1.0f, appliedDaylight_ = -1.0f;
    gfx::Color surface_c_{}, sandLight_{}, sandDark_{}, sandShadow_{}, particle_{};

    Rng rng_;
    float t_ = 0;
    float bubbleTimer_ = 0;

    std::array<gfx::Color, H> water_{};     // per-row water gradient
    std::array<int16_t, W> sandTop_{};      // sand surface height per column
    std::array<Plant, 7> plants_{};
    std::array<Bubble, 16> bubbles_{};
    std::array<Particle, 24> particles_{};
    std::array<Rock, 4> rocks_{};
};
