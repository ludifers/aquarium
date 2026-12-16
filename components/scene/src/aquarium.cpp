#include "aquarium.hpp"

#include <cmath>

using namespace gfx;

namespace {
constexpr Color WATER_TOP    = rgb(64, 170, 210);
constexpr Color WATER_BOTTOM = rgb(10, 52, 104);
constexpr Color SURFACE      = rgb(150, 220, 240);
constexpr Color SAND_LIGHT   = rgb(232, 204, 150);
constexpr Color SAND_DARK    = rgb(196, 162, 108);
constexpr Color SAND_SHADOW  = rgb(160, 128, 84);
constexpr Color BUBBLE       = rgb(200, 240, 255);
constexpr Color WHITE        = rgb(255, 255, 255);
constexpr Color PARTICLE     = rgb(220, 240, 230);
constexpr float BUBBLER_X    = 292.0f;

// Night palette: deep moonlit blue, desaturated sand, glowing plankton.
constexpr Color NIGHT_TOP     = rgb(18, 40, 78);
constexpr Color NIGHT_BOTTOM  = rgb(4, 10, 30);
constexpr Color NIGHT_SURFACE = rgb(60, 90, 140);
constexpr Color NIGHT_TINT    = rgb(20, 30, 60);    // what day colors fade toward
constexpr Color GLOW          = rgb(120, 255, 220); // bioluminescent particles
constexpr float NIGHT_DARKEN  = 0.72f;             // how far day colors move toward NIGHT_TINT
constexpr float DAYLIGHT_RATE = 0.35f;             // easing rate (1/s): ~6 s full transition

constexpr Color AIR_TOP      = rgb(200, 228, 240);
constexpr Color AIR_BOTTOM   = rgb(160, 205, 225);
constexpr Color NIGHT_AIR    = rgb(14, 20, 40);

// Water physics tuning
constexpr float SLOSH_K      = 14.0f;   // spring stiffness (natural freq ~0.6 Hz)
constexpr float SLOSH_C      = 1.1f;    // damping (zeta ~0.15: a few visible sloshes)
constexpr float SLOPE_GAIN   = 0.45f;   // visual slope per tan(tilt), keeps the tank from emptying
constexpr float MAX_SLOPE    = 0.32f;
constexpr float WAVE_K       = 60.0f;   // neighbour coupling (wave speed)
constexpr float WAVE_DAMP    = 1.6f;
constexpr float WAVE_RESTORE = 2.0f;    // pulls ripples back to flat
constexpr int   WAVE_SUBSTEPS = 4;      // keeps the explicit integrator stable
}  // namespace

void Aquarium::init(uint32_t seed)
{
    rng_ = Rng(seed);

    for (int x = 0; x < W; ++x) {
        sandTop_[x] = (int16_t)std::lround(SAND_Y + 4.0f * std::sin(x * 0.031f) + 2.0f * std::sin(x * 0.11f + 1.3f));
    }

    // Rocks sit on the sand.
    const float rockX[] = {58, 84, 236, 300};
    for (size_t i = 0; i < rocks_.size(); ++i) {
        Rock& r = rocks_[i];
        r.x = rockX[i] + rng_.range(-6.0f, 6.0f);
        r.rx = rng_.range(12.0f, 22.0f);
        r.ry = r.rx * rng_.range(0.55f, 0.75f);
        r.y = sandTop_[(int)r.x] + r.ry * 0.35f;
        uint8_t g = (uint8_t)rng_.range(90, 130);
        r.dayBase = rgb(g, g - 6, g - 14);
        r.dayTop = rgb(g + 40, g + 36, g + 30);
    }

    // Plants: some behind the fish, some in front for depth.
    const float plantX[] = {22, 44, 110, 150, 205, 262, 310};
    for (size_t i = 0; i < plants_.size(); ++i) {
        Plant& p = plants_[i];
        p.x = plantX[i] + rng_.range(-5.0f, 5.0f);
        p.front = (i == 1 || i == 5);
        p.height = p.front ? rng_.range(60.0f, 85.0f) : rng_.range(80.0f, 140.0f);
        p.segs = std::min(MAX_SEGS, (int)(p.height / 6.5f));
        p.thickness = p.front ? rng_.range(4.5f, 6.0f) : rng_.range(3.5f, 5.0f);
        p.phase = rng_.range(0.0f, 6.28f);
        p.speed = rng_.range(0.7f, 1.3f);
        p.amp = rng_.range(8.0f, 16.0f);
        if (p.front) { p.dayDark = rgb(20, 110, 50);  p.dayLight = rgb(60, 170, 80); }
        else         { p.dayDark = rgb(20, 80, 60);   p.dayLight = rgb(40, 130, 90); }
    }

    for (auto& pt : particles_) {
        pt.x = rng_.range(0.0f, (float)W);
        pt.y = rng_.range(10.0f, (float)SAND_Y);
        pt.vx = rng_.range(-3.0f, 3.0f);
        pt.vy = rng_.range(-2.0f, 1.0f);
        pt.alpha = (uint8_t)rng_.range(40, 120);
    }

    for (auto& b : bubbles_) b.active = false;
    for (int x = 0; x < W; ++x) surfY_[x] = WATER_LEVEL;
    applyPalette();
}

void Aquarium::applyPalette()
{
    const float d = daylight_;
    const float night = (1.0f - d) * NIGHT_DARKEN;
    auto dim = [&](Color c) { return lerp(c, NIGHT_TINT, night); };

    const Color top = lerp(NIGHT_TOP, WATER_TOP, d), bottom = lerp(NIGHT_BOTTOM, WATER_BOTTOM, d);
    for (int y = 0; y < H; ++y) {
        float t = std::pow(y / float(H - 1), 1.3f);   // darker faster towards the bottom
        water_[y] = lerp(top, bottom, t);
    }
    surface_c_  = lerp(NIGHT_SURFACE, SURFACE, d);
    for (int y = 0; y < (int)air_.size(); ++y)
        air_[y] = lerp(NIGHT_AIR, lerp(AIR_TOP, AIR_BOTTOM, y / 99.0f), d);
    sandLight_  = dim(SAND_LIGHT);
    sandDark_   = dim(SAND_DARK);
    sandShadow_ = dim(SAND_SHADOW);
    particle_   = lerp(GLOW, PARTICLE, d);
    for (auto& p : plants_) { p.dark = dim(p.dayDark); p.light = dim(p.dayLight); }
    for (auto& r : rocks_)  { r.base = dim(r.dayBase); r.top = dim(r.dayTop); }
    appliedDaylight_ = d;
}

void Aquarium::spawnBubble(float x, float y, float r)
{
    for (auto& b : bubbles_) {
        if (b.active) continue;
        b = {x, x, y, r, rng_.range(18.0f, 34.0f) * (0.6f + r * 0.12f), rng_.range(0.0f, 6.28f), true};
        return;
    }
}

void Aquarium::update(float dt)
{
    t_ += dt;

    // Ease toward the sensor's daylight; only rebuild palettes when the change is visible.
    // Light coming on is quick (the lamp clicks on); dimming is the slow ease.
    const float rate = daylightTarget_ > daylight_ ? 3.0f : DAYLIGHT_RATE;
    daylight_ += (daylightTarget_ - daylight_) * (1.0f - std::exp(-rate * dt));
    if (std::fabs(daylight_ - appliedDaylight_) > 0.004f) applyPalette();

    updateWater(dt);

    // Plant sway: tip moves most (amp * f^1.6), slow secondary wobble breaks regularity.
    for (auto& p : plants_) {
        float base = (float)sandTop_[std::clamp((int)p.x, 0, W - 1)] + 2.0f;
        for (int s = 0; s < p.segs; ++s) {
            float f = s / float(p.segs - 1);
            float sway = std::sin(t_ * p.speed + p.phase + f * 2.4f) +
                         0.35f * std::sin(t_ * p.speed * 2.3f + p.phase * 1.7f + f * 4.0f);
            // Buoyant plants lean away from gravity when the tank tilts.
            p.sx[s] = p.x + sway * p.amp * std::pow(f, 1.6f) - std::sin(plantTilt_) * p.height * 0.35f * std::pow(f, 1.4f);
            p.sy[s] = base - f * p.height;
            p.sr[s] = p.thickness * (1.0f - 0.55f * f);
        }
    }

    // Bubbler emits irregular bursts.
    bubbleTimer_ -= dt;
    if (bubbleTimer_ <= 0) {
        spawnBubble(BUBBLER_X + rng_.range(-2.0f, 2.0f), (float)SAND_Y - 4, rng_.range(1.5f, 4.0f));
        bubbleTimer_ = rng_.chance(0.25f) ? rng_.range(0.05f, 0.15f) : rng_.range(0.4f, 1.4f);
    }

    for (auto& b : bubbles_) {
        if (!b.active) continue;
        b.y -= b.vy * dt;
        b.baseX = std::clamp(b.baseX - std::sin(tilt_) * b.vy * 0.9f * dt, 4.0f, W - 4.0f);   // rise against gravity
        b.x = b.baseX + std::sin(t_ * 3.0f + b.phase) * (1.0f + b.r * 0.4f);
        if (b.y < surfaceAt(b.x) + b.r) {      // popped at the surface
            b.active = false;
            ripple(b.x, -0.25f * b.r);
        }
    }

    for (auto& pt : particles_) {
        pt.x += (pt.vx + std::sin(t_ * 0.3f + pt.y * 0.05f) * 2.0f + std::sin(tilt_) * 12.0f) * dt;
        pt.y += pt.vy * dt;
        if (pt.x < 0) pt.x += W;
        if (pt.x >= W) pt.x -= W;
        if (pt.y < WATER_LEVEL + 8) pt.y = SAND_Y - 2;
        if (pt.y > SAND_Y) pt.y = WATER_LEVEL + 8;
    }
}

float Aquarium::surfaceAt(float x) const
{
    return surfY_[std::clamp((int)x, 0, W - 1)];
}

void Aquarium::ripple(float x, float amount)
{
    int i = std::clamp((int)std::lround(x / (W / float(NCOL - 1))), 0, NCOL - 1);
    hv_[i] += amount * 20.0f;
}

void Aquarium::updateWater(float dt)
{
    tilt_ = tiltTarget_;
    plantTilt_ += (tiltTarget_ - plantTilt_) * (1.0f - std::exp(-2.0f * dt));   // plants lag behind (drag)

    // (1) Slosh: slope spring toward the level-with-gravity target.
    const float target = std::clamp(-std::tan(tilt_) * SLOPE_GAIN, -MAX_SLOPE, MAX_SLOPE);
    const float acc = SLOSH_K * (target - slope_) - SLOSH_C * slopeVel_;
    slopeVel_ += acc * dt;
    slope_ += slopeVel_ * dt;

    // Sudden slope changes push water against the walls, so ripples start there.
    hv_[0] += acc * 0.9f * dt * 60.0f;
    hv_[NCOL - 1] -= acc * 0.9f * dt * 60.0f;
    if (rng_.chance(dt * 0.4f)) ripple(rng_.range(0.0f, (float)W), rng_.range(-0.4f, 0.4f));   // ambient drips

    // (2) Ripples: damped 1D wave equation with reflective walls.
    const float h = dt / WAVE_SUBSTEPS;
    for (int step = 0; step < WAVE_SUBSTEPS; ++step) {
        for (int i = 0; i < NCOL; ++i) {
            const float l = h_[i > 0 ? i - 1 : 1], r = h_[i < NCOL - 1 ? i + 1 : NCOL - 2];
            const float a = WAVE_K * (l + r - 2 * h_[i]) - WAVE_DAMP * hv_[i] - WAVE_RESTORE * h_[i];
            hv_[i] += a * h;
        }
        for (int i = 0; i < NCOL; ++i) h_[i] = std::clamp(h_[i] + hv_[i] * h, -12.0f, 12.0f);
    }

    // Compose the surface: slope + ripples (interpolated) + gentle shimmer.
    const float colW = W / float(NCOL - 1);
    surfMin_ = 1000; surfMax_ = 0;
    for (int x = 0; x < W; ++x) {
        const float fi = x / colW;
        const int i = std::min((int)fi, NCOL - 2);
        const float rip = h_[i] + (h_[i + 1] - h_[i]) * (fi - i);
        const float shimmer = 1.2f * std::sin(x * 0.045f + t_ * 1.4f) + 0.7f * std::sin(x * 0.11f - t_ * 2.1f);
        const int y = std::clamp((int)std::lround(WATER_LEVEL + slope_ * (x - W * 0.5f) + rip + shimmer), 2, 95);
        surfY_[x] = (int16_t)y;
        surfMin_ = std::min(surfMin_, y);
        surfMax_ = std::max(surfMax_, y);
    }
}

void Aquarium::drawBackground(Canvas& c)
{
    for (int y = c.y0; y < c.y1(); ++y) {
        uint16_t* row = c.row(y);
        const Color w = water_[y];

        if (y <= surfMax_ + 2) {
            // Air / surface / water, decided per column against the simulated surface.
            const Color a = air_[std::min(y, (int)air_.size() - 1)];
            for (int x = 0; x < W; ++x) {
                const int sy = surfY_[x];
                row[x] = (y < sy) ? a : (y < sy + 2) ? surface_c_ : w;
            }
        } else if (y >= SAND_Y - 8) {
            // Sand with a stable speckle pattern (hash of x,y; never shimmers).
            for (int x = 0; x < W; ++x) {
                int top = sandTop_[x];
                if (y < top) { row[x] = w; continue; }
                uint32_t h = (uint32_t)(x * 73856093u) ^ (uint32_t)(y * 19349663u);
                Color s = (y - top < 2) ? sandLight_ : ((h & 7) == 0 ? sandDark_ : sandLight_);
                if ((h & 31) == 1) s = sandShadow_;
                row[x] = s;
            }
        } else {
            for (int x = 0; x < W; ++x) row[x] = w;
        }
    }

    // Soft light rays from the surface: translucent slanted bands drifting slowly.
    if (c.y0 < 150 && daylight_ > 0.05f) {
        for (int i = 0; i < 3; ++i) {
            float cx = 60.0f + i * 100.0f + std::sin(t_ * 0.15f + i * 2.0f) * 25.0f;
            float w = 14.0f + 6.0f * std::sin(t_ * 0.4f + i);
            const int y0 = surfMax_ + 3;
            for (int y = std::max(c.y0, y0); y < std::min(c.y1(), 150); ++y) {
                float x = cx + (y - y0) * 0.35f;
                uint8_t a = (uint8_t)(28 * daylight_ * (1.0f - (y - y0) / float(150 - y0)));
                c.hspanBlend((int)(x - w), (int)(x + w), y, WHITE, a);
            }
        }
    }

    for (const auto& r : rocks_) {
        c.fillEllipse(r.x, r.y, r.rx, r.ry, r.base);
        c.fillEllipse(r.x - r.rx * 0.2f, r.y - r.ry * 0.35f, r.rx * 0.6f, r.ry * 0.45f, r.top, 140);
    }
}

void Aquarium::drawPlant(Canvas& c, const Plant& p)
{
    float top = p.sy[p.segs - 1] - p.amp - 6, bottom = p.sy[0] + 6;
    if (!c.overlaps(top, bottom)) return;
    for (int s = 0; s < p.segs; ++s) {
        c.fillCircle(p.sx[s], p.sy[s], p.sr[s], (s & 1) ? p.dark : p.light);
        // Leaves alternate sides every 3rd segment.
        if (s > 1 && s % 3 == 0) {
            float side = (s % 6 == 0) ? 1.0f : -1.0f;
            c.fillEllipse(p.sx[s] + side * p.sr[s] * 1.6f, p.sy[s] - 2, p.sr[s] * 1.3f, p.sr[s] * 0.6f, p.light);
        }
    }
}

void Aquarium::drawBackPlants(Canvas& c)
{
    for (const auto& p : plants_) if (!p.front) drawPlant(c, p);
}

void Aquarium::drawFrontPlants(Canvas& c)
{
    for (const auto& p : plants_) if (p.front) drawPlant(c, p);
}

void Aquarium::drawBubbles(Canvas& c)
{
    // Particles: faint specks by day, glowing plankton at night (brighter + a soft halo).
    const float night = 1.0f - daylight_;
    for (const auto& pt : particles_) {
        uint8_t a = (uint8_t)std::min(255.0f, pt.alpha * (1.0f + 1.5f * night));
        c.pixelBlend((int)pt.x, (int)pt.y, particle_, a);
        if (night > 0.3f) c.fillCircle(pt.x, pt.y, 1.6f, particle_, (uint8_t)(a * 0.25f * night));
    }

    for (const auto& b : bubbles_) {
        if (!b.active || !c.overlaps(b.y - b.r, b.y + b.r)) continue;
        c.fillCircle(b.x, b.y, b.r, BUBBLE, 110);
        c.fillCircle(b.x - b.r * 0.35f, b.y - b.r * 0.35f, std::max(0.8f, b.r * 0.35f), WHITE, 220);
    }
}
