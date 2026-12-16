#include "octopus.hpp"

#include <algorithm>
#include <cmath>

#include "octopus_sprite.hpp"

using namespace gfx;

namespace {
constexpr float TWO_PI = 6.2831853f;

// out of the water
constexpr float FALL = 700.0f;          // px/s^2 when out of the water (same as the water's 1 g)
// shakes
constexpr float PX_PER_G = 700.0f;      // how hard a 1 g push throws it
constexpr float SHAKE_DRAG = 1.1f;      // water slows a thrown octopus (1/s)
constexpr float SPIN_GAIN = 0.035f, SPIN_DRAG = 1.3f;
constexpr float BOUNCE = 0.5f;          // energy kept bouncing off the glass
// righting itself
constexpr float DAZED = 1.2f;           // seconds of daze after the shaking stops
constexpr float EASE_IN = 0.8f;         // then the righting effort builds up over this long
constexpr float RIGHT_K = 7.0f, RIGHT_DAMP = 3.5f;
constexpr float TILT_FOLLOW = 3.0f;     // how fast it turns to a new "up" (1/s)

// swimming (only while nobody is moving the tank)
constexpr float REST_MIN = 0.8f, REST_MAX = 2.0f;      // s it pauses at each waypoint
constexpr float ARRIVE = 12.0f;         // px: close enough to a waypoint
constexpr float SLOW_DIST = 40.0f;      // px: starts slowing down this close to it
constexpr float LEG_TIMEOUT = 15.0f;    // s: gives up on a waypoint it can't reach
constexpr float COURSE_TURN = 1.4f;     // rad/s: how sharply it curves toward the waypoint
constexpr float SWIM_SPEED = 35.0f;     // px/s, steady
constexpr float SWIM_EASE = 1.5f;       // how quickly it gets up to speed / slows (1/s)
constexpr float SWIM_START = 1.5f;      // s of calm (after righting itself) before it swims
constexpr float PI_F = 3.14159265f;
constexpr float SINK_SPEED = 40.0f;     // px/s it sinks when its head is out
constexpr float HEAD_CLEAR = 46.0f;     // px from its centre to above its head: stay at least this deep   // px: keep at least this deep, so it never swims out
// legs
constexpr float HEAD_TURN_RATE = 1.2f;  // facing units/s: a whole turn takes ~1.7 s
constexpr float FRONT_BELOW = 0.38f;    // |cos yaw| under this shows the front view
constexpr float FRONT_WIDTH = 0.75f;    // front view width vs. the row's side-on width
constexpr float TURN_COMMIT = 0.7f;     // s it must keep wanting the other side before turning
constexpr float TURN_GAP = 4.0f;        // s at least between two turns
constexpr int LEG_ROW = 22;
constexpr float LEG_WAVELEN = 0.22f;    // rad per art row: one gentle bend along the legs             // sprite rows from here down are the legs

constexpr Color INK = rgb(24, 22, 52);

inline float frand(uint32_t& s) { s = s * 1664525u + 1013904223u; return (s >> 8) * (1.0f / 16777216.0f); }
}  // namespace

void Octopus::init(float x, float y)
{
    x_ = x; y_ = y;
    vx_ = vy_ = 0;
}

void Octopus::update(float dt, GravityTank& tank, float accelX, float accelY, float shake, bool idle)
{
    time_ += dt;
    const float ux = tank.upX(), uy = tank.upY();

    // ---- shakes: thrown around and tumbled ----
    shaking_ = shake > 0;
    calm_ = shaking_ ? 0.0f : calm_ + dt;
    if (shaking_) {
        // In the tank's frame a shake by `a` pushes everything inside by -a; the
        // caller passes it already turned into that push.
        const float ax = accelX * PX_PER_G, ay = accelY * PX_PER_G;
        vx_ += ax * dt; vy_ += ay * dt;
        // Head-heavy body: a push off its axis twists it.
        const float body = upright_ + spin_;
        const float torque = std::cos(body) * ax + std::sin(body) * ay;
        spinVel_ += torque * SPIN_GAIN * dt;
    }
    spinVel_ *= std::exp(-SPIN_DRAG * dt);
    // Dazed for a moment, then it gradually swims itself the right way up (the
    // short way round), with a little overshoot so it looks like effort.
    if (calm_ > DAZED) {
        const float k = std::min((calm_ - DAZED) / EASE_IN, 1.0f);
        spin_ = std::remainder(spin_, TWO_PI);
        spinVel_ += k * (-RIGHT_K * spin_ - RIGHT_DAMP * spinVel_) * dt;
    }
    spin_ += spinVel_ * dt;
    // Tilts: the head eases round to the new "up".
    upright_ += std::remainder(tank.upAngle() - upright_, TWO_PI) * (1.0f - std::exp(-TILT_FOLLOW * dt));

    // ---- in the water: it is not carried by the current; it moves only by
    // swimming, being thrown by a shake, or falling back in. The water just
    // slows down any throw.
    const float sub = tank.submerged(x_, y_, RADIUS);
    if (sub > 0.3f) {
        const float d = std::exp(-SHAKE_DRAG * dt);
        vx_ *= d; vy_ *= d;
    }
    if (sub < 0.5f) {
        // Mostly out of the water: it can't go any further out, and falls back in.
        const float out = vx_ * ux + vy_ * uy;
        if (out > 0) { vx_ -= ux * out; vy_ -= uy * out; }
        const float g = sub < 0.15f ? FALL : FALL * 0.35f;
        vx_ -= ux * g * dt; vy_ -= uy * g * dt;
    }

    // ---- swimming: on its own, only when nobody is moving the tank ----
    // It follows a path of waypoints: picks a spot somewhere in the water,
    // swims there along a smooth curve (its heading turns gradually toward the
    // spot), slows as it arrives, rests a moment, then picks the next spot.
    const float sideX = -uy, sideY = ux;   // its right, in screen terms
    auto goodSpot = [&](float px, float py) {
        return tank.waterDepth(px, py) > HEAD_CLEAR + 8;
    };
    auto pickWaypoint = [&]() {
        const float m = RADIUS + 10;
        for (int tries = 0; tries < 12; tries++) {
            const float px = m + frand(seed_) * (GravityTank::W - 2 * m);
            const float py = m + frand(seed_) * (GravityTank::H - 2 * m);
            // Not too close to where it is now, so each leg is a real swim.
            if (goodSpot(px, py) && std::hypot(px - x_, py - y_) > 60) {
                wpX_ = px; wpY_ = py; legTime_ = 0;
                // Face the new spot first: if it is clearly to the other side,
                // turn round now (swimming waits until the turn is done).
                const float side = (px - x_) * sideX + (py - y_) * sideY;
                if (std::fabs(side) > 20) { mirror_ = side > 0; wantTime_ = 0; sinceTurn_ = 0; }
                heading_ = std::atan2((px - x_) * ux + (py - y_) * uy, side);   // set off straight at it
                return;
            }
        }
        wpX_ = x_; wpY_ = y_;   // no water to go to (e.g. mid-pour): stay put for now
        legTime_ = 0;
    };
    const bool canSwim = idle && calm_ > DAZED + EASE_IN + SWIM_START && sub > 0.35f;
    if (canSwim) {
        legTime_ += dt;
        if (resting_) {
            if ((restLeft_ -= dt) <= 0) { resting_ = false; pickWaypoint(); }
        } else {
            const float dist = std::hypot(wpX_ - x_, wpY_ - y_);
            // Re-plan if the spot is no longer in the water (after a tilt) or
            // it can't get there (blocked against the glass for a long time).
            if (!goodSpot(wpX_, wpY_) || legTime_ > LEG_TIMEOUT) pickWaypoint();
            else if (dist < ARRIVE) {
                resting_ = true;
                restLeft_ = REST_MIN + frand(seed_) * (REST_MAX - REST_MIN);
            }
        }
    }
    // It turns before it moves: no swimming until it faces the way it chose.
    const bool facingDone = std::fabs(facing_ - (mirror_ ? 1.0f : -1.0f)) < 0.05f;
    const bool swim = canSwim && !resting_ && facingDone;
    if (canSwim && !resting_ && !facingDone) legTime_ = 0;   // turning doesn't count against reaching it
    if (swim) {
        // Steer: turn the heading gradually toward the waypoint (in its own frame).
        const float tx = wpX_ - x_, ty = wpY_ - y_;
        const float want = std::atan2(tx * ux + ty * uy, tx * sideX + ty * sideY);
        const float d = std::remainder(want - heading_, 2 * PI_F);
        const float step = COURSE_TURN * dt;
        heading_ = std::remainder(heading_ + std::clamp(d, -step, step), 2 * PI_F);
    }
    const float hs = std::cos(heading_), hu = std::sin(heading_);
    const float hx = sideX * hs + ux * hu, hy = sideY * hs + uy * hu;
    stroke_ = swim ? std::min(1.0f, stroke_ + dt) : std::max(0.0f, stroke_ - dt);   // eases legs in/out
    {
        const float dist = std::hypot(wpX_ - x_, wpY_ - y_);
        const float target = swim ? SWIM_SPEED * std::clamp(dist / SLOW_DIST, 0.35f, 1.0f) : 0.0f;   // eases in on arrival
        const float k = 1.0f - std::exp(-SWIM_EASE * dt);
        svx_ += (hx * target - svx_) * k; svy_ += (hy * target - svy_) * k;
    }

    // Keep its whole head under water: if it is shallower than its head
    // needs (it swam up, or the water level moved after a tilt), it stops
    // rising and sinks gently until the head is covered again.
    if (sub > 0.35f) {
        const float depth = tank.waterDepth(x_, y_);
        if (depth >= 0 && depth < HEAD_CLEAR) {
            const float rise = svx_ * ux + svy_ * uy;
            if (rise > 0) { svx_ -= ux * rise; svy_ -= uy * rise; }
            const float sink = SINK_SPEED * (1 - depth / HEAD_CLEAR) + 8;
            const float down = -(vx_ * ux + vy_ * uy);   // current speed downward
            if (down < sink) { vx_ -= ux * (sink - down) * std::min(1.0f, 4 * dt); vy_ -= uy * (sink - down) * std::min(1.0f, 4 * dt); }
        }
    }

    x_ += (vx_ + svx_) * dt; y_ += (vy_ + svy_) * dt;
    // The glass: bounce, and a glancing hit adds a little spin while tumbling.
    const float r = RADIUS;
    if (x_ < r || x_ > GravityTank::W - r) {
        x_ = std::clamp(x_, r, GravityTank::W - r);
        if (calm_ < DAZED) spinVel_ += vy_ * 0.02f * (vx_ > 0 ? 1 : -1);
        vx_ = -vx_ * BOUNCE; svx_ = 0;
    }
    if (y_ < r || y_ > GravityTank::H - r) {
        y_ = std::clamp(y_, r, GravityTank::H - r);
        if (calm_ < DAZED) spinVel_ -= vx_ * 0.02f * (vy_ > 0 ? 1 : -1);
        vy_ = -vy_ * BOUNCE; svy_ = 0;
    }
    // Face the way it swims; when just drifting, the way the water takes it.
    // It commits to a facing: it only turns round when it clearly wants the
    // other side for a while, and never twice in quick succession (turning is
    // a slow, deliberate move, so dithering looked silly).
    {
        bool wantRight = mirror_;
        if (stroke_ > 0.5f) {
            if (hs > 0.5f) wantRight = true;          // clearly sideways; steep up/down keeps the facing
            else if (hs < -0.5f) wantRight = false;
        } else {
            const float side = vx_ * sideX + vy_ * sideY;   // + = to its right
            if (side > 40) wantRight = true;
            else if (side < -40) wantRight = false;
        }
        sinceTurn_ += dt;
        wantTime_ = wantRight != mirror_ ? wantTime_ + dt : 0.0f;
        if (wantTime_ > TURN_COMMIT && sinceTurn_ > TURN_GAP) {
            mirror_ = wantRight;
            wantTime_ = 0; sinceTurn_ = 0;
        }
    }

    // Turning round (eases between -1 = left and +1 = right).
    {
        const float target = mirror_ ? 1.0f : -1.0f;
        const float hs = HEAD_TURN_RATE * dt;
        facing_ += std::clamp(target - facing_, -hs, hs);
        legFacing_ = facing_;   // head and legs turn together
    }

    // Legs: a wave runs down them. Its phase is integrated (so changing speed
    // never makes it jump) and its size eases, so the motion stays smooth.
    // Swimming makes them work harder, in proportion to how fast it goes;
    // mid-turn they swirl a little more.
    {
        const float turning = 1.0f - std::fabs(facing_);   // 1 mid-turn
        const float effort = std::min(1.0f, std::hypot(svx_, svy_) / SWIM_SPEED) * stroke_;
        const float speed = 2.5f + 4.5f * effort + 2.5f * turning;     // rad/s
        const float amp = 1.5f + 3.0f * effort + 1.5f * turning;       // art px at the tips
        const float k = 1.0f - std::exp(-2.5f * dt);
        legSpeed_ += (speed - legSpeed_) * k;
        legAmp_ += (amp - legAmp_) * k;
        legPhase_ = std::fmod(legPhase_ + legSpeed_ * dt, TWO_PI * 64);
    }

    tank.setObstacle(x_, y_, RADIUS);   // the water flows around it
}

void Octopus::draw(Canvas& c) const
{
    // The user's pixel-art octopus, 2 px per art pixel, rotated by its body
    // angle and laid out in 2x2 cells to stay on the scene's pixel grid (each
    // cell samples the nearest art pixel through the inverse transform).
    namespace os = octopus_sprite;
    static uint16_t art[os::W * os::H];   // only the render task draws
    std::copy(os::PIXELS, os::PIXELS + os::W * os::H, art);
    auto put = [&](int gx, int gy, Color col) { art[gy * os::W + gx] = col; };
    // One fixed face (no expressions): an open eye and a small smile.
    put(13, 13, INK); put(13, 14, INK);
    put(15, 14, INK); put(16, 15, INK); put(17, 15, INK); put(18, 14, INK);
    constexpr float scale = 2.0f;
    const float cx = x_, cy = y_ + std::sin(time_ * 1.8f) * 1.5f;   // gentle bob
    const float radius = 0.5f * scale * std::sqrt(float(os::W * os::W + os::H * os::H)) + 2;
    const int x0 = std::max(static_cast<int>(cx - radius) & ~1, 0), x1 = std::min(static_cast<int>(cx + radius), c.width);
    const int y0 = std::max(static_cast<int>(cy - radius) & ~1, c.y0 & ~1);
    const int y1 = std::min(static_cast<int>(cy + radius), c.y1());
    const float rot = upright_ + spin_;
    // Leg motion: a lazy wave when idle, a bit livelier while swimming.

    // 3D turn, all in one piece about the octopus's centre line. yaw goes
    // 0 (facing left, the art as drawn) .. pi (facing right).
    //  - Mostly side-on: the art narrows by |cos yaw| about the centre line,
    //    mirrored once it is past half way, so the outline stays intact.
    //  - Near edge-on it shows a front view instead of a thin sliver: each
    //    row's art mirrored about its own middle and centred on the line, so
    //    both eyes look out and the body keeps a rounded width.
    struct RowSpan { float m, h; };   // centre and half width of a row's art
    static RowSpan span[os::H];
    static bool spanReady = false;
    if (!spanReady) {
        for (int r = 0; r < os::H; r++) {
            int a = os::W, b = -1;
            for (int g = 0; g < os::W; g++)
                if (os::PIXELS[r * os::W + g] != os::TRANSPARENT) { a = std::min(a, g); b = std::max(b, g); }
            span[r] = b < 0 ? RowSpan{os::W * 0.5f, 0} : RowSpan{(a + b + 1) * 0.5f, (b + 1 - a) * 0.5f};
        }
        spanReady = true;
    }
    float t = std::clamp((facing_ + 1) * 0.5f, 0.0f, 1.0f);
    t = t * t * (3 - 2 * t);
    const float yawCos = std::cos(t * 3.14159265f);
    const bool front = std::fabs(yawCos) < FRONT_BELOW;
    const float invSide = 1.0f / std::max(std::fabs(yawCos), 0.05f);
    const bool mirrored = yawCos < 0;

    if (y0 < y1) {
        const float cs = std::cos(rot) / scale, sn = std::sin(rot) / scale;
        for (int y = y0; y < y1; y += 2)
            for (int x = x0; x < x1; x += 2) {
                const float dx = x + 1 - cx, dy = y + 1 - cy;   // cell centre
                const float v = -sn * dx + cs * dy + os::H * 0.5f;
                if (v < 0 || v >= os::H) continue;
                const int row = static_cast<int>(v);
                float lx = cs * dx + sn * dy;   // art px from the centre line
                if (v > LEG_ROW) {
                    // Legs: a wave runs down them (tips move most).
                    const float tl = (v - LEG_ROW) * (1.0f / (os::H - LEG_ROW));
                    lx += std::sin(legPhase_ - v * LEG_WAVELEN) * legAmp_ * tl * tl;
                }
                int gx;
                if (front) {
                    const RowSpan& sp = span[row];
                    if (sp.h <= 0) continue;
                    const float s = lx / (sp.h * FRONT_WIDTH);   // -1..1 across the front
                    if (s <= -1 || s >= 1) continue;
                    gx = static_cast<int>(sp.m - sp.h * std::fabs(s));   // middle .. outer edge, both sides
                } else {
                    float u = lx * invSide;
                    if (mirrored) u = -u;
                    gx = static_cast<int>(std::floor(u + os::W * 0.5f));
                }
                if (gx < 0 || gx >= os::W) continue;
                const uint16_t p = art[row * os::W + gx];
                if (p != os::TRANSPARENT) c.fillRect(x, y, 2, 2, p);
            }
    }
}
