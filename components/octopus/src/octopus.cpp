#include "octopus.hpp"

#include <algorithm>
#include <cmath>


using namespace gfx;

namespace {
constexpr float TWO_PI = 6.2831853f;

// out of the water
constexpr float FALL = 700.0f;          // px/s^2 when out of the water (same as the water's 1 g)
// shakes
constexpr float PX_PER_G = 700.0f;      // how hard a 1 g push throws it
constexpr float DRAG_ALONG = 2.5f;      // how strongly moving water drags it when the tank is shaken/tilted (1/s)
constexpr float KICK_EVERY = 0.15f;     // s between random flings while shaking
constexpr float KICK_SPEED = 260.0f;    // px/s per fling (times shake strength)
constexpr float KICK_SPIN = 14.0f;      // rad/s of random tumble per fling
constexpr float MAX_FLING = 650.0f;     // px/s speed cap while thrown
constexpr float SHAKE_DRAG = 1.1f;      // water slows a thrown octopus (1/s)
constexpr float SPIN_GAIN = 0.035f, SPIN_DRAG = 1.3f;
constexpr float BOUNCE = 0.75f;         // energy kept bouncing off the glass
// righting itself
constexpr float DAZED = 2.0f;           // seconds of daze after the shaking stops
constexpr float EASE_IN = 0.8f;         // then the righting effort builds up over this long
constexpr float TILT_FOLLOW = 3.0f;     // how fast it turns to a new "up" (1/s)

// swimming (only while nobody is moving the tank)
constexpr float REST_MIN = 0.8f, REST_MAX = 2.0f;      // s it pauses at each waypoint
constexpr int WP_CHOICES = 4;           // candidate spots per pick; it heads for the farthest
constexpr int CHAIN_MIN = 20, CHAIN_MAX = 30;         // swims in a row before it stops
constexpr float ARRIVE_CRUISE = 40.0f;  // px: passing this close to a spot mid-chain counts (wide, slow curves)
constexpr float ARRIVE = 12.0f;         // px: close enough to a waypoint
constexpr float SLOW_DIST = 40.0f;      // px: starts slowing down this close to it
constexpr float LEG_TIMEOUT = 25.0f;    // s: gives up on a waypoint it can't reach
constexpr float COURSE_TURN = 0.7f;     // rad/s: how sharply it curves toward the waypoint
constexpr float SWIM_SPEED = 22.0f;     // px/s, steady
constexpr float SWIM_EASE = 1.5f;       // how quickly it gets up to speed / slows (1/s)
constexpr float SWIM_START = 1.5f;      // s of calm (after righting itself) before it swims
constexpr float PI_F = 3.14159265f;
constexpr float BOB_SPEED = 1.3f;       // rad/s: sleeping bob (one bob every ~5 s)
constexpr float BOB_PX = 14.0f;         // px it lifts off the floor at the top of each bob
constexpr float BOB_ROCK = 0.2f;        // rad of gentle rocking while asleep
constexpr float X_EYES_EXTRA = 1.5f;    // s the X eyes stay after the daze ends
constexpr float POP_SCALE = 1.3f;       // how much bigger it swells when shaken
constexpr float BREAK_MIN = 5 * 60.0f, BREAK_MAX = 25 * 60.0f;   // s awake between rest breaks (random)
constexpr float BREAK_LEN_MIN = 12.0f, BREAK_LEN_MAX = 30.0f;    // s it stops and bobs (random)
constexpr float SLEEP_CENTER = 14.0f;   // px/s it drifts toward the middle when asleep
constexpr float SLEEP_SINK = 12.0f;     // px/s it settles toward the bottom when asleep
constexpr float SINK_SPEED = 40.0f;     // px/s it sinks when its head is out
constexpr float HEAD_CLEAR = 40.0f;     // px from its centre to above its head: stay at least this deep
// legs
constexpr float SLEEP_ROLL_RATE = 0.4f; // rad/s: rolling over to sleep upside down (~8 s)
constexpr float LEAN_RATE = 1.0f;       // rad/s: how fast it rotates its body toward a new route

// ---- the 3D body (body frame: x right, y down, z toward the viewer; px) ----
constexpr float MANTLE_Y = -9.0f;                   // head centre above the body point
constexpr float MANTLE_RX = 17.0f, MANTLE_RY = 20.0f;
constexpr float RING_Y = 7.0f, RING_R = 11.0f;      // where the legs join, under the head
constexpr float SEG = 5.0f;                         // leg segment length
constexpr float EYE_Y = -6.0f, EYE_ANGLE = 0.85f;   // eyes: height, and angle either side of "forward"
// light from the upper left, in front
constexpr float LX = -0.45f, LY = -0.6f, LZ = 0.66f;
constexpr Color SKIN_LIGHT = rgb(255, 150, 130), SKIN = rgb(232, 98, 98), SKIN_DARK = rgb(120, 38, 64);
// wake trail
constexpr float WAKE_EVERY = 0.07f;     // s between trail puffs
constexpr float WAKE_LIFE = 1.6f;       // s each puff lasts
constexpr float WAKE_BACK = 34.0f;      // px behind its centre (past the leg tips)
constexpr Color WAKE = rgb(190, 225, 255);
constexpr float ZZZ_EVERY = 2.4f;       // s between z's
constexpr float ZZZ_SPEED = 12.0f;      // px/s each z floats up
constexpr float ZZZ_GROW = 6.0f;        // s for a z to grow from small to big (smoothly)
constexpr float ZZZ_SMALL = 1.0f, ZZZ_BIG = 2.6f;   // z size: px per font pixel
constexpr Color ZZZ = rgb(235, 240, 255);
constexpr Color EYE_WHITE = rgb(250, 244, 230), PUPIL = rgb(20, 16, 34);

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
        const float body = upright_ + spin_ + lean_;
        const float torque = std::cos(body) * ax + std::sin(body) * ay;
        spinVel_ += torque * SPIN_GAIN * dt;
        // Back-and-forth shaking cancels itself out, so it would just jiggle in
        // place. Instead every so often the shake flings it a random way, harder
        // the harder the shake, so it flies around the tank and off the glass.
        kickTimer_ -= dt;
        if (kickTimer_ <= 0) {
            kickTimer_ = KICK_EVERY * (0.6f + 0.8f * frand(seed_));
            const float strength = std::clamp(std::hypot(accelX, accelY), 0.6f, 2.0f);
            const float dir = frand(seed_) * TWO_PI;
            vx_ += std::cos(dir) * KICK_SPEED * strength;
            vy_ += std::sin(dir) * KICK_SPEED * strength;
            spinVel_ += (frand(seed_) - 0.5f) * KICK_SPIN * strength;
            const float sp = std::hypot(vx_, vy_);
            if (sp > MAX_FLING) { vx_ *= MAX_FLING / sp; vy_ *= MAX_FLING / sp; }
        }
    } else {
        kickTimer_ = 0;   // first kick lands as soon as a shake starts
    }
    spinVel_ *= std::exp(-SPIN_DRAG * dt);
    spin_ += spinVel_ * dt;
    // After the daze it does not right itself: whatever angle the tumble left
    // it at becomes its heading, and it turns from there toward its next route
    // (the leftover spin just dies away in the water).
    if (calm_ > DAZED) {
        lean_ = std::remainder(lean_ + spin_, TWO_PI);
        spin_ = 0;
    }
    // Tilts: the head eases round to the new "up".
    upright_ += std::remainder(tank.upAngle() - upright_, TWO_PI) * (1.0f - std::exp(-TILT_FOLLOW * dt));

    // ---- in the water: it is not carried by the current; it moves only by
    // swimming, being thrown by a shake, or falling back in. The water just
    // slows down any throw.
    const float sub = tank.submerged(x_, y_, RADIUS);
    if (sub > 0.3f) {
        float fx, fy;
        const bool handled = !idle || calm_ < DAZED;   // being shaken or tilted
        if (handled && tank.flowAt(x_, y_, RADIUS * 1.8f, fx, fy)) {
            // Shaken or tilted hard: the moving water drags it along with it.
            const float k = 1.0f - std::exp(-DRAG_ALONG * dt);
            vx_ += (fx - vx_) * k; vy_ += (fy - vy_) * k;
        } else {
            const float d = std::exp(-(shaking_ ? SHAKE_DRAG * 0.3f : SHAKE_DRAG) * dt);   // barely slowed mid-shake
            vx_ *= d; vy_ *= d;
        }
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
    // onTheWay: picked while still swimming (chaining swims): it keeps its
    // heading and curves toward the new spot.
    auto pickWaypoint = [&](bool onTheWay) {
        // Scatter candidate spots over all the water in the tank (edges and
        // corners too) and go for the farthest of a few, so it crosses the
        // tank instead of circling in the middle. Any direction is possible.
        const float m = RADIUS + 6;
        float bestX = 0, bestY = 0, bestD = -1;
        int found = 0;
        for (int tries = 0; tries < 30 && found < WP_CHOICES; tries++) {
            const float px = m + frand(seed_) * (GravityTank::W - 2 * m);
            const float py = m + frand(seed_) * (GravityTank::H - 2 * m);
            if (!goodSpot(px, py)) continue;
            found++;
            const float d = std::hypot(px - x_, py - y_);
            if (d > bestD) { bestD = d; bestX = px; bestY = py; }
        }
        if (bestD >= 0) {
            wpX_ = bestX; wpY_ = bestY; legTime_ = 0;
            if (!onTheWay) {   // aim straight at it (it rotates before setting off)
                const float side = (bestX - x_) * sideX + (bestY - y_) * sideY;
                heading_ = std::atan2((bestX - x_) * ux + (bestY - y_) * uy, side);
            }
            return;
        }
        wpX_ = x_; wpY_ = y_;   // no water to go to (e.g. mid-pour): stay put for now
        legTime_ = 0;
    };
    // Rest break: every so often (at random) it stops roaming and just bobs in
    // place for a while (random length), then carries on.
    if (asleep_ || breakTimer_ == 0) { breakTimer_ = BREAK_MIN + frand(seed_) * (BREAK_MAX - BREAK_MIN); if (asleep_) breakLeft_ = 0; }
    else if (breakLeft_ > 0) breakLeft_ -= dt;
    else if ((breakTimer_ -= dt) <= 0) {
        // random gap until the next one, and a random length for this one
        breakTimer_ = BREAK_MIN + frand(seed_) * (BREAK_MAX - BREAK_MIN);
        breakLeft_ = BREAK_LEN_MIN + frand(seed_) * (BREAK_LEN_MAX - BREAK_LEN_MIN);
        resting_ = true; restLeft_ = 0.5f;   // afterwards it plans a fresh route from where it is
    }
    const bool onBreak = breakLeft_ > 0;
    const bool canSwim = !asleep_ && !onBreak && idle && calm_ > DAZED + EASE_IN + SWIM_START && sub > 0.35f;
    if (canSwim) {
        legTime_ += dt;
        if (resting_) {
            if ((restLeft_ -= dt) <= 0) {
                resting_ = false;
                cruising_ = false;
                chainLeft_ = CHAIN_MIN + static_cast<int>(frand(seed_) * (CHAIN_MAX - CHAIN_MIN + 1));
                pickWaypoint(false);
            }
        } else {
            const float dist = std::hypot(wpX_ - x_, wpY_ - y_);
            // Re-plan if the spot is no longer in the water (after a tilt) or
            // it can't get there (blocked against the glass for a long time).
            // It commits to the spot: only if the water has really gone from
            // there (e.g. after a tilt) does it change its mind. Small waves
            // used to make it give up mid-turn and swing another way.
            if (tank.waterDepth(wpX_, wpY_) < 0 || legTime_ > LEG_TIMEOUT) pickWaypoint(cruising_);
            else if (dist < ARRIVE_CRUISE && chainLeft_ > 1) {
                // Not done yet: carry straight on toward the next spot.
                chainLeft_--;
                cruising_ = true;
                pickWaypoint(true);
            } else if (dist < ARRIVE) {
                resting_ = true;
                restLeft_ = REST_MIN + frand(seed_) * (REST_MAX - REST_MIN);
            }
        }
    }
    // It turns before it moves: no swimming until it faces the way it chose.
    // Like a squid it swims head-first: its whole body rotates so the top of
    // its head points the way it is going (lean_ = rotation from upright,
    // + = clockwise). It rotates first, then moves. When it stops it stays at
    // whatever angle it was swimming, and turns from there to the next route.
    const bool going = canSwim && !resting_;
    // Asleep it slowly turns upside down (head to the floor); otherwise it
    // keeps its angle when it stops.
    const float leanWant = going ? std::remainder(PI_F / 2 - heading_, 2 * PI_F) : asleep_ ? PI_F : lean_;
    const bool aimed = std::fabs(std::remainder(leanWant - lean_, 2 * PI_F)) < 0.15f;
    // Once under way on a chain of swims it steers as it goes, without stopping to aim.
    const bool swim = going && (aimed || cruising_);
    if (going && !aimed) legTime_ = 0;   // rotating doesn't count against reaching it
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
        const float slow = chainLeft_ > 1 ? 1.0f : std::clamp(dist / SLOW_DIST, 0.35f, 1.0f);   // eases in only at the last stop
        const float target = swim ? SWIM_SPEED * slow : 0.0f;
        const float k = 1.0f - std::exp(-SWIM_EASE * dt);
        svx_ += (hx * target - svx_) * k; svy_ += (hy * target - svy_) * k;
    }

    // Keep its whole head under water: if it is shallower than its head
    // needs (it swam up, or the water level moved after a tilt), it stops
    // rising and sinks gently until the head is covered again.
    // Its own body pushes the water aside, so measuring at its centre found
    // "no water" and this never kicked in. Measure from just above its body
    // (along "up") instead: if that point is dry, the surface is closer than that.
    {
        const float probe = RADIUS + 6;
        const float d = tank.waterDepth(x_ + ux * probe, y_ + uy * probe);
        const float depth = d < 0 ? probe * 0.5f : probe + d;
        if (depth < HEAD_CLEAR) {
            const float rise = svx_ * ux + svy_ * uy;
            if (rise > 0) { svx_ -= ux * rise; svy_ -= uy * rise; }
            const float sink = SINK_SPEED * (1 - depth / HEAD_CLEAR) + 8;
            const float down = -(vx_ * ux + vy_ * uy);   // current speed downward
            if (down < sink) { vx_ -= ux * (sink - down) * std::min(1.0f, 4 * dt); vy_ -= uy * (sink - down) * std::min(1.0f, 4 * dt); }
        }
    }

    // Asleep: it sinks slowly down to the bottom and stays there.
    if (asleep_ && sub > 0.35f) {
        const float down = -(vx_ * ux + vy_ * uy);
        if (down < SLEEP_SINK) { vx_ -= ux * (SLEEP_SINK - down) * std::min(1.0f, 2 * dt); vy_ -= uy * (SLEEP_SINK - down) * std::min(1.0f, 2 * dt); }
        // ...and drifts along the floor toward the middle, so it sleeps centred
        // rather than tucked in a corner.
        const float fx = -uy, fy = ux;                                   // along the floor
        const float off = (x_ - GravityTank::W * 0.5f) * fx + (y_ - GravityTank::H * 0.5f) * fy;
        const float want = std::clamp(-off * 0.5f, -SLEEP_CENTER, SLEEP_CENTER);   // px/s, slows as it arrives
        const float along = vx_ * fx + vy_ * fy;
        const float k = (want - along) * std::min(1.0f, 2 * dt);
        vx_ += fx * k; vy_ += fy * k;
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
    // Rotate the body toward leanWant: smooth, eased, at most LEAN_RATE rad/s.
    {
        const float d = std::remainder(leanWant - lean_, 2 * PI_F);
        const float step = cruising_ && going ? std::min(std::fabs(d) * 3.0f, 1.1f) * dt   // steering while under way: gentle
                                               : asleep_ ? std::min(std::fabs(d) * 1.0f, SLEEP_ROLL_RATE) * dt   // drifting off: very slow roll
                                               : std::min(std::fabs(d) * 2.0f, LEAN_RATE) * dt;   // new route: slow, deliberate
        lean_ = std::remainder(lean_ + std::clamp(d, -step, step), 2 * PI_F);
        leanBusy_ = std::min(1.0f, std::fabs(d));
    }

    // Legs: a wave runs down them. Its phase is integrated (so changing speed
    // never makes it jump) and its size eases, so the motion stays smooth.
    // Swimming makes them work harder, in proportion to how fast it goes;
    // mid-turn they swirl a little more.
    {
        const float turning = leanBusy_;   // 1 while rotating to a new direction
        const float effort = std::min(1.0f, std::hypot(svx_, svy_) / SWIM_SPEED) * stroke_;
        float speed = 2.5f + 4.5f * effort + 2.5f * turning;     // rad/s
        float amp = 1.5f + 3.0f * effort + 1.5f * turning;       // art px at the tips
        if (asleep_) { speed = 0.8f; amp = 0.4f; }               // asleep: legs nearly still
        const float k = 1.0f - std::exp(-2.5f * dt);
        legSpeed_ += (speed - legSpeed_) * k;
        legAmp_ += (amp - legAmp_) * k;
        legPhase_ = std::fmod(legPhase_ + legSpeed_ * dt, TWO_PI * 64);
    }

    // ---- legs: 8 chains with weight and inertia ----
    // Roots sit on a ring under the head that turns with it (yaw). Each segment
    // keeps its momentum (so legs trail when it swims and sway when it stops),
    // is pulled gently toward hanging down-and-out from its root, and curls
    // with the travelling wave; then it is pinned to its segment length.
    {
        // Asleep it bobs gently up and down in the water, rocking a little.
        sleepBob_ += ((asleep_ || breakLeft_ > 0 ? 1.0f : 0.0f) - sleepBob_) * std::min(1.0f, dt);   // asleep or on a rest break
        const float bt = time_;
        const float lift = (0.5f - 0.5f * std::cos(bt * BOB_SPEED)) * BOB_PX * sleepBob_;   // up from the floor only
        bobX_ = ux * lift;
        bobY_ = uy * lift;
        rock_ = std::sin(bt * BOB_SPEED * 0.6f) * BOB_ROCK * sleepBob_;
        const float rot = upright_ + spin_ + lean_ + rock_, rc = std::cos(rot), rs = std::sin(rot);
        auto toScreen = [&](float bx, float by, float& sx, float& sy) {
            sx = x_ + bobX_ + rc * bx - rs * by; sy = y_ + bobY_ + rs * bx + rc * by;
        };
        const float yaw = 0;   // always faces the front
        const float wave = legAmp_ * 0.09f;
        for (int k = 0; k < LEGS; k++) {
            const float a = yaw + (k + 0.5f) * (2 * PI_F / LEGS);
            const float bx = RING_R * std::sin(a);
            legZ_[k] = std::cos(a);
            float px, py;
            toScreen(bx, RING_Y, px, py);
            if (!legsReady_) {   // start hanging straight down
                for (int i = 0; i <= SEGS; i++) {
                    float sx, sy; toScreen(bx, RING_Y + i * SEG, sx, sy);
                    leg_[k][i][0] = legPrev_[k][i][0] = sx; leg_[k][i][1] = legPrev_[k][i][1] = sy;
                }
            }
            leg_[k][0][0] = legPrev_[k][0][0] = px; leg_[k][0][1] = legPrev_[k][0][1] = py;
            const float spread = std::sin(a) * 0.55f;   // outer legs splay outward
            for (int i = 1; i <= SEGS; i++) {
                float* p = leg_[k][i];
                float* q = legPrev_[k][i];
                const float vx = (p[0] - q[0]) * 0.9f, vy = (p[1] - q[1]) * 0.9f;   // momentum, damped by water
                q[0] = p[0]; q[1] = p[1];
                p[0] += vx; p[1] += vy;
                // where this segment would like to point (body frame angle from straight down)
                const float f = i / float(SEGS);
                const float ang = spread * (0.6f + 0.4f * f) + std::sin(legPhase_ - i * 0.7f + k * 0.9f) * wave * f;
                const float dbx = std::sin(ang), dby = std::cos(ang);
                const float tx = leg_[k][i - 1][0] + (rc * dbx - rs * dby) * SEG;
                const float ty = leg_[k][i - 1][1] + (rs * dbx + rc * dby) * SEG;
                p[0] += (tx - p[0]) * 0.22f; p[1] += (ty - p[1]) * 0.22f;
                // pin to segment length
                const float ex = p[0] - leg_[k][i - 1][0], ey = p[1] - leg_[k][i - 1][1];
                const float el = std::max(std::hypot(ex, ey), 1e-3f);
                p[0] = leg_[k][i - 1][0] + ex / el * SEG; p[1] = leg_[k][i - 1][1] + ey / el * SEG;
            }
        }
        legsReady_ = true;
    }

    // ---- wake: a fading trail in the water behind it while it swims ----
    for (auto& w : wake_) if (w.life > 0) w.life -= dt;
    wakeTimer_ -= dt;
    const float spd = std::hypot(svx_, svy_);
    if (spd > 6 && wakeTimer_ <= 0) {
        wakeTimer_ = WAKE_EVERY;
        // just behind its leg tips (opposite the way it swims), with a little scatter
        const float bx = x_ - svx_ / spd * WAKE_BACK + (frand(seed_) - 0.5f) * 8;
        const float by = y_ - svy_ / spd * WAKE_BACK + (frand(seed_) - 0.5f) * 8;
        if (tank.waterDepth(bx, by) > 2) {
            Wake& w = wake_[wakeNext_];
            wakeNext_ = (wakeNext_ + 1) % WAKE_N;
            w = {bx, by, WAKE_LIFE, std::min(1.0f, spd / SWIM_SPEED)};
        }
    }

    upX_ = ux; upY_ = uy;               // for drawing the Zzz
    // Shaken (and dazed after): it swells up a little, like a button popping
    // on hover, with X eyes; it eases back to normal size once it recovers.
    shaken_ = shaking_ || calm_ < DAZED;
    xEyes_ = shaking_ || calm_ < DAZED + X_EYES_EXTRA;   // X eyes linger a bit past the daze
    {
        const float target = shaken_ ? POP_SCALE : 1.0f;
        pop_ += (target - pop_) * (1.0f - std::exp(-(shaken_ ? 10.0f : 1.5f) * dt));   // snaps up, settles down
    }
    // Asleep: z's are released one after another and each floats up on its
    // own (against gravity, like a bubble, swaying a little and growing), then
    // fades out as it reaches the surface. Each keeps its own position, so a
    // tilt only changes which way they drift; they never bunch up.
    zzzTimer_ -= dt;
    if (asleep_ && sleepTime_ > 1.5f && zzzTimer_ <= 0) {
        zzzTimer_ = ZZZ_EVERY;
        for (auto& z : zzz_) {
            if (z.alive) continue;
            const float sx = x_ + ux * (RADIUS + 4) - uy * 8, sy = y_ + uy * (RADIUS + 4) + ux * 8;   // just above it
            z = {sx, sy, 0, 1, frand(seed_) * TWO_PI, true};
            break;
        }
    }
    for (auto& z : zzz_) {
        if (!z.alive) continue;
        z.age += dt;
        const float sway = std::cos(z.age * 1.8f + z.phase) * 6.0f;   // side-to-side drift speed
        z.x += (ux * ZZZ_SPEED - uy * sway) * dt;
        z.y += (uy * ZZZ_SPEED + ux * sway) * dt;
        // fade out over the last stretch below the surface; gone once in air
        const float depth = tank.waterDepth(z.x, z.y);
        const float target = depth < 0 ? 0.0f : std::clamp(depth / 14.0f, 0.0f, 1.0f);
        z.alpha = std::min(z.alpha, target + 0.02f);
        if (z.alpha <= 0.03f || z.age > 30) z.alive = false;
        if (!asleep_) z.alpha -= dt * 1.5f;   // woken up: any left fade away quickly
    }
    sleepTime_ = asleep_ ? sleepTime_ + dt : 0.0f;

    tank.setObstacle(x_, y_, RADIUS);   // the water flows around it
}

void Octopus::draw(Canvas& c) const
{
    // Drawn as a small 3D model: a shaded dome of a head, two eyes on its
    // surface, and 8 legs around a ring underneath. Turning rotates the model
    // (yaw), so the eyes slide round the head and the leg ring turns; legs
    // behind the head are drawn first and darker, those in front last.
    const float rot = upright_ + spin_ + lean_ + rock_, rc = std::cos(rot), rs = std::sin(rot);
    const float yaw = 0;   // always faces the front: both eyes on us

    const float ocx = x_ + bobX_, ocy = y_ + bobY_;   // centre the swelling is around
    auto drawLeg = [&](int k) {
        const float z = legZ_[k];                        // -1 behind .. 1 in front
        const Color base = z < 0 ? blend(SKIN, SKIN_DARK, static_cast<uint8_t>(-z * 150)) : SKIN;
        for (int i = 0; i < SEGS; i++) {
            const float* a = leg_[k][i];
            const float* b = leg_[k][i + 1];
            for (int s = 0; s < 3; s++) {               // a few dots per segment, tapering
                const float t = s / 3.0f, f = (i + t) / SEGS;
                const float qx = a[0] + (b[0] - a[0]) * t, qy = a[1] + (b[1] - a[1]) * t;
                const float px = ocx + (qx - ocx) * pop_, py = ocy + (qy - ocy) * pop_;   // swollen when shaken
                const float r = (3.6f - 2.4f * f) * pop_;
                if (!c.overlaps(py - r, py + r)) continue;
                c.fillCircle(px, py, r, base);
                if (z > -0.2f) c.fillCircle(px - r * 0.3f, py - r * 0.3f, r * 0.45f, blend(base, SKIN_LIGHT, 120));
            }
        }
    };
    // Wake first, so it sits behind the octopus.
    for (const Wake& w : wake_) {
        if (w.life <= 0) continue;
        const float age = 1 - w.life / WAKE_LIFE;              // 0 new .. 1 gone
        const float r = 2.5f + 5.0f * age;                     // spreads as it fades
        if (!c.overlaps(w.y - r, w.y + r)) continue;
        c.fillCircle(w.x, w.y, r, WAKE, static_cast<uint8_t>((1 - age) * (1 - age) * 90 * w.strength));
    }

    for (int k = 0; k < LEGS; k++) if (legZ_[k] < 0) drawLeg(k);

    // Head: a shaded ellipsoid, plus eyes on its surface.
    const float hcx = x_ + bobX_ - rs * MANTLE_Y * pop_, hcy = y_ + bobY_ + rc * MANTLE_Y * pop_;   // head centre on screen
    const float ext = (MANTLE_RY + 2) * pop_;
    const float invPop = 1.0f / pop_;
    const int x0 = std::max(static_cast<int>(hcx - ext) & ~1, 0), x1 = std::min(static_cast<int>(hcx + ext) + 2, c.width);
    const int y0 = std::max(static_cast<int>(hcy - ext) & ~1, c.y0 & ~1), y1 = std::min(static_cast<int>(hcy + ext) + 2, c.y1());
    struct Eye { float x, y, rx, ry, px; bool on; };
    Eye eyes[2];
    for (int e = 0; e < 2; e++) {
        const float a = yaw + (e ? EYE_ANGLE : -EYE_ANGLE);   // around the head, 0 = toward us
        const float z = std::cos(a);
        const float ny = (EYE_Y - MANTLE_Y) / MANTLE_RY;       // height on the dome
        const float ring = std::sqrt(std::max(0.0f, 1 - ny * ny));
        eyes[e] = {MANTLE_RX * ring * std::sin(a), EYE_Y - MANTLE_Y, 3.6f * std::max(z, 0.0f) + 0.6f, 4.0f,
                   std::sin(yaw) * 1.4f, z > 0.15f};
    }
    for (int y = y0; y < y1; y += 2)
        for (int x = x0; x < x1; x += 2) {
            const float dx = x + 1 - hcx, dy = y + 1 - hcy;
            const float bx = (rc * dx + rs * dy) * invPop, by = (-rs * dx + rc * dy) * invPop;   // body frame, head centred
            const float nx = bx / MANTLE_RX, ny = by / MANTLE_RY;
            // a slightly pointed top and a flatter bottom where the legs join
            const float d = nx * nx + ny * ny * (ny > 0 ? 1.35f : 1.0f);
            if (d >= 1) continue;
            const float nz = std::sqrt(1 - d);
            const float lit = std::clamp(nx * LX + ny * LY + nz * LZ, 0.0f, 1.0f);
            Color col = lit > 0.5f ? blend(SKIN, SKIN_LIGHT, static_cast<uint8_t>((lit - 0.5f) * 2 * 255))
                                   : blend(SKIN_DARK, SKIN, static_cast<uint8_t>(lit * 2 * 255));
            if (d > 0.86f) col = blend(col, SKIN_DARK, 150);   // soft outline
            for (const Eye& e : eyes) {
                if (!e.on) continue;
                const float ex = (bx - e.x) / e.rx, ey = (by - e.y) / e.ry;
                const float ed = ex * ex + ey * ey;
                if (ed < 1 && (asleep_ || xEyes_)) {
                    // asleep or shaken: an X for each eye
                    if (std::fabs(ex - ey) < 0.3f || std::fabs(ex + ey) < 0.3f) col = PUPIL;
                } else if (ed < 1) {
                    col = ed > 0.7f ? SKIN_DARK : EYE_WHITE;
                    const float px = (bx - e.x - e.px) / (e.rx * 0.55f), py = (by - e.y - 0.5f) / (e.ry * 0.55f);
                    if (px * px + py * py < 1) col = PUPIL;
                }
            }
            c.fillRect(x, y, 2, 2, col);
        }

    for (int k = 0; k < LEGS; k++) if (legZ_[k] >= 0) drawLeg(k);

    // z's floating up while it sleeps (each moves on its own; see update)
    for (const auto& z : zzz_) {
        if (!z.alive) continue;
        const Color col = blend(rgb(50, 95, 175), ZZZ, static_cast<uint8_t>(std::clamp(z.alpha, 0.0f, 1.0f) * 255));
        // Drawn from the 5x7 'Z' pattern at any size, so it grows smoothly
        // (the font only has whole sizes), centred on the z's position.
        static constexpr uint8_t ZGLYPH[7] = {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F};
        const float s = ZZZ_SMALL + (ZZZ_BIG - ZZZ_SMALL) * std::min(1.0f, z.age / ZZZ_GROW);
        const float ox = z.x - 2.5f * s, oy = z.y - 3.5f * s;
        const int px = std::max(1, static_cast<int>(std::ceil(s)));
        for (int r = 0; r < 7; r++)
            for (int k = 0; k < 5; k++)
                if (ZGLYPH[r] & (0x10 >> k))
                    c.fillRect(static_cast<int>(ox + k * s), static_cast<int>(oy + r * s), px, px, col);
    }
}
