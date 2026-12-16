#include "fish.hpp"
#include "octopus_sprite.hpp"

#include <algorithm>
#include <cmath>
#include "esp_log.h"

using namespace gfx;

namespace {
constexpr float PI = 3.14159265f;
constexpr float LENGTH = 58.0f;     // body length (px)
constexpr float HEIGHT = 32.0f;     // body height (px)
constexpr float MAX_ACCEL = 70.0f;  // steering force limit (px/s^2)
constexpr float TURN_RATE = 3.5f;   // facing units per second (full turn ~0.6 s)
constexpr float EYE_R = 6.5f;
constexpr float FACE_EASE = 5.0f;   // how fast expressions blend (1/s)
constexpr float BLINK_TIME = 0.16f;

constexpr Color BODY    = rgb(255, 138, 36);
constexpr Color BELLY   = rgb(255, 206, 130);
constexpr Color STRIPE  = rgb(255, 250, 240);
constexpr Color FIN     = rgb(255, 104, 24);
constexpr Color OUTLINE = rgb(150, 60, 10);
constexpr Color EYE_W   = rgb(255, 255, 255);
constexpr Color PUPIL   = rgb(20, 20, 30);
constexpr Color MOUTH_IN= rgb(200, 60, 70);
constexpr Color BLUSH   = rgb(255, 90, 120);

// Frame-rate independent exponential easing.
inline float ease(float cur, float target, float rate, float dt)
{
    return cur + (target - cur) * (1.0f - std::exp(-rate * dt));
}
}  // namespace

float Vec2::length() const { return std::sqrt(x * x + y * y); }

const char* toString(FishAction a)
{
    switch (a) {
        case FishAction::None:         return "NONE";
        case FishAction::Dash:         return "DASH";
        case FishAction::BubbleBurst:  return "BUBBLES";
        case FishAction::LookAtViewer: return "LOOK";
        case FishAction::Wiggle:       return "WIGGLE";
        case FishAction::Approach:     return "APPROACH";
    }
    return "?";
}

void Fish::doAction(FishAction a, Rng& rng)
{
    switch (a) {
        case FishAction::None:
            break;
        case FishAction::Dash: {
            // Pick a point on the far side of the tank.
            float side = pos_.x < (bounds_.left + bounds_.right) * 0.5f ? 1.0f : -1.0f;
            float x = side > 0 ? rng.range(bounds_.right - 60, bounds_.right) : rng.range(bounds_.left, bounds_.left + 60);
            target_ = {x, rng.range(bounds_.top, bounds_.bottom)};
            cruise_ = rng.range(110.0f, 140.0f);
            goalTimer_ = 2.5f;
            break;
        }
        case FishAction::BubbleBurst:
            burstLeft_ = rng.range(3, 5);
            burstTimer_ = 0;
            break;
        case FishAction::LookAtViewer:
            target_ = pos_;
            cruise_ = 0;
            goalTimer_ = 2.5f;
            gazeOverride_ = 2.5f;
            break;
        case FishAction::Wiggle:
            target_ = pos_;
            cruise_ = 0;
            goalTimer_ = 1.4f;
            wiggle_ = 1.4f;
            break;
        case FishAction::Approach:
            target_ = {(bounds_.left + bounds_.right) * 0.5f + rng.range(-20.0f, 20.0f),
                       (bounds_.top + bounds_.bottom) * 0.5f};
            cruise_ = 55.0f;
            goalTimer_ = 5.0f;
            gazeOverride_ = 5.0f;
            break;
    }
}

void Fish::init(const Bounds& bounds, Rng& rng)
{
    bounds_ = bounds;
    pos_ = {(bounds.left + bounds.right) * 0.5f, (bounds.top + bounds.bottom) * 0.5f};
    vel_ = {0, 0};
    blinkTimer_ = rng.range(1.0f, 4.0f);
    pickNewGoal(rng);
}

void Fish::setExpression(Expression e)
{
    if (e == expr_) return;
    expr_ = e;
    emoteTimer_ = 0.15f;   // react with an emote shortly after the change
    if (e == Expression::Sleeping || e == Expression::Sleepy) {
        goalTimer_ = 0;    // re-plan movement immediately (drift down / slow down)
        wiggle_ = 0;
        burstLeft_ = 0;
    }
}

void Fish::pickNewGoal(Rng& rng)
{
    const MotionProfile& m = motionFor(expr_);

    if (expr_ == Expression::Sleeping) {
        // Drift down (with gravity) and rest near the bottom of the water.
        Vec2 down = tank_ ? Vec2{-tank_->upX(), -tank_->upY()} : Vec2{0, 1};
        Vec2 t = pos_;
        for (int i = 0; i < 40 && inWater(t + down * 6.0f, 30.0f); i++) t = t + down * 6.0f;
        target_ = t;
        cruise_ = 10.0f;
        goalTimer_ = rng.range(6.0f, 12.0f);
        return;
    }
    if (rng.chance(m.pauseChance)) {
        target_ = pos_;
        cruise_ = 0;
        goalTimer_ = rng.range(1.0f, 3.5f);
        return;
    }
    for (int tries = 0; tries < 16; ++tries) {
        Vec2 t{rng.range(bounds_.left, bounds_.right), rng.range(bounds_.top, bounds_.bottom)};
        if ((t - pos_).length() > 60.0f && inWater(t, 32.0f)) { target_ = t; break; }
    }
    float base = rng.chance(0.15f) ? rng.range(80.0f, 110.0f) : rng.range(25.0f, 55.0f);
    cruise_ = base * m.speedScale;
    goalTimer_ = rng.range(3.0f, 8.0f);
}

Vec2 Fish::mouth() const
{
    // Top of the head, rotated with the body.
    const float lx = (facing_ > 0 ? 1.0f : -1.0f) * 26.0f, ly = -24.0f + bob_;
    const float r = upright_ + spin_, c = std::cos(r), s = std::sin(r);
    return {pos_.x + c * lx - s * ly, pos_.y + s * lx + c * ly};
}

void Fish::update(float dt, Rng& rng)
{
    const MotionProfile& m = motionFor(expr_);

    // ---- being shaken: a free body floating in a tank you're holding ----
    // In the tank's frame, shaking the tank by `a` pushes everything inside by -a
    // (inertia). The octopus is not tied to anything: it keeps the velocity the
    // push gave it, slowed only by water drag, and bounces off the glass. A push
    // that isn't through its centre twists it, so it tumbles. Back-and-forth
    // shaking mostly cancels out (it stays put and flips around); one jerk then
    // a stop sends it gliding. It only swims again once it has come to rest.
    const float puffTarget = shakeIntensity_ > 0 ? std::clamp((shakeIntensity_ - 0.5f) / 0.8f, 0.4f, 1.0f) : 0.0f;
    puff_ += (puffTarget - puff_) * (1.0f - std::exp(-(puffTarget > puff_ ? 12.0f : 1.5f) * dt));  // fast up, slow down
    if (shakeIntensity_ > 0 && !tossed_) { tossed_ = true; ESP_LOGD("fish", "tossed"); }
    if (tossed_) {
        constexpr float PX_PER_G = 700.0f;   // how far a 1 g push throws it (exaggerated for fun)
        constexpr float DRAG = 1.1f;         // water: velocity halves in ~0.6 s
        constexpr float SPIN_GAIN = 0.035f, SPIN_DRAG = 1.3f;
        const Vec2 a = shakeAccel_ * -PX_PER_G;
        vel_ = (vel_ + a * dt) * std::exp(-DRAG * dt);
        // Head-heavy body: the push acts off-centre along its "up" axis -> torque.
        const float torque = std::sin(spin_) * a.y + std::cos(spin_) * a.x;
        spinVel_ = (spinVel_ + torque * SPIN_GAIN * dt) * std::exp(-SPIN_DRAG * dt);
        // After the shaking stops it stays dazed for a moment, then swims
        // itself the right way up even while still drifting: a soft spring
        // toward upright (the short way round) that eases in and overshoots
        // a little, so it looks like effort rather than a snap.
        calm_ = shakeIntensity_ > 0 ? 0.0f : calm_ + dt;
        constexpr float DAZED = 0.9f, EASE_IN = 0.8f;
        if (calm_ > DAZED) {
            constexpr float RIGHT_K = 7.0f, RIGHT_DAMP = 3.5f;
            const float k = std::min((calm_ - DAZED) / EASE_IN, 1.0f);
            spin_ = std::remainder(spin_, 6.2831853f);
            spinVel_ += k * (-RIGHT_K * spin_ - RIGHT_DAMP * spinVel_) * dt;
        }
        spin_ += spinVel_ * dt;
        if (shakeIntensity_ <= 0 && vel_.length() < 18.0f && std::fabs(spinVel_) < 0.6f) {
            tossed_ = false;          // settled: right itself and swim on from here
            pickNewGoal(rng);
        }
    } else {
        // Right itself (the short way round) when not being thrown about.
        spin_ = std::remainder(spin_, 6.2831853f);
        spin_ *= std::exp(-1.5f * dt);
        spinVel_ = 0;
    }

    // ---- gravity: it lives in the water, wherever gravity has put the water ----
    if (tank_) {
        const float ux = tank_->upX(), uy = tank_->upY();
        // Stay oriented to the water's "up" (eases round the short way).
        upright_ += std::remainder(tank_->upAngle() - upright_, 6.2831853f) * (1.0f - std::exp(-3.0f * dt));
        // It lives in the water and can't swim out of it: if less than half of
        // the ring around its body is in water, it can't push upward any more and
        // sinks back with gravity. If the water pours away from it, it falls with
        // gravity until it lands in water again.
        const float sub = tank_->submerged(pos_.x, pos_.y, 30.0f);
        if (sub < 0.5f) {
            const float out = vel_.x * ux + vel_.y * uy;
            if (out > 0) vel_ = vel_ - Vec2{ux, uy} * out;
            vel_ = vel_ + Vec2{-ux, -uy} * ((sub < 0.15f ? 700.0f : 250.0f) * dt);
            if (sub < 0.15f) tossed_ = true;   // properly out of the water: falling
        }
        // Moving water carries it (a falling sheet, a slosh, a crash).
        float fx, fy;
        if (tank_->flowAt(pos_.x, pos_.y, 40.0f, fx, fy)) {
            const Vec2 flow{fx, fy};
            if ((flow - vel_).length() > 120.0f) tossed_ = true;   // swept away
            if (tossed_) vel_ = vel_ + (flow - vel_) * (1.0f - std::exp(-4.0f * dt));
        }
        // Swimming target drifted out of the water (gravity changed): choose again.
        if (!tossed_ && !inWater(target_, 20.0f)) goalTimer_ = 0;
    }

    // ---- locomotion ----
    goalTimer_ -= dt;
    Vec2 toTarget = target_ - pos_;
    float dist = toTarget.length();
    if (goalTimer_ <= 0 || (cruise_ > 0 && dist < 8.0f && expr_ != Expression::Sleeping)) pickNewGoal(rng);

    float desiredSpeed = cruise_ * std::min(1.0f, dist / 50.0f);
    desiredSpeed *= 0.35f + 0.65f * std::fabs(facing_);   // brake while turning
    Vec2 desired = dist > 0.01f ? toTarget * (desiredSpeed / dist) : Vec2{};

    // While tossed it's helpless: physics above moves it, no swimming.
    if (tossed_) {
        target_ = pos_;
        goalTimer_ = 1.0f;
    } else {
        Vec2 steer = desired - vel_;
        float s = steer.length(), maxS = MAX_ACCEL * dt;
        if (s > maxS) steer = steer * (maxS / s);
        vel_ = vel_ + steer;
    }
    pos_ = pos_ + vel_ * dt;
    // Glass walls: bounce (losing some energy) and pick up a bit of spin.
    constexpr float BOUNCE = 0.55f;
    if (pos_.x < bounds_.left || pos_.x > bounds_.right) {
        pos_.x = std::clamp(pos_.x, bounds_.left, bounds_.right);
        if (tossed_) { spinVel_ += vel_.y * 0.02f * (vel_.x > 0 ? 1 : -1); vel_.x = -vel_.x * BOUNCE; }
        else vel_.x = 0;
    }
    if (pos_.y < bounds_.top || pos_.y > bounds_.bottom) {
        pos_.y = std::clamp(pos_.y, bounds_.top, bounds_.bottom);
        if (tossed_) { spinVel_ -= vel_.x * 0.02f * (vel_.y > 0 ? 1 : -1); vel_.y = -vel_.y * BOUNCE; }
        else vel_.y = 0;
    }

    const float localVx = vel_.x * std::cos(upright_) + vel_.y * std::sin(upright_);   // along its own "right"
    if (tossed_) {}   // keep facing while tumbling
    else if (localVx > 6.0f) facingTarget_ = 1;
    else if (localVx < -6.0f) facingTarget_ = -1;
    facing_ += std::clamp(facingTarget_ - facing_, -TURN_RATE * dt, TURN_RATE * dt);

    float spd = vel_.length();
    const bool wiggling = wiggle_ > 0;
    if (wiggling) wiggle_ -= dt;
    const float wiggleBoost = wiggling ? 3.0f : 1.0f;
    tailPhase_ += dt * (5.0f + spd * 0.12f) * m.tailScale * wiggleBoost;
    finPhase_ += dt * (6.0f + spd * 0.05f) * m.tailScale * wiggleBoost;
    bobPhase_ += dt * 1.8f * (0.6f + 0.4f * m.tailScale) * (wiggling ? 4.0f : 1.0f);
    bob_ = std::sin(bobPhase_) * 1.5f * m.bobScale * (wiggling ? 2.0f : 1.0f);

    // Ambient bubbles, plus bursts requested by the behaviour system.
    bubbleTimer_ -= dt;
    if (bubbleTimer_ <= 0 && expr_ != Expression::Sleeping) {
        bubbleFlag_ = true;
        bubbleTimer_ = rng.range(6.0f, 15.0f);
    }
    if (burstLeft_ > 0 && (burstTimer_ -= dt) <= 0) {
        bubbleFlag_ = true;
        burstLeft_--;
        burstTimer_ = rng.range(0.12f, 0.25f);
    }
    if (gazeOverride_ > 0) gazeOverride_ -= dt;

    updateFace(dt, rng);
    emotes_.update(dt);
}

void Fish::updateFace(float dt, Rng& rng)
{
    // Ease every face parameter toward the active expression.
    const FaceParams& t = faceFor(expr_);
    face_.upperLid   = ease(face_.upperLid,   t.upperLid,   FACE_EASE, dt);
    face_.lowerLid   = ease(face_.lowerLid,   t.lowerLid,   FACE_EASE, dt);
    face_.pupil      = ease(face_.pupil,      t.pupil,      FACE_EASE, dt);
    face_.mouthCurve = ease(face_.mouthCurve, t.mouthCurve, FACE_EASE, dt);
    face_.mouthOpen  = ease(face_.mouthOpen,  t.mouthOpen,  FACE_EASE, dt);
    face_.blush      = ease(face_.blush,      t.blush,      FACE_EASE * 0.5f, dt);
    face_.brow       = ease(face_.brow,       t.brow,       FACE_EASE, dt);

    const bool asleep = expr_ == Expression::Sleeping;

    // ---- blinking: random interval, 20% chance of a double blink ----
    if (blinkT_ >= 0) {
        blinkT_ += dt;
        blink_ = std::sin(std::min(1.0f, blinkT_ / BLINK_TIME) * PI);
        if (blinkT_ >= BLINK_TIME) {
            blinkT_ = -1;
            blink_ = 0;
            if (doubleBlink_) { doubleBlink_ = false; blinkTimer_ = 0.08f; }
        }
    } else if (!asleep && (blinkTimer_ -= dt) <= 0) {
        blinkT_ = 0;
        doubleBlink_ = rng.chance(0.2f);
        // Sleepy/bored fish blink more often (heavier eyelids).
        float tired = (expr_ == Expression::Sleepy || expr_ == Expression::Bored) ? 0.5f : 1.0f;
        blinkTimer_ = rng.range(1.5f, 5.5f) * tired;
    }

    // ---- gaze: saccades to random points; curious fish look around more ----
    if ((gazeTimer_ -= dt) <= 0) {
        float r = rng.uniform();
        if (r < 0.45f)      { gazeTX_ = 1;  gazeTY_ = 0; }                       // ahead
        else if (r < 0.65f) { gazeTX_ = 0;  gazeTY_ = 0; }                       // at the viewer
        else                { gazeTX_ = rng.range(-1.0f, 1.0f); gazeTY_ = rng.range(-1.0f, 1.0f); }
        gazeTimer_ = (expr_ == Expression::Curious) ? rng.range(0.4f, 1.2f) : rng.range(1.2f, 4.0f);
    }
    if (gazeOverride_ > 0) { gazeTX_ = 0; gazeTY_ = 0; }   // looking out at the viewer
    else if (vel_.length() > 40.0f) { gazeTX_ = 1; gazeTY_ = std::clamp(vel_.y / 40.0f, -1.0f, 1.0f); }  // look where you're going
    gazeX_ = ease(gazeX_, gazeTX_, 18.0f, dt);   // saccades are fast
    gazeY_ = ease(gazeY_, gazeTY_, 18.0f, dt);

    // ---- yawning when sleepy or bored ----
    if (yawnT_ >= 0) {
        yawnT_ += dt;
        yawn_ = std::sin(std::min(1.0f, yawnT_ / 1.4f) * PI);
        if (yawnT_ >= 1.4f) { yawnT_ = -1; yawn_ = 0; }
    } else if ((expr_ == Expression::Sleepy || expr_ == Expression::Bored) && (yawnTimer_ -= dt) <= 0) {
        yawnT_ = 0;
        yawnFlag_ = true;   // lets the app sync the yawn sound with the animation
        yawnTimer_ = rng.range(5.0f, 12.0f);
    }

    // ---- emotes ----
    if ((emoteTimer_ -= dt) <= 0) {
        Vec2 head{pos_.x + facing_ * LENGTH * 0.25f, pos_.y - HEIGHT * 0.7f};
        switch (expr_) {
            case Expression::Happy:     emotes_.spawn(EmoteType::Heart, head.x, head.y);    emoteTimer_ = rng.range(3.0f, 6.0f); break;
            case Expression::Excited:   emotes_.spawn(rng.chance(0.5f) ? EmoteType::Heart : EmoteType::Exclaim, head.x, head.y);
                                        emoteTimer_ = rng.range(0.8f, 2.0f); break;
            case Expression::Curious:   emotes_.spawn(EmoteType::Question, head.x, head.y); emoteTimer_ = rng.range(4.0f, 8.0f); break;
            case Expression::Surprised: emotes_.spawn(EmoteType::Exclaim, head.x, head.y);  emoteTimer_ = 99.0f; break;  // once
            case Expression::Sleeping:  emotes_.spawn(EmoteType::Z, head.x, head.y);        emoteTimer_ = rng.range(1.3f, 2.0f); break;
            default:                    emoteTimer_ = 1.0f; break;
        }
    }
}

void Fish::drawEye(Canvas& c, float ex, float ey, float sx) const
{
    const float R = EYE_R;
    const float lid = std::min(1.0f, std::max(face_.upperLid, blink_));

    if (lid > 0.92f) {
        // Closed: body-colored eye with a lash line. Curves down when sleeping (peaceful),
        // up ("^") when it's a happy squint.
        c.fillCircle(ex, ey, R, BODY);
        float curve = (expr_ == Expression::Happy || expr_ == Expression::Excited) ? -2.0f : 1.5f;
        for (int i = -5; i <= 5; ++i) {
            float k = i / 5.0f;
            c.fillCircle(ex + i * 1.1f, ey + 1 + curve * (1 - k * k), 0.9f, OUTLINE);
        }
        return;
    }

    c.fillCircle(ex, ey, R + 1.0f, OUTLINE);
    c.fillCircle(ex, ey, R, EYE_W);

    // Pupil follows gaze. gazeX is "forward", so it is multiplied by facing.
    float pr = 3.4f * face_.pupil;
    float px = ex + gazeX_ * (R - pr - 0.5f) * (sx > 0 ? 1.0f : -1.0f);
    float py = ey + gazeY_ * (R - pr - 0.5f);
    c.fillCircle(px, py, pr, PUPIL);
    c.fillCircle(px - pr * 0.35f, py - pr * 0.4f, std::max(1.0f, pr * 0.32f), EYE_W);   // catch-light
    if (face_.pupil > 1.2f)                                                             // extra sparkle when excited
        c.fillCircle(px + pr * 0.35f, py + pr * 0.35f, 0.9f, EYE_W);

    // Upper lid covers from the top; lower lid pushes up for "smiling eyes".
    if (lid > 0.02f) {
        float lidY = ey - R - 1 + (2 * R + 2) * lid;
        c.fillEllipseRows(ex, ey, R + 1.0f, R + 1.0f, ey - R - 2, lidY, BODY);
        c.hspan((int)(ex - R * 0.9f), (int)(ex + R * 0.9f), (int)lidY, OUTLINE);
    }
    if (face_.lowerLid > 0.02f) {
        float lowY = ey + R + 1 - (2 * R) * face_.lowerLid * 0.6f;
        c.fillEllipseRows(ex, ey, R + 1.0f, R + 1.0f, lowY, ey + R + 2, BODY);
    }

    // Brow: raised for curious/surprised.
    if (face_.brow > 0.15f) {
        float by = ey - R - 2.5f - 3.0f * face_.brow;
        uint8_t a = (uint8_t)std::min(255.0f, face_.brow * 300.0f);
        c.fillEllipse(ex - 0.5f * sx, by, 4.5f, 1.2f, OUTLINE, a);
    }
}

void Fish::drawMouth(Canvas& c, float mx, float my, float sx) const
{
    float open = std::max(face_.mouthOpen, yawn_);
    if (open > 0.12f) {
        float rx = 1.6f + 2.2f * open, ry = 1.2f + 3.2f * open;
        c.fillEllipse(mx - sx * rx * 0.6f, my, rx, ry, OUTLINE);
        c.fillEllipse(mx - sx * rx * 0.6f, my + ry * 0.3f, rx * 0.6f, ry * 0.5f, MOUTH_IN);
        return;
    }
    // Side-profile smile/frown: starts at the tip and curls up (smile) or down (frown) going back.
    for (int i = 0; i <= 6; ++i) {
        float k = i / 6.0f;
        float u = -k * 7.0f;
        float v = -face_.mouthCurve * 3.0f * k * k;
        c.fillCircle(mx + u * sx, my + v, 0.85f, OUTLINE);
    }
}

void Fish::draw(Canvas& c) const
{
    // The user's pixel-art octopus. Steps:
    //  1) copy the art into a scratch sprite and paint the face on (so the face
    //     rotates with the body),
    //  2) draw it scaled (2 px per art pixel, up to ~2.7 when puffed up),
    //     mirrored when swimming right, and rotated by spin_ when tumbling.
    // Output is laid out in 2x2 cells so it stays on the scene's pixel grid;
    // each cell samples the nearest art pixel through the inverse transform.
    namespace os = octopus_sprite;
    static uint16_t art[os::W * os::H];   // only the render task draws
    std::copy(os::PIXELS, os::PIXELS + os::W * os::H, art);
    auto put = [&](int gx, int gy, Color col) { art[gy * os::W + gx] = col; };
    const Color INK = rgb(24, 22, 52);
    if (expr_ == Expression::Sleeping) {
        put(12, 14, INK); put(13, 14, INK);                 // closed eye: a line
    } else if (expr_ == Expression::Surprised || puff_ > 0.25f) {
        put(13, 12, INK); put(13, 13, INK); put(13, 14, INK); // wide eye
        put(16, 15, INK);                                    // little "o"
    } else {
        put(13, 13, INK); put(13, 14, INK);                 // open eye
        put(15, 14, INK); put(16, 15, INK); put(17, 15, INK); put(18, 14, INK); // smile
    }

    const float scale = 2.0f + 0.7f * puff_;
    // Gentle bob along its own up/down axis.
    const float cx = pos_.x - std::sin(upright_) * bob_, cy = pos_.y + std::cos(upright_) * bob_;
    const float radius = 0.5f * scale * std::sqrt(float(os::W * os::W + os::H * os::H)) + 2;
    const int x0 = static_cast<int>(cx - radius) & ~1, x1 = static_cast<int>(cx + radius);
    const int y0 = std::max(static_cast<int>(cy - radius) & ~1, c.y0 & ~1);
    const int y1 = std::min(static_cast<int>(cy + radius), c.y1());
    if (y0 >= y1) return;
    const bool mirror = facing_ > 0;
    const float rot = upright_ + spin_;
    const float cs = std::cos(rot) / scale, sn = std::sin(rot) / scale;
    for (int y = y0; y < y1; y += 2) {
        for (int x = x0; x < x1; x += 2) {
            const float dx = x + 1 - cx, dy = y + 1 - cy;   // cell centre
            const float u = cs * dx + sn * dy + os::W * 0.5f;
            const float v = -sn * dx + cs * dy + os::H * 0.5f;
            if (u < 0 || v < 0 || u >= os::W || v >= os::H) continue;
            int gx = static_cast<int>(u);
            if (mirror) gx = os::W - 1 - gx;
            const uint16_t p = art[static_cast<int>(v) * os::W + gx];
            if (p != os::TRANSPARENT) c.fillRect(x, y, 2, 2, p);
        }
    }
}
