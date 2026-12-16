#pragma once
// The fish: steering-based locomotion, procedural body, expressive face.
//
// Movement uses steering behaviours (Reynolds): the fish accelerates towards a
// desired velocity with a limited force. Goals are picked at random intervals,
// with pauses and dashes, so the path never loops.
//
// The face is parameter-driven (see expression.hpp): the current FaceParams
// ease toward the active expression's target every frame. Blinks, gaze shifts
// and yawns are layered on top as independent, randomly timed "micro actions".
#include "aquarium.hpp"
#include "gravity_tank.hpp"
#include "emotes.hpp"
#include "expression.hpp"
#include "gfx.hpp"
#include "rng.hpp"

struct Vec2 {
    float x = 0, y = 0;
    Vec2 operator+(Vec2 o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(Vec2 o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(float k) const { return {x * k, y * k}; }
    float length() const;
};

// One-shot actions the behaviour system can request. They temporarily override
// goal selection / animation and then hand control back to normal wandering.
enum class FishAction : uint8_t {
    None,
    Dash,          // sudden burst of speed to a far point
    BubbleBurst,   // blow a few bubbles in a row
    LookAtViewer,  // stop and look out of the screen
    Wiggle,        // happy shimmy in place
    Approach,      // swim to the front-center and look at the viewer
};
const char* toString(FishAction a);

class Fish {
public:
    void init(const Bounds& bounds, Rng& rng);
    void update(float dt, Rng& rng);
    void draw(gfx::Canvas& c) const;
    void drawEmotes(gfx::Canvas& c) const { emotes_.draw(c); }

    // Being shaken in the hand: accel = device acceleration in screen
    // directions (g, +x right, +y down), intensity = motion::shakeLevel() (0 = no real shake).
    void setShake(Vec2 accel, float intensity) { shakeAccel_ = accel; shakeIntensity_ = intensity; }
    // The tank whose water it lives in (gravity direction, where the water is).
    void setTank(const GravityTank* t) { tank_ = t; }
    void setExpression(Expression e);
    void doAction(FishAction a, Rng& rng);
    Expression expression() const { return expr_; }

    Vec2 position() const { return pos_; }
    Vec2 mouth() const;
    float speed() const { return vel_.length(); }
    bool wantsBubble() { bool b = bubbleFlag_; bubbleFlag_ = false; return b; }
    bool yawnStarted() { bool y = yawnFlag_; yawnFlag_ = false; return y; }
    // Keep the fish submerged when the water surface tilts/sloshes.
    void keepBelow(float yMin)
    {
        if (pos_.y < yMin) {
            pos_.y = yMin;
            if (vel_.y < 0) vel_.y = 0;
            if (target_.y < yMin) target_.y = yMin + 10;
        }
    }

private:
    void pickNewGoal(Rng& rng);
    void updateFace(float dt, Rng& rng);
    void drawEye(gfx::Canvas& c, float ex, float ey, float sx) const;
    void drawMouth(gfx::Canvas& c, float mx, float my, float sx) const;

    // --- locomotion ---
    Bounds bounds_{};
    Vec2 pos_, vel_, target_;
    float cruise_ = 40;
    float goalTimer_ = 0;
    float facing_ = 1, facingTarget_ = 1;
    float tailPhase_ = 0, finPhase_ = 0, bob_ = 0, bobPhase_ = 0;
    float bubbleTimer_ = 3;
    bool bubbleFlag_ = false;

    // --- being shaken ---
    Vec2 shakeAccel_{};                     // device acceleration, tank frame (g)
    float shakeIntensity_ = 0, puff_ = 0;   // puff 0..1 = puffed up in alarm
    bool tossed_ = false;                   // being thrown about: physics, not swimming
    float spin_ = 0, spinVel_ = 0;          // tumbling rotation (rad, rad/s)
    float calm_ = 0;                        // seconds since the last shake (dazed, then rights itself)
    float upright_ = 0;                     // body rotation that matches the water's "up"
    const GravityTank* tank_ = nullptr;
    bool inWater(Vec2 p, float margin) const
    {
        const bool inTank = p.x >= bounds_.left && p.x <= bounds_.right && p.y >= bounds_.top && p.y <= bounds_.bottom;
        return inTank && (!tank_ || tank_->waterDepth(p.x, p.y) > margin);
    }

    // --- action overrides ---
    int burstLeft_ = 0;
    float burstTimer_ = 0;
    float wiggle_ = 0;          // seconds of wiggle remaining
    float gazeOverride_ = 0;    // seconds of forced "look at viewer"

    // --- face ---
    Expression expr_ = Expression::Neutral;
    FaceParams face_ = faceFor(Expression::Neutral);   // current (eased) values
    float blink_ = 0;           // 0..1 extra lid closure from blinking
    float blinkTimer_ = 2.0f, blinkT_ = -1.0f;
    bool doubleBlink_ = false;
    float gazeX_ = 1, gazeY_ = 0, gazeTX_ = 1, gazeTY_ = 0;   // -1..1, x = forward
    float gazeTimer_ = 1.0f;
    float yawn_ = 0, yawnT_ = -1.0f, yawnTimer_ = 6.0f;
    bool yawnFlag_ = false;
    float emoteTimer_ = 1.0f;
    Emotes emotes_;
};
