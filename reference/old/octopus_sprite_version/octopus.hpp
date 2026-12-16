#pragma once
// The octopus, rebuilt from scratch (stage 1): it lives in the particle water.
//
//   - Not carried by the current: it moves only by swimming, by being thrown
//     in a shake, or by falling back into the water. The water flows around it.
//   - Can't leave the water: when less than half of it is wet, any motion out
//     of the water is cancelled and it falls back in with gravity.
//   - Tilting: its body slowly turns so its head points "up" (against gravity).
//   - Swimming: when nobody moves the tank for a moment it follows a path of
//     waypoints: swims along a smooth curve to a spot in the water, pauses,
//     picks the next. It never swims out of the water. Its legs always wave.
//   - Shaking: the push of the shake throws it around and tumbles it. When the
//     shaking stops it is dazed for a moment (its face
//     never changes), then it
//     gradually rights itself.
//
// Positions are screen pixels; "up" comes from the tank.
#include "gfx.hpp"
#include "gravity_tank.hpp"

class Octopus {
public:
    void init(float x, float y);
    // accelX/Y: the shake's push in screen directions (g), already mirrored like
    // the water; shake: shake level (0 = not shaking).
    // idle: nobody has moved the tank for a while, so it may swim on its own.
    void update(float dt, GravityTank& tank, float accelX, float accelY, float shake, bool idle);
    void draw(gfx::Canvas& c) const;

    float x() const { return x_; }
    float y() const { return y_; }
    static constexpr float RADIUS = 22.0f;   // body size for the water and the glass

private:
    float x_ = 0, y_ = 0, vx_ = 0, vy_ = 0;
    float upright_ = 0;            // body angle that points the head "up" (eases after tilts)
    float spin_ = 0, spinVel_ = 0; // extra tumbling rotation (rad, rad/s)
    float calm_ = 10;              // seconds since the last shake
    bool shaking_ = false;
    float time_ = 0;
    bool mirror_ = false;          // wants to face right instead of left
    float facing_ = -1;            // head's drawn facing: -1 left .. +1 right (animated turn)
    float wantTime_ = 0, sinceTurn_ = 10;   // turning-round decision
    float legPhase_ = 0, legSpeed_ = 2.5f, legAmp_ = 1.5f;   // leg wave (eased)
    float legFacing_ = -1;         // legs' facing: follows the head with a lag
    // swimming
    float svx_ = 0, svy_ = 0;      // its own swimming velocity (on top of the water's)
    float wpX_ = 160, wpY_ = 170;  // waypoint it is swimming to
    float legTime_ = 0;            // s spent on the current waypoint
    bool resting_ = true;          // pausing at a waypoint
    float restLeft_ = 0.5f;
    float stroke_ = 0;             // 0 = not swimming .. 1 = full strokes (eases)
    float heading_ = 3.14159265f;  // swim direction in its own frame: 0 right, pi/2 up, pi left, -pi/2 down
    uint32_t seed_ = 12345;
};
