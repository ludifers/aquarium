#pragma once
// Facial expressions as data.
//
// An expression is not an animation; it is a *target* set of face parameters
// (eyelids, pupils, mouth...) plus a motion profile (how the body moves).
// The fish continuously eases its current parameters toward the target, so any
// expression can blend into any other without hand-made transition animations.
#include <cstdint>

enum class Expression : uint8_t {
    Neutral, Happy, Curious, Bored, Excited, Sleepy, Sleeping, Surprised,
    Count
};

struct FaceParams {
    float upperLid;    // 0 = wide open, 1 = closed
    float lowerLid;    // 0 = none, 1 = pushed up (smiling "^ ^" eyes)
    float pupil;       // pupil radius scale (big = excited/cute, small = surprised)
    float mouthCurve;  // -1 frown .. +1 smile
    float mouthOpen;   // 0 closed .. 1 wide "O"
    float blush;       // 0..1 cheek blush opacity
    float brow;        // 0 hidden .. 1 raised high
};

struct MotionProfile {
    float speedScale;   // multiplies cruise speed
    float tailScale;    // multiplies tail beat frequency
    float bobScale;     // multiplies vertical bobbing
    float pauseChance;  // probability a new goal is "hover in place"
};

const char* toString(Expression e);
const FaceParams& faceFor(Expression e);
const MotionProfile& motionFor(Expression e);
