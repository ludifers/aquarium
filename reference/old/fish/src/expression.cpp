#include "expression.hpp"

namespace {
constexpr int N = static_cast<int>(Expression::Count);

//                                 upper lower pupil curve  open  blush brow
constexpr FaceParams FACES[N] = {
    /* Neutral   */ {0.10f, 0.00f, 1.00f,  0.25f, 0.00f, 0.0f, 0.0f},
    /* Happy     */ {0.05f, 0.50f, 1.05f,  1.00f, 0.15f, 0.8f, 0.0f},
    /* Curious   */ {0.00f, 0.00f, 1.25f,  0.00f, 0.25f, 0.0f, 0.7f},
    /* Bored     */ {0.50f, 0.00f, 0.85f, -0.45f, 0.00f, 0.0f, 0.0f},
    /* Excited   */ {0.00f, 0.25f, 1.40f,  1.00f, 0.60f, 1.0f, 0.4f},
    /* Sleepy    */ {0.65f, 0.10f, 0.90f,  0.00f, 0.00f, 0.0f, 0.0f},
    /* Sleeping  */ {1.00f, 0.00f, 0.90f,  0.15f, 0.00f, 0.3f, 0.0f},
    /* Surprised */ {0.00f, 0.00f, 0.65f,  0.00f, 0.90f, 0.0f, 1.0f},
};

//                                  speed tail  bob   pause
constexpr MotionProfile MOTION[N] = {
    /* Neutral   */ {1.00f, 1.0f, 1.0f, 0.18f},
    /* Happy     */ {1.15f, 1.2f, 1.4f, 0.12f},
    /* Curious   */ {0.80f, 1.0f, 1.0f, 0.35f},
    /* Bored     */ {0.50f, 0.6f, 0.6f, 0.45f},
    /* Excited   */ {1.80f, 1.8f, 2.0f, 0.05f},
    /* Sleepy    */ {0.40f, 0.5f, 0.5f, 0.50f},
    /* Sleeping  */ {0.15f, 0.3f, 0.4f, 1.00f},
    /* Surprised */ {1.30f, 1.6f, 1.0f, 0.10f},
};

constexpr const char* NAMES[N] = {
    "NEUTRAL", "HAPPY", "CURIOUS", "BORED", "EXCITED", "SLEEPY", "SLEEPING", "SURPRISED",
};
}  // namespace

const char* toString(Expression e) { return NAMES[static_cast<int>(e)]; }
const FaceParams& faceFor(Expression e) { return FACES[static_cast<int>(e)]; }
const MotionProfile& motionFor(Expression e) { return MOTION[static_cast<int>(e)]; }
