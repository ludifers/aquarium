#pragma once
// Fish "brain": a deliberately small awake/asleep state machine.
//
//   AWAKE  --room goes dark-------------------------> DOZING --(few s)--> ASLEEP
//   AWAKE  --dark and no movement for 1 minute------> DOZING
//   ASLEEP --any movement, shake or lights on--------> WAKING --(few s)--> AWAKE
//
// Movement while awake resets the 1-minute timer; a full shake also gets a wiggle.
// No hardware or rendering dependencies: consumes Events, produces an
// Expression, occasional FishActions and sound cues.
#include "events.hpp"
#include "expression.hpp"
#include "fish.hpp"
#include "rng.hpp"
#include "sound_ids.hpp"

struct BehaviorConfig {
    float idleSleepS = 60;               // dark + no shake for this long -> back to sleep (lamp fades out)
    float dozeS = 5;                     // yawning, eyes closing
    float wakeS = 3;                     // surprised, then back to normal
    float actionMinS = 6, actionMaxS = 18;

    // Compressed timings for testing (back to sleep after 20 s).
    static BehaviorConfig fastTest();
};

class Behavior {
public:
    enum class State : uint8_t { Awake, Dozing, Asleep, Waking };

    explicit Behavior(const BehaviorConfig& cfg = {}) : cfg_(cfg) {}

    void init(Rng& rng);
    void onEvent(const Event& e, Rng& rng);
    void update(float dt, Rng& rng);

    Expression expression() const { return expr_; }
    FishAction takeAction();   // returns pending action once, then None
    Sound takeSound();         // returns pending sound cue once, then None

    State state() const { return state_; }
    bool dark() const { return dark_; }
    static const char* toString(State s);

private:
    void enter(State s, Rng& rng);

    BehaviorConfig cfg_;
    State state_ = State::Awake;
    float stateTime_ = 0;
    float idleTime_ = 0;        // time since last shake (only counts in the dark)
    float actionTimer_ = 8;
    Expression expr_ = Expression::Neutral;
    FishAction pending_ = FishAction::None;
    Sound pendingSound_ = Sound::None;
    bool dark_ = false;
};
