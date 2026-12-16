#include "behavior.hpp"

#include "esp_log.h"

static const char* TAG = "behavior";

BehaviorConfig BehaviorConfig::fastTest()
{
    BehaviorConfig c;
    c.idleSleepS = 20;
    c.actionMinS = 3;
    c.actionMaxS = 8;
    return c;
}

const char* Behavior::toString(State s)
{
    switch (s) {
        case State::Awake:  return "AWAKE";
        case State::Dozing: return "DOZING";
        case State::Asleep: return "ASLEEP";
        case State::Waking: return "WAKING";
    }
    return "?";
}

void Behavior::init(Rng& rng) { enter(State::Awake, rng); }

Sound Behavior::takeSound()
{
    Sound s = pendingSound_;
    pendingSound_ = Sound::None;
    return s;
}

FishAction Behavior::takeAction()
{
    FishAction a = pending_;
    pending_ = FishAction::None;
    return a;
}

void Behavior::enter(State s, Rng& rng)
{
    if (s != state_) ESP_LOGI(TAG, "%s -> %s", toString(state_), toString(s));
    state_ = s;
    stateTime_ = 0;

    switch (s) {
        case State::Awake:
            expr_ = Expression::Neutral;
            idleTime_ = 0;
            actionTimer_ = rng.range(cfg_.actionMinS, cfg_.actionMaxS);
            break;
        case State::Dozing:
            expr_ = Expression::Sleepy;   // the fish yawns on its own when sleepy
            break;
        case State::Asleep:
            expr_ = Expression::Sleeping;
            break;
        case State::Waking:
            expr_ = Expression::Surprised;
            pending_ = FishAction::Wiggle;
            pendingSound_ = Sound::WakeUp;
            break;
    }
}

void Behavior::onEvent(const Event& e, Rng& rng)
{
    switch (e.type) {
        case EventType::LightDark:
            dark_ = true;
            if (state_ == State::Awake) enter(State::Dozing, rng);
            break;

        case EventType::LightBright:
            dark_ = false;
            if (state_ == State::Dozing) enter(State::Awake, rng);
            else if (state_ == State::Asleep) enter(State::Waking, rng);
            break;

        case EventType::Shake:
            idleTime_ = 0;
            if (state_ == State::Asleep || state_ == State::Dozing) enter(State::Waking, rng);
            else if (state_ == State::Awake || state_ == State::Waking) {
                pending_ = FishAction::Wiggle;
                pendingSound_ = Sound::Surprise;   // 1 s cooldown, so every shake is heard
            }
            break;

        case EventType::Moved:   // any handling: wakes it and counts as activity
            idleTime_ = 0;
            if (state_ == State::Asleep || state_ == State::Dozing) enter(State::Waking, rng);
            break;

        case EventType::Tap:
            break;   // not used in the simplified design
    }
}

void Behavior::update(float dt, Rng& rng)
{
    stateTime_ += dt;

    switch (state_) {
        case State::Awake:
            if (dark_ && (idleTime_ += dt) >= cfg_.idleSleepS) {
                enter(State::Dozing, rng);
                break;
            }
            if ((actionTimer_ -= dt) <= 0) {
                // Calm idle life: mostly bubbles, sometimes a dash or a look at the viewer.
                const float r = rng.uniform();
                pending_ = r < 0.5f ? FishAction::BubbleBurst : r < 0.75f ? FishAction::Dash : FishAction::LookAtViewer;
                actionTimer_ = rng.range(cfg_.actionMinS, cfg_.actionMaxS);
            }
            break;

        case State::Dozing:
            if (stateTime_ >= cfg_.dozeS) enter(State::Asleep, rng);
            break;

        case State::Asleep:
            break;   // only a shake or the lights wake it

        case State::Waking:
            if (stateTime_ >= cfg_.wakeS) enter(State::Awake, rng);
            break;
    }
}
