#pragma once
// Non-blocking sound effects for the MAX98357A.
//
// play() only enqueues a request (never blocks the caller); a dedicated audio
// task on core 0 synthesises the sound and streams it over I2S. Audio can
// therefore never stall animation or sensor reads.
//
// Anti-annoyance rules, enforced in play():
//   * per-sound cooldown (e.g. at most one sigh every 15 s)
//   * a global minimum gap between sounds, which important cues may bypass
//   * the request is dropped if the queue is full
//   * small random pitch variation so repeats never sound identical
// Volume follows daylight: the fish is quieter at night.
#include "esp_err.h"
#include "sound_ids.hpp"

namespace audio {

esp_err_t start();
// Call from the simulation task only (cooldown bookkeeping is not locked).
bool play(Sound s);
void setDaylight(float d);   // 0..1, scales volume (thread-safe)
const char* toString(Sound s);

}  // namespace audio
