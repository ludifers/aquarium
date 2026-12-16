#pragma once
// Sound cue identifiers. Lives in `core` so the behaviour logic can request
// sounds without depending on the audio driver (keeps behaviour hardware-free).
#include <cstdint>

enum class Sound : uint8_t {
    None,
    Chirp,      // happy little tweet
    Bloop,      // bubble
    Yawn,
    Snore,
    Surprise,   // "boing!"
    Giggle,     // excited trill
    Curious,    // "hm?"
    Sigh,       // bored
    WakeUp,     // rising arpeggio
    SleepTune,  // falling lullaby as it dozes off
    Grumble,    // disturbed while sleeping
    Count
};
