#pragma once
// Ambient light processing, running as its own task on core 0 (10 Hz).
//
// Pipeline:  raw lux -> log10 -> exponential moving average (tau 1.5 s)
//            -> (a) continuous "daylight" 0..1 for the day/night scene blend
//            -> (b) dark/bright decision with hysteresis + dwell (60 s for dark, 2 s for bright) -> events
//            -> daylight held while waiting, then faded down over 15 s once dark
//
// Why log scale: perceived brightness is roughly logarithmic, and room light
// spans 0.1 .. 1000+ lux. Averaging linear lux would let one bright reading
// dominate; averaging log lux treats 2->4 lux like 200->400 lux.
//
// The sensor is optional: if it is missing or fails, the task keeps retrying
// and the system behaves as if it were daytime.
#include "esp_err.h"

namespace light_monitor {

struct Config {
    float darkBelowLux = 7.0f;      // filtered lux below this (for dwell time) = dark
    float brightAboveLux = 10.0f;   // filtered lux above this (for dwell time) = bright
    float dwellS = 2.0f;            // lights on: react quickly
    float darkDwellS = 60.0f;       // lights off: wait a minute before it counts as dark
    float fadeS = 15.0f;            // then dim the scene gradually over this long
    float nightLux = 2.0f;          // daylight = 0 at/below this
    float dayLux = 40.0f;           // daylight = 1 at/above this
    float filterTauS = 1.5f;
};

esp_err_t start(const Config& cfg = {});

// Thread-safe getters (lock-free atomics).
float daylight();      // 0 = night .. 1 = day
float lux();           // filtered lux
bool available();      // sensor currently responding

}  // namespace light_monitor
