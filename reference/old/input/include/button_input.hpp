#pragma once
// BOOT-button test input. Runs as a low-priority task on core 0 and turns
// gestures into the same events real sensors will produce later:
//   short press  -> Tap
//   hold 0.7 s   -> Shake
// (Light events come from the real VEML7700 since stage 4.)
#include "esp_err.h"

namespace button_input {
esp_err_t start();
}
