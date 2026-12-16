#pragma once
// Motion processing task (core 0, 100 Hz).
//
//   IMU sample -> low-pass (gravity) -> tilt angle (continuous, read by the scene)
//              -> gyro+accel gravity estimate -> linear accel -> sustained-shake detection -> event bus
//
// Tilt is a continuous quantity, so it is shared through an atomic rather than
// the event queue; gestures are discrete and go through events like everything else.
#include "esp_err.h"
#include "imu.hpp"

namespace motion {

esp_err_t start(Imu* imu);
float tiltRad();      // + = right side of the device lowered; 0 when no IMU
bool available();
float shakeIntensity();  // smoothed |linear accel| (g): ~0 at rest and while tilting
bool shaking();         // true while a real shake is in progress (strong + sustained)
float shakeLevel();      // 0 unless shaking(); otherwise the intensity (>= 0.9 g)
// Device acceleration with gravity removed, in g (x = screen right, y = screen up).
float dynamicAccelX();
float dynamicAccelY();
// Low-passed gravity in g (device frame: x = screen right, y = screen up), full 360 degrees.
float gravityX();
float gravityY();

}  // namespace motion
