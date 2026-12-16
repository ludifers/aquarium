#pragma once
// Event bus: the only channel from input/sensor tasks (core 0) to the
// simulation (render task, core 1). A FreeRTOS queue gives thread-safe,
// lock-free-from-the-user's-view hand-off, and producers never block: if the
// queue is full the event is dropped and counted (a 16-deep queue drained at
// 30 Hz only overflows if something is badly wrong).
#include <cstdint>

enum class EventType : uint8_t {
    Tap,          // light touch / knock      (IMU in stage 6; BOOT button for now)
    Shake,        // vigorous shaking          (IMU in stage 6; BOOT long-press for now)
    LightDark,    // room became dark          (light sensor in stage 4; BOOT double-press for now)
    LightBright,  // room became bright
    Moved,        // any deliberate handling: tilting, turning, picking up (not a full shake)
};

struct Event {
    EventType type;
    float value = 0;   // optional payload (e.g. lux, shake strength)
};

const char* toString(EventType t);

namespace events {
void init();
bool post(const Event& e);   // safe from any task, never blocks
bool poll(Event& out);       // non-blocking; call from the simulation loop
uint32_t dropped();
}  // namespace events
