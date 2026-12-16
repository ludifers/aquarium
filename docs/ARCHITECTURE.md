# Virtual Aquarium — Architecture

An interactive virtual fish for the ESP32-S3, built with ESP-IDF v6.0.2 in C++.

## Hardware

| Part | Interface | Pins | Notes |
|---|---|---|---|
| ESP32-S3R8 | — | — | 240 MHz, 8 MB octal PSRAM, 16 MB flash |
| ST7789 320×240 LCD | SPI2 @ 40 MHz | DIN 11, CLK 12, CS 10, DC 13, RST 14, BL 15 | inverted colors, landscape |
| VEML7700 light sensor | I²C0 @ 50 kHz, addr 0x10 | SDA 5, SCL 4 | stage 4 |
| MAX98357A amp | I2S0, 16 kHz | LRC 16, BCLK 17, DIN 18 | powered from 3V3; stage 5 |
| IMU | TBD | TBD | stage 6 |

All pins and bus settings live in `components/board/include/board_config.hpp`.

## Layout

```
main/app_main.cpp        startup + render task
components/
  board/                 pin & bus configuration (one file to change for a custom PCB)
  display/               ST7789 driver: esp_lcd + double-buffered DMA bands
  gfx/                   band Canvas, primitives, color blending, 5x7 font, PRNG
  scene/                 aquarium environment (water, sand, rocks, plants, bubbles)
  fish/                  fish locomotion + procedural rendering
reference/hw_test/       original verified hardware test (not built)
```

Planned components: `behavior/` (stage 3), `sensing/` (stage 4), `audio/` (stage 5), `drivers/imu` (stage 6), `core/` event bus.

Dependencies only point downward: `main → fish → scene → gfx`, and `main → display → board`. The scene and fish code never touch hardware, and the display driver knows nothing about fish.

## Key decisions

### Banded rendering instead of a framebuffer
A full 320×240 RGB565 frame is 150 KB. The frame is drawn in **10 bands of 24 rows**, using two 15 KB DMA buffers in internal RAM. While the CPU draws band N, DMA sends band N-1 to the panel.

- **No flicker:** every pixel is fully composed in RAM before it is sent. The panel never shows a cleared or half-drawn state.
- **RAM:** 30 KB instead of 300 KB for a double-buffered full frame. This works on a PCB without PSRAM.
- **Why not a framebuffer in PSRAM?** It would be slower: CPU writes to PSRAM are slower than to internal SRAM, and the full frame would still need to be streamed. PSRAM is kept for future assets.

Each drawing primitive clips itself to the current band, and objects outside the band return immediately. Scene code is written as if there were a full framebuffer.

### Pre-swapped colors
The ST7789 expects big-endian RGB565. Colors are byte-swapped once, when the constant is defined (`gfx::rgb`), so a solid fill is a plain 16-bit store with no per-pixel conversion.

### Fixed frame rate with a measured dt
The render task runs at 30 fps using `xTaskDelayUntil` (with a 1 kHz FreeRTOS tick so 33 ms is exact). Simulation uses the measured `dt`, clamped to 100 ms so a stall can't teleport objects. If a frame overruns, the schedule resets instead of rushing to catch up.

### Procedural animation
Plants, the fish body, the tail and the fins are generated from math every frame. There are no sprite sheets, so flash use is tiny, and motion never repeats exactly. Anything that would otherwise be recomputed per band (plant segment positions, the surface wave) is computed once per frame in `update()`.

### Steering-based locomotion
The fish has a velocity and accelerates toward a desired velocity with a limited force. That gives smooth acceleration, braking, and natural arcs instead of straight lines. Targets, cruise speeds, pauses and occasional dashes are chosen at random intervals, so there is no fixed path. Turning animates the horizontal scale through zero, which reads as the fish rotating toward the viewer.

### Core assignment
Rendering is pinned to **core 1**. Core 0 is left for the system and for the upcoming sensor, audio and IMU tasks, which will communicate through FreeRTOS queues.

## Performance (stage 1, measured)

```
fps=30.3  frame=30.9ms (cpu=7.1ms spi_wait=23.8ms)  heap_int=342 KB free  psram=8.0 MB free
```

- **The frame rate is limited by the SPI bus, not the CPU.** 153.6 KB per frame at 40 MHz takes about 30.7 ms.
- The CPU does 7 ms of work per frame, leaving about **79% headroom** for later stages.
- `esp_lcd` waits for the previous band inside `draw_bitmap`, before it sends the column/row window command. That's why the wait appears in `pushBand` rather than `acquireBand`.
- Options if more fps is ever needed: 60–80 MHz SPI (panel-dependent), dirty-rectangle updates, or a parallel (i80) display on a custom PCB.

## Stage log

- **Stage 1 (done):** environment, fish movement, banded DMA renderer, FPS overlay, performance logging.
- **Fake IMU + water physics (done):** IMU interface + FakeImu, motion task (tilt, shake/tap detection), sloshing surface, bubble/plant/particle tilt response.
- **Stage 5 (done):** synthesized sound effects, non-blocking audio task, cooldowns, night volume.
- **Stage 4 (done):** VEML7700 task, log-domain filtering, hysteresis + dwell, day/night palette blend, PWM backlight dimming.
- **Stage 3 (done):** behavior state machine, boredom/joy drives, spontaneous actions, event bus, BOOT-button test input.
- **Stage 2 (done):** expressions, blinking, gaze, yawns, emotes, mood-dependent body language. CPU time went from about 7 to 8 ms per frame.

## Stage 2: expressions

An expression is **data, not an animation**. `expression.cpp` holds two small tables:
- `FaceParams`: upper and lower lid, pupil size, mouth curve, mouth opening, blush, brow.
- `MotionProfile`: speed, tail beat, bobbing, pause probability.

Every frame, the fish eases its current face parameters toward the target expression's values (`x += (target - x) * (1 - e^(-k*dt))`, which behaves the same at any frame rate). That gives:
- **Transitions for free:** any expression blends into any other, with no animation needed for each pair (8 expressions would otherwise need 56).
- **New moods are cheap to add:** one row in each table.
- **Layered micro-actions:** blinks, saccades and yawns run on their own random timers and combine with the base expression. A *sleepy* fish still blinks, just more often, and a blink can happen during any transition.

Eyelids are drawn as body-colored ellipse slices over the eye (`Canvas::fillEllipseRows`), so lid positions are continuous, not fixed frames. Emotes use a fixed pool of 8 entries, so there are no allocations at runtime.

## Stage 3: behavior

```
Lights off --(30-60 s)--> DROWSY --(when timer ends)--> ASLEEP
ASLEEP --shake--> STARTLED (surprised + dash) --> EXCITED (8-12 s) --> AWAKE, happy
ASLEEP --tap--> STIRRING (2.5 s, grumpy) --> ASLEEP
ASLEEP --lights on--> WAKING (sleepy, stretch, then neutral) --> AWAKE
AWAKE --tap--> ATTENTIVE (surprised, then curious, swims to the glass) --> AWAKE
AWAKE mood: joy > 0 -> Happy | boredom < .35 -> Neutral (random swings) | < .70 -> Curious | else Bored
```

**Two layers, on purpose.**
- The **state machine** handles situations with clear rules (asleep, startled...). It is easy to reason about, test and extend.
- Inside AWAKE, **drives plus weighted randomness** choose the mood and spontaneous actions. Boredom rises continuously and joy decays after interaction. Each mood lasts a random 6–15 s, and each mood has its own action weights. A pure state machine would look mechanical, and pure randomness would have no character; together, the fish behaves consistently without ever being predictable.

**Decoupling.**
- `Behavior` takes `Event`s in and produces an `Expression` and an occasional `FishAction`. It has no hardware or rendering code, so it could be unit-tested on a PC.
- Inputs arrive through `events::post()` from tasks on core 0. The render task drains the queue at the start of each frame, so all simulation state is touched by one task only, with no mutexes.
- Today the BOOT button produces `Tap`, `Shake`, `LightDark` and `LightBright`. Stages 4 and 6 swap in the light sensor and the IMU as producers of the same events, without touching the behavior code.

**Testability.** `BehaviorConfig::fastTest()` compresses the timings (boredom in about 30 s, sleep in about 8 s), and every state and mood change is logged. Set `FAST_BEHAVIOR_TEST = false` in `app_main.cpp` for real-world timings.

## Stage 4: ambient light

`sensing/light_monitor` runs at 10 Hz on core 0:

```
raw lux -> log10 -> EMA (tau 1.5 s) -> daylight 0..1          (continuous, atomic)  -> scene palette + backlight
                                    -> hysteresis 7 / 10 lux + 2 s dwell -> LightDark / LightBright events -> behavior
```

- **Log domain:** brightness perception is logarithmic, and room light spans orders of magnitude. Filtering `log10(lux)` stops one bright reading from dominating.
- **Three layers of anti-flicker:**
  1. The filter smooths noise.
  2. The hysteresis gap (7 vs 10 lux) stops the state flipping back and forth at the threshold.
  3. The dwell time (2 s) ignores a hand passing over the sensor.
  On top of that, the behavior's own drowsy period (20–40 s) means the fish only falls asleep when the room *stays* dark.
- **Continuous vs. discrete:** "how bright" is shared as an atomic float, and "it became dark" is an event. Each kind of information uses the mechanism that suits it.
- **The scene eases toward the target daylight** (about 6 s), and rebuilds its palettes only when the change is visible (>0.4%).
- **The backlight is PWM-dimmed** to 25% at night, with a squared curve for perceptual linearity, at 20 kHz to avoid audible coil whine.
- **Fault tolerance:** a missing sensor means "assume daytime, retry every 5 s". 10 consecutive read failures trigger a re-initialization, because the hardware test showed the chip can drop off the bus.

## Stage 5: audio

- **The render task never waits on audio.** `audio::play()` checks the cooldowns, does a non-blocking queue send, and returns. A priority-6 task on core 0 synthesizes the samples and blocks on I2S DMA, which uses no CPU time while waiting.
- **Synthesis instead of samples:** each sound is a short list of notes, each with an exponential pitch sweep, a waveform (sine, triangle or soft square) and an attack/release envelope. The whole sound library is about 1 KB of tables, versus hundreds of KB for WAV files.
- **Anti-annoyance:** per-sound cooldowns (for example, one sigh per 15 s), a 0.6 s global gap that important cues (surprise, wake-up) can bypass, a queue-full drop, and ±6% random pitch so repeats never sound identical. Volume drops to 35% at night.
- **Sound decisions belong to behavior:** `Behavior` emits a `Sound` cue on state and mood changes. The IDs live in `core`, so behavior stays independent of the hardware.

## IMU and water physics (fake data until the chip arrives)

```
Imu (interface) <- FakeImu now, real driver later
motion task 100 Hz: low-pass -> gravity -> tilt (atomic)      -> scene
                    |a| - gravity -> energy / spike detection -> Shake / Tap events -> behavior
```

- **`FakeImu`** produces physically consistent accelerometer data (gravity rotated by a scripted roll angle, plus noise): level holds, smooth tilts, quick nudges, and optional shakes. The real driver only has to implement `init()` and `read()`.
- **Tap vs. shake:** a shake is *sustained* dynamic energy. A tap is a *spike after quiet*. Each has a cooldown.
- **Water surface, in two physical layers:**
  1. **Slosh:** the surface slope is an underdamped spring (k = 14, c = 1.1, about 0.6 Hz, ζ ≈ 0.15) chasing the gravity-level target. It overshoots and oscillates a few times, like real water.
  2. **Ripples:** a damped 1D wave equation over 41 columns, with reflective walls and 4 substeps per frame for stability. Ripples are triggered by slosh acceleration at the walls, by bubbles popping, and by random drips.
- **Volume conservation:** the slope pivots around the tank's center, so tilting doesn't make water disappear.
- **Other tilt responses:** bubbles rise against gravity, plants lean (with lag, to suggest drag), and floating specks drift downhill. The fish is kept submerged under the moving surface.

### Water look (2026-12-15)
Rendering-only realism on top of the particle fluid (physics unchanged):
- **Surface rim**: field values just above the wet threshold draw in a light colour, so every air/water edge reads as a lit surface.
- **Whitewater**: each particle keeps a foam value raised by the solver's velocity kick (hard impacts) and by isolation (spray with < 3 neighbours), decaying at 1.4/s. It is splatted into a second double-buffered 80x60 byte field and blended toward white when drawn.
- **Caustics**: two drifting integer interference patterns brighten shallow water (fading with depth along gravity). Integer math per 2x2 block to stay within the 30 fps SPI budget.

### Water volume fixes (2026-12-15)
- Measured: with 2 solver iterations the water settled ~1.8x compressed (avg 21 neighbours, 75% fill showed as ~40%), which also made each step slow. Now 4 iterations.
- Pairs are stored once (j > i) and applied to both particles, halving the pair math, so 4 iterations with ~420 particles cost about what 2 did with ~370 (~58 ms/step; the old "25 ms" comment was stale).
- Particles stacked exactly on one spot (corner clamp) are split apart; before, they merged for ever and water "vanished" with turning.
- Walls act as mirrored ghost particles, so water no longer packs into a film that clings to the glass on a slow tilt.
- Fill 0.88.

## Restart (2026-12-15)
At the user's request everything except the water physics and night mode was taken out, to rebuild the octopus from scratch.
- Removed from the build (moved, not deleted, to `reference/old/`): `fish` (octopus), `behavior` (awake/asleep), `audio`, `input` (button), plus the tank's bubbles and specks. Pre-restart copies of `app_main.cpp` and `gravity_tank.*` are there too.
- Kept: particle water, the "Deep ocean" palette with surface rim / whitewater / caustics, night mode (light sensor -> palette + backlight).
- Night lamp now lives in `app_main.cpp`: in a dark room a shake lights the tank; after 60 s without a shake it fades out over 15 s.
- The tank still exposes `setObstacle`, `submerged`, `waterDepth`, `flowAt` and `upAngle` for the new octopus.

### Octopus, stage 1 (2026-12-15)
New `components/octopus` (sprite reused from the old fish component; behaviour new). Floats with the local water velocity (`flowAt`), can't leave the water (outward motion cancelled and gravity applied when < half submerged), eases its head to the water's "up" on tilts. A shake throws and tumbles it; after the shake it is dazed for 1.2 s (x-eyes, circling stars), then a soft spring rights it over ~2 s with slight overshoot.

### Octopus stage 2 + lamp (2026-12-15)
- Lamp: any motion event (Moved or Shake) lights the tank for 60 s, overriding the dark (the room here reads ~2-5 lux, so night mode is normally on).
- Swimming: after 2 s without motion (and once it has righted itself) the octopus swims in strokes (pull, push, glide) with its own velocity on top of the water's. Heading wanders; it keeps below the surface; pushing into the glass, it turns round after 0.6-2 s. No expressions or extra effects (user's rule).
- Legs: sprite rows 22+ are bent by a travelling sine wave and squashed/stretched with the stroke, inside the existing inverse-transform sampler (no extra art).

### Octopus: procedural 3D model (2026-12-15)
The user's sprite turned badly (any 2D flip/cylinder trick distorted it), so the octopus is now drawn procedurally: a lit ellipsoid head, two eyes placed on its surface by a yaw angle, and 8 verlet-chain legs rooted on a ring that turns with the yaw (back legs drawn first and darker). Turning is a real yaw rotation, so nothing flips. Legs have inertia (trail when swimming) and a travelling-wave curl. The sprite version is kept in reference/old/octopus_sprite_version/. Swims to waypoints (turns to face the next one before moving), isn't carried by the current, keeps its head under water. Draw stays ~23 ms/frame (30 fps).

### Octopus: swimming polish, wake, sleep (2026-12-15)
- Waypoints: 20-30 in a chain, each the farthest of 4 random in-water spots (crosses the tank); slow gentle curves (COURSE_TURN 0.7); rotates its body slowly before a new chain; keeps its angle when it stops.
- Head-under-water depth is measured just above its body (its own obstacle empties the water at its centre).
- Dragged by the water only while the tank is moved/shaken (DRAG_ALONG).
- Wake: fading pale puffs behind its leg tips while swimming.
- Water: rest density scaled 0.85 so the level stands higher (and the sim got faster).
- Sleep (app_main): dark room + 60 s still, or 1 h still in any light. Asleep: no swimming, turns upright, sinks to the bottom, legs nearly still. Any tilt/shake wakes it. Eyes unchanged (user: no expressions).
