# Virtual Aquarium

A desktop "sealed tank" built on an **ESP32-S3**: the 320×240 screen is the glass, the water inside is a real particle simulation that obeys gravity from an IMU, and a little 3D octopus lives in it — swimming, getting tossed around when you shake it, and sleeping when the room goes dark.

Written in C++ on **ESP-IDF** (FreeRTOS), no Arduino.

## What it does

- **Real water.** ~420 particles simulated with Position Based Fluids (Macklin & Müller 2013). Tilt the tank and the water pours; turn it upside down and it falls and splashes; shake it and it sloshes. The surface has a lit rim, hard impacts churn up white foam, and light shimmers in shallow water.
- **A procedural 3D octopus.** A shaded dome head with eyes on its surface and 8 legs simulated as chains with inertia, so they trail behind it as it swims.
  - Swims like a squid: it rotates its whole body toward where it wants to go, then swims head-first through long chains of waypoints, leaving a faint wake.
  - Never leaves the water and keeps its head under the surface.
  - Shake the tank and it's thrown around and tumbles; afterwards it's dazed for a moment, then rights itself.
  - Tilting or shaking hard drags it along with the moving water; otherwise the current doesn't carry it.
- **Day and night.** A light sensor drives the look. In the dark the water dims and stars come out over the tank.
- **Sleep.** In a dark room (30 s after the last shake), or after 30 minutes without a shake in any light, the octopus slowly rolls upside down, sinks to the bottom, bobs gently with X eyes, and Z's float up to the surface. Only a real shake wakes it — tilting doesn't — and that shake also switches on the tank lamp.

## Hardware

| Part | Connection |
| --- | --- |
| ESP32-S3 (8 MB PSRAM, 16 MB flash) | — |
| ST7789 320×240 LCD | SPI @ 40 MHz: MOSI 11, SCLK 12, CS 10, DC 13, RST 14, BL 15 |
| VEML7700 ambient light sensor | I²C 0: SDA 5, SCL 4 |
| LSM6DS3TR-C IMU (accel + gyro) | I²C 1 @ 400 kHz: SDA 6, SCL 7 (address 0x6A) |
| MAX98357A I²S amp + speaker | BCLK 16, LRC 17, DIN 18 (wired; sound currently off). Power from 3V3. |

Pin assignments live in `components/board/include/board_config.hpp`.

## How it's built

Two cores, a few tasks, no blocking on the render path:

| Task | Core | Job |
| --- | --- | --- |
| render | 1 | 30 fps loop: day/night, octopus, draws the frame |
| present | 0 | Sends finished frames to the LCD by DMA (double-buffered, so drawing and SPI overlap) |
| water | 0 | Particle physics, in parallel with drawing |
| motion | 0 | IMU at 100 Hz: gravity estimate (gyro + accel, sign learned at runtime) and shake detection |
| light | 0 | Light sensor at 10 Hz: log-scale filtering, day/night with hysteresis |

Components (`components/`):

- `scene` — the particle water (`gravity_tank`): solver, rendering, palettes, stars
- `octopus` — the 3D octopus: swimming, shakes, sleep, legs, wake trail
- `motion`, `sensing` — IMU and light sensor drivers and processing
- `display`, `gfx` — LCD driver, frame buffers, drawing helpers, 5×7 font
- `core`, `board` — event bus and pin map

Design notes and the decisions behind each stage are in [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

## Build and flash

Needs [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/get-started/) (v6.x).

```sh
idf.py set-target esp32s3
idf.py build
idf.py -p <PORT> flash monitor
```

The serial log prints the frame rate, draw time, water-step time and light readings every few seconds.

## Tuning

Most behaviour is set by named constants at the top of each file:

- `main/app_main.cpp` — sleep timers, lamp, light-sensor thresholds (calibrated for a dim room: under 3 lux is night)
- `components/octopus/src/octopus.cpp` — swim speed, turning, waypoints, bob, Z's
- `components/scene/src/gravity_tank.cpp` — water solver, fill level, colours

## Repository layout

```
main/            app entry point and task setup
components/      the components listed above
docs/            ARCHITECTURE.md
reference/       known-good hardware test, and older code kept for reference
```
