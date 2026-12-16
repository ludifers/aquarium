# Hardware test program (known-good reference)

Verified working on 2026-11-25 on ESP32-S3, ESP-IDF v6.0.2. Not built — reference only.
To run it again, copy these files back into `main/`.

| Part | Pins |
|---|---|
| VEML7700 (I2C, 0x10, 50 kHz) | SDA=5 SCL=4, VIN=3V3 |
| ST7789 LCD (SPI2, 20 MHz, inverted colors, landscape rot=1) | DIN=11 CLK=12 CS=10 DC=13 RST=14 BL=15 |
| MAX98357A (I2S0, 16 kHz, 16-bit stereo) | LRC=16 BCLK=17 DIN=18, VIN=3V3 (board 5V pin is dead) |

Notes: VEML7700 at gain x1 / 100 ms = 0.0672 lux/count. The sensor header joints were flaky early on.
