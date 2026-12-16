// MAX98357A I2S amp test tone (LRC=16 BCLK=17 DIN=18)
#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s_std.h"
#include "audio.h"

#define PIN_LRC   16
#define PIN_BCLK  17
#define PIN_DIN   18
#define RATE      16000
#define VOLUME    1.0f      // 0.0 - 1.0

static i2s_chan_handle_t tx;

void audio_beep(float freq_hz, int ms)
{
    static int16_t buf[256 * 2];                 // stereo frames
    int total = RATE * ms / 1000;
    float phase = 0, step = 2 * M_PI * freq_hz / RATE;
    for (int done = 0; done < total; ) {
        int n = total - done > 256 ? 256 : total - done;
        for (int i = 0; i < n; i++) {
            int16_t v = (int16_t)(sinf(phase) * 32767 * VOLUME);
            buf[2 * i] = buf[2 * i + 1] = v;
            phase += step;
            if (phase > 2 * M_PI) phase -= 2 * M_PI;
        }
        size_t w;
        i2s_channel_write(tx, buf, n * 4, &w, portMAX_DELAY);
        done += n;
    }
    // flush with silence so the amp doesn't keep the last sample
    for (int i = 0; i < 512; i++) buf[i] = 0;
    size_t w;
    i2s_channel_write(tx, buf, sizeof buf, &w, portMAX_DELAY);
}

void audio_start(void)
{
    i2s_chan_config_t ch = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    ch.auto_clear = true;
    ESP_ERROR_CHECK(i2s_new_channel(&ch, &tx, NULL));

    i2s_std_config_t cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED, .bclk = PIN_BCLK, .ws = PIN_LRC,
            .dout = PIN_DIN, .din = I2S_GPIO_UNUSED,
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx, &cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(tx));
}
