// SPI LCD (ST7789) on ESP32-S3: shows the lux reading
// DIN=11 CLK=12 CS=10 DC=13 RST=14 BL=15
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_heap_caps.h"
#include "lcd.h"

#define LCD_HOST  SPI2_HOST
#define PIN_MOSI  11
#define PIN_CLK   12
#define PIN_CS    10
#define PIN_DC    13
#define PIN_RST   14
#define PIN_BL    15

// Rotation: 0 = portrait, 1 = 90 deg, 2 = 180 deg, 3 = 270 deg
#define LCD_ROTATION 1
#define PANEL_W 240   // native (portrait) size
#define PANEL_H 320
#if LCD_ROTATION % 2
#define LCD_W PANEL_H
#define LCD_H PANEL_W
#else
#define LCD_W PANEL_W
#define LCD_H PANEL_H
#endif
#define MAX_SCALE 6
#define BUF_ROWS (7 * MAX_SCALE)

#define BLACK  0x0000
#define WHITE  0xFFFF
#define CYAN   0x07FF
#define YELLOW 0xFFE0
#define RED    0xF800
#define GRAY   0x8410

static esp_lcd_panel_handle_t panel;
static uint16_t *buf;

// 5x7 font: each char is 7 rows, low 5 bits = pixels (bit4 = leftmost)
static const uint8_t *glyph(char c)
{
    static const uint8_t digits[10][7] = {
        {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}, {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E},
        {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F}, {0x1F,0x02,0x04,0x02,0x01,0x11,0x0E},
        {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}, {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E},
        {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E}, {0x1F,0x01,0x02,0x04,0x08,0x08,0x08},
        {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}, {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C},
    };
    static const uint8_t dot[7]   = {0,0,0,0,0,0x0C,0x0C};
    static const uint8_t dash[7]  = {0,0,0,0x1F,0,0,0};
    static const uint8_t L[7]     = {0x10,0x10,0x10,0x10,0x10,0x10,0x1F};
    static const uint8_t U[7]     = {0x11,0x11,0x11,0x11,0x11,0x11,0x0E};
    static const uint8_t X[7]     = {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11};
    static const uint8_t A[7]     = {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11};
    static const uint8_t B[7]     = {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E};
    static const uint8_t D[7]     = {0x1C,0x12,0x11,0x11,0x11,0x12,0x1C};
    static const uint8_t G[7]     = {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F};
    static const uint8_t H[7]     = {0x11,0x11,0x11,0x1F,0x11,0x11,0x11};
    static const uint8_t I[7]     = {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E};
    static const uint8_t K[7]     = {0x11,0x12,0x14,0x18,0x14,0x12,0x11};
    static const uint8_t R[7]     = {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11};
    static const uint8_t T[7]     = {0x1F,0x04,0x04,0x04,0x04,0x04,0x04};
    static const uint8_t space[7] = {0};
    if (c >= '0' && c <= '9') return digits[c - '0'];
    switch (c) {
        case '.': return dot;  case '-': return dash;
        case 'L': return L;    case 'U': return U;   case 'X': return X;
        case 'A': return A;    case 'B': return B;   case 'D': return D;
        case 'G': return G;    case 'H': return H;   case 'I': return I;
        case 'K': return K;    case 'R': return R;   case 'T': return T;
        default:  return space;
    }
}

static inline uint16_t sw(uint16_t c) { return (c >> 8) | (c << 8); } // panel is big-endian

// Draw one line of text, centered horizontally, clearing the full row band
static void draw_text(int y, int scale, uint16_t fg, uint16_t bg, const char *s)
{
    int h = 7 * scale, cw = 6 * scale;            // 5px glyph + 1px gap
    int n = strlen(s), x0 = (LCD_W - n * cw + scale) / 2;
    uint16_t f = sw(fg), b = sw(bg);
    for (int i = 0; i < LCD_W * h; i++) buf[i] = b;
    for (int k = 0; k < n; k++) {
        const uint8_t *g = glyph(s[k]);
        for (int r = 0; r < 7; r++)
            for (int col = 0; col < 5; col++)
                if (g[r] & (0x10 >> col))
                    for (int dy = 0; dy < scale; dy++)
                        for (int dx = 0; dx < scale; dx++) {
                            int px = x0 + k * cw + col * scale + dx;
                            if (px >= 0 && px < LCD_W)
                                buf[(r * scale + dy) * LCD_W + px] = f;
                        }
    }
    esp_lcd_panel_draw_bitmap(panel, 0, y, LCD_W, y + h, buf);
}

static void clear(uint16_t color)
{
    for (int i = 0; i < LCD_W * BUF_ROWS; i++) buf[i] = sw(color);
    for (int y = 0; y < LCD_H; y += BUF_ROWS) {
        int y2 = y + BUF_ROWS > LCD_H ? LCD_H : y + BUF_ROWS;
        esp_lcd_panel_draw_bitmap(panel, 0, y, LCD_W, y2, buf);
    }
}

void lcd_show_lux(float lux, bool ok)
{
    char s[16];
    if (ok) snprintf(s, sizeof s, lux < 100 ? "%.1f" : "%.0f", lux);
    else    strcpy(s, "---");
    draw_text(LCD_H / 2 - 21, 6, ok ? YELLOW : RED, BLACK, s);
}

void lcd_show_status(const char *text, bool bright)
{
    static char last[16];
    if (strncmp(last, text, sizeof last - 1) == 0) return;   // only redraw on change
    strncpy(last, text, sizeof last - 1);
    draw_text(LCD_H / 2 + 45, 4, bright ? WHITE : CYAN, BLACK, text);
}

void lcd_start(void)
{
    gpio_config_t bl = { .pin_bit_mask = 1ULL << PIN_BL, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&bl);
    gpio_set_level(PIN_BL, 1);

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_MOSI, .miso_io_num = -1, .sclk_io_num = PIN_CLK,
        .quadwp_io_num = -1, .quadhd_io_num = -1,
        .max_transfer_sz = LCD_W * BUF_ROWS * 2,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io;
    esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = PIN_DC, .cs_gpio_num = PIN_CS,
        .pclk_hz = 20 * 1000 * 1000, .lcd_cmd_bits = 8, .lcd_param_bits = 8,
        .spi_mode = 0, .trans_queue_depth = 10,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_cfg, &io));

    esp_lcd_panel_dev_config_t pcfg = {
        .reset_gpio_num = PIN_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io, &pcfg, &panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel, true));
    static const struct { bool swap, mx, my; } rot[4] = {
        {false, false, false}, {true, true, false}, {false, true, true}, {true, false, true},
    };
    esp_lcd_panel_swap_xy(panel, rot[LCD_ROTATION].swap);
    esp_lcd_panel_mirror(panel, rot[LCD_ROTATION].mx, rot[LCD_ROTATION].my);
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel, true));

    buf = heap_caps_malloc(LCD_W * BUF_ROWS * 2, MALLOC_CAP_DMA);
    clear(BLACK);
    draw_text(LCD_H / 2 - 80, 4, CYAN, BLACK, "LUX");
    draw_text(LCD_H / 2 - 21, 6, GRAY, BLACK, "---");
}
