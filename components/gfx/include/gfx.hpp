#pragma once
// Minimal band-based 2D renderer.
//
// A Canvas is a window onto ONE horizontal band of the screen (e.g. rows 48..71).
// Every primitive takes absolute screen coordinates and clips itself to the
// band, so scene code draws the whole frame "as if" it had a full framebuffer
// and the band loop calls it once per band. Shapes outside the band exit early.
//
// Colors are stored pre-byte-swapped (the panel expects big-endian RGB565),
// so solid fills are a plain 16-bit store with no per-pixel conversion.
#include <cstdint>
#include <cmath>
#include <algorithm>

namespace gfx {

using Color = uint16_t;   // RGB565, byte-swapped for the panel

constexpr uint16_t swap16(uint16_t c) { return static_cast<uint16_t>((c >> 8) | (c << 8)); }

constexpr Color rgb(uint8_t r, uint8_t g, uint8_t b)
{
    return swap16(static_cast<uint16_t>(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)));
}

// Mix b over a. alpha = 0 -> a, 255 -> b.
inline Color blend(Color a, Color b, uint8_t alpha)
{
    const int x = swap16(a), y = swap16(b);
    const int ar = x >> 11, ag = (x >> 5) & 0x3F, ab = x & 0x1F;
    const int br = y >> 11, bg = (y >> 5) & 0x3F, bb = y & 0x1F;
    const int r = ar + (((br - ar) * alpha) >> 8);
    const int g = ag + (((bg - ag) * alpha) >> 8);
    const int bl = ab + (((bb - ab) * alpha) >> 8);
    return swap16(static_cast<uint16_t>((r << 11) | (g << 5) | bl));
}

// Linear interpolation between two colors, t in [0,1].
inline Color lerp(Color a, Color b, float t)
{
    return blend(a, b, static_cast<uint8_t>(std::clamp(t, 0.0f, 1.0f) * 255.0f));
}

struct Canvas {
    uint16_t* px;   // band buffer
    int width;
    int y0;         // first screen row in this band
    int rows;       // number of rows in this band

    int y1() const { return y0 + rows; }   // exclusive
    bool overlaps(float top, float bottom) const { return bottom >= y0 && top < y1(); }
    uint16_t* row(int y) { return px + (y - y0) * width; }

    void hspan(int xa, int xb, int y, Color c)
    {
        if (y < y0 || y >= y1()) return;
        xa = std::max(xa, 0);
        xb = std::min(xb, width - 1);
        if (xa > xb) return;
        uint16_t* p = row(y) + xa;
        for (int x = xa; x <= xb; ++x) *p++ = c;
    }

    void hspanBlend(int xa, int xb, int y, Color c, uint8_t alpha)
    {
        if (alpha == 255) return hspan(xa, xb, y, c);
        if (y < y0 || y >= y1()) return;
        xa = std::max(xa, 0);
        xb = std::min(xb, width - 1);
        uint16_t* p = row(y) + xa;
        for (int x = xa; x <= xb; ++x, ++p) *p = blend(*p, c, alpha);
    }

    void pixel(int x, int y, Color c)
    {
        if (x >= 0 && x < width && y >= y0 && y < y1()) row(y)[x] = c;
    }

    void pixelBlend(int x, int y, Color c, uint8_t alpha)
    {
        if (x >= 0 && x < width && y >= y0 && y < y1()) {
            uint16_t* p = row(y) + x;
            *p = blend(*p, c, alpha);
        }
    }

    void fillRect(int x, int y, int w, int h, Color c)
    {
        int ya = std::max(y, y0), yb = std::min(y + h, y1());
        for (int yy = ya; yy < yb; ++yy) hspan(x, x + w - 1, yy, c);
    }

    void fillEllipse(float cx, float cy, float rx, float ry, Color c, uint8_t alpha = 255)
    {
        if (rx < 0.5f || ry < 0.5f || !overlaps(cy - ry, cy + ry)) return;
        int ya = std::max((int)std::ceil(cy - ry), y0);
        int yb = std::min((int)std::floor(cy + ry), y1() - 1);
        float invRy = 1.0f / ry;
        for (int y = ya; y <= yb; ++y) {
            float d = (y - cy) * invRy;
            float k = 1.0f - d * d;
            if (k <= 0.0f) continue;
            float dx = rx * std::sqrt(k);
            hspanBlend((int)std::lround(cx - dx), (int)std::lround(cx + dx), y, c, alpha);
        }
    }

    // Ellipse restricted to screen rows [yMin, yMax] - used for eyelids.
    void fillEllipseRows(float cx, float cy, float rx, float ry, float yMin, float yMax, Color c)
    {
        if (rx < 0.5f || ry < 0.5f || yMax < yMin) return;
        float top = std::max(cy - ry, yMin), bot = std::min(cy + ry, yMax);
        if (!overlaps(top, bot)) return;
        int ya = std::max((int)std::ceil(top), y0);
        int yb = std::min((int)std::floor(bot), y1() - 1);
        for (int y = ya; y <= yb; ++y) {
            float d = (y - cy) / ry, k = 1.0f - d * d;
            if (k <= 0.0f) continue;
            float dx = rx * std::sqrt(k);
            hspan((int)std::lround(cx - dx), (int)std::lround(cx + dx), y, c);
        }
    }

    void fillCircle(float cx, float cy, float r, Color c, uint8_t alpha = 255)
    {
        fillEllipse(cx, cy, r, r, c, alpha);
    }

    void fillTriangle(float x0, float y0_, float x1, float y1_, float x2, float y2_, Color c, uint8_t alpha = 255)
    {
        float top = std::min({y0_, y1_, y2_}), bot = std::max({y0_, y1_, y2_});
        if (!overlaps(top, bot)) return;
        int ya = std::max((int)std::ceil(top), y0);
        int yb = std::min((int)std::floor(bot), y1() - 1);
        const float xs[3] = {x0, x1, x2}, ys[3] = {y0_, y1_, y2_};
        for (int y = ya; y <= yb; ++y) {
            float fy = (float)y, lo = 1e9f, hi = -1e9f;
            for (int e = 0; e < 3; ++e) {
                float ax = xs[e], ay = ys[e], bx = xs[(e + 1) % 3], by = ys[(e + 1) % 3];
                if ((fy < ay && fy < by) || (fy > ay && fy > by) || ay == by) continue;
                float x = ax + (fy - ay) * (bx - ax) / (by - ay);
                lo = std::min(lo, x);
                hi = std::max(hi, x);
            }
            if (lo <= hi) hspanBlend((int)std::lround(lo), (int)std::lround(hi), y, c, alpha);
        }
    }

    // 5x7 bitmap text; returns width in pixels.
    int text(int x, int y, int scale, Color c, const char* s);
};

}  // namespace gfx
