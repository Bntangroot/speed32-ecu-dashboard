#ifndef UI_SMOOTH_GFX_H
#define UI_SMOOTH_GFX_H

#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <math.h>

struct SmoothGlyph {
    uint16_t codepoint;
    uint32_t dataOffset;
    uint8_t  width;
    uint8_t  height;
    int8_t   xOffset;
    int8_t   yOffset;
    uint8_t  xAdvance;
};

struct SmoothFont {
    const uint8_t     *alphaData;
    const SmoothGlyph *glyphs;
    uint16_t           glyphCount;
    uint8_t            lineHeight;
    uint8_t            ascent;
};

static inline uint16_t blendRGB565(uint16_t bg, uint16_t fg, uint8_t alpha) {
    if (alpha == 0)   return bg;
    if (alpha == 255) return fg;

    uint16_t bgR = (bg >> 11) & 0x1F;
    uint16_t bgG = (bg >> 5)  & 0x3F;
    uint16_t bgB =  bg        & 0x1F;

    uint16_t fgR = (fg >> 11) & 0x1F;
    uint16_t fgG = (fg >> 5)  & 0x3F;
    uint16_t fgB =  fg        & 0x1F;

    uint16_t inv = (uint16_t)(255 - alpha);
    uint16_t outR = (uint16_t)((fgR * alpha + bgR * inv + 127) / 255);
    uint16_t outG = (uint16_t)((fgG * alpha + bgG * inv + 127) / 255);
    uint16_t outB = (uint16_t)((fgB * alpha + bgB * inv + 127) / 255);

    return (uint16_t)((outR << 11) | (outG << 5) | outB);
}

static inline void blendCanvasPixel(GFXcanvas16 &canvas, int16_t x, int16_t y, uint16_t fg, uint8_t alpha) {
    if (alpha == 0) return;
    int16_t w = canvas.width();
    int16_t h = canvas.height();
    if (x < 0 || y < 0 || x >= w || y >= h) return;

    uint16_t *buf = canvas.getBuffer();
    uint32_t idx = (uint32_t)y * (uint32_t)w + (uint32_t)x;
    buf[idx] = blendRGB565(buf[idx], fg, alpha);
}

static inline uint16_t nextUtf8Codepoint(const char *&p) {
    uint8_t c = (uint8_t)(*p++);
    if (c < 0x80) return c;
    if ((c & 0xE0) == 0xC0 && *p) {
        uint8_t c2 = (uint8_t)(*p++);
        return (uint16_t)(((c & 0x1F) << 6) | (c2 & 0x3F));
    }
    if ((c & 0xF0) == 0xE0 && p[0] && p[1]) {
        uint8_t c2 = (uint8_t)(*p++);
        uint8_t c3 = (uint8_t)(*p++);
        return (uint16_t)(((c & 0x0F) << 12) | ((c2 & 0x3F) << 6) | (c3 & 0x3F));
    }
    return '?';
}

static inline const SmoothGlyph *findSmoothGlyph(const SmoothFont &font, uint16_t cp) {
    for (uint16_t i = 0; i < font.glyphCount; i++) {
        if (pgm_read_word(&font.glyphs[i].codepoint) == cp) {
            return &font.glyphs[i];
        }
    }
    return nullptr;
}

static inline int16_t measureSmoothText(const SmoothFont &font, const char *str) {
    int16_t totalW = 0;
    const char *p = str;
    while (*p) {
        uint16_t cp = nextUtf8Codepoint(p);
        if (cp == ' ') {
            totalW += font.ascent / 3;
            continue;
        }
        const SmoothGlyph *g = findSmoothGlyph(font, cp);
        if (g) {
            totalW += pgm_read_byte(&g->xAdvance);
        }
    }
    return totalW;
}

static inline int16_t drawSmoothText(
    GFXcanvas16 &canvas,
    const SmoothFont &font,
    int16_t x,
    int16_t baselineY,
    const char *str,
    uint16_t color,
    uint8_t globalAlpha = 255
) {
    if (globalAlpha == 0) return x;
    int16_t cx = x;
    const char *p = str;

    while (*p) {
        uint16_t cp = nextUtf8Codepoint(p);
        if (cp == ' ') {
            cx += font.ascent / 3;
            continue;
        }
        const SmoothGlyph *g = findSmoothGlyph(font, cp);
        if (!g) continue;

        uint32_t offset = pgm_read_dword(&g->dataOffset);
        uint8_t  gw     = pgm_read_byte(&g->width);
        uint8_t  gh     = pgm_read_byte(&g->height);
        int8_t   xo     = (int8_t)pgm_read_byte(&g->xOffset);
        int8_t   yo     = (int8_t)pgm_read_byte(&g->yOffset);
        uint8_t  xAdv   = pgm_read_byte(&g->xAdvance);

        uint32_t pxIdx = 0;
        for (uint8_t yy = 0; yy < gh; yy++) {
            for (uint8_t xx = 0; xx < gw; xx++) {
                uint8_t packed = pgm_read_byte(&font.alphaData[offset + (pxIdx >> 1)]);
                uint8_t a4 = (pxIdx & 1) ? (packed & 0x0F) : ((packed >> 4) & 0x0F);
                pxIdx++;

                if (a4 > 0) {
                    uint8_t a8 = (uint8_t)(a4 * 17);
                    if (globalAlpha < 255) {
                        a8 = (uint8_t)(((uint16_t)a8 * globalAlpha + 127) / 255);
                    }
                    blendCanvasPixel(canvas, cx + xo + xx, baselineY + yo + yy, color, a8);
                }
            }
        }
        cx += xAdv;
    }
    return cx;
}

static inline void fillSmoothCircle(GFXcanvas16 &canvas, float cx, float cy, float r, uint16_t color, uint8_t globalAlpha = 255) {
    int16_t x0 = (int16_t)floorf(cx - r - 1.0f);
    int16_t x1 = (int16_t)ceilf(cx + r + 1.0f);
    int16_t y0 = (int16_t)floorf(cy - r - 1.0f);
    int16_t y1 = (int16_t)ceilf(cy + r + 1.0f);

    for (int16_t y = y0; y <= y1; y++) {
        float dy = (float)y - cy;
        for (int16_t x = x0; x <= x1; x++) {
            float dx = (float)x - cx;
            float dist = sqrtf(dx * dx + dy * dy) - r;
            if (dist <= -0.5f) {
                blendCanvasPixel(canvas, x, y, color, globalAlpha);
            } else if (dist < 0.5f) {
                float cov = 0.5f - dist;
                uint8_t a = (uint8_t)(cov * (float)globalAlpha + 0.5f);
                blendCanvasPixel(canvas, x, y, color, a);
            }
        }
    }
}

static inline void fillSmoothSlantedPill(
    GFXcanvas16 &canvas,
    float x, float y, float w, float h,
    float radius,
    float slantSlope,
    uint16_t color,
    uint8_t globalAlpha = 255
) {
    float cx = x + w * 0.5f;
    float cy = y + h * 0.5f;
    float hw = w * 0.5f - radius;
    float hh = h * 0.5f - radius;
    if (hw < 0.0f) hw = 0.0f;
    if (hh < 0.0f) hh = 0.0f;

    float maxShear = fabsf(slantSlope) * (h * 0.5f + 2.0f);
    int16_t x0 = (int16_t)floorf(x - maxShear - 2.0f);
    int16_t x1 = (int16_t)ceilf(x + w + maxShear + 2.0f);
    int16_t y0 = (int16_t)floorf(y - 2.0f);
    int16_t y1 = (int16_t)ceilf(y + h + 2.0f);

    for (int16_t py = y0; py <= y1; py++) {
        float dy = (float)py - cy;
        float shearX = dy * slantSlope;
        for (int16_t px = x0; px <= x1; px++) {
            float dx = ((float)px - cx) - shearX;
            float qx = fabsf(dx) - hw;
            float qy = fabsf(dy) - hh;
            float ox = (qx > 0.0f) ? qx : 0.0f;
            float oy = (qy > 0.0f) ? qy : 0.0f;
            float inside = (qx > qy) ? qx : qy;
            if (inside > 0.0f) inside = 0.0f;
            float dist = sqrtf(ox * ox + oy * oy) + inside - radius;

            if (dist <= -0.5f) {
                blendCanvasPixel(canvas, px, py, color, globalAlpha);
            } else if (dist < 0.5f) {
                float cov = 0.5f - dist;
                uint8_t a = (uint8_t)(cov * (float)globalAlpha + 0.5f);
                blendCanvasPixel(canvas, px, py, color, a);
            }
        }
    }
}

static inline void fillSmoothTriangle(
    GFXcanvas16 &canvas,
    float x0, float y0,
    float x1, float y1,
    float x2, float y2,
    uint16_t color,
    uint8_t globalAlpha = 255
) {
    float minX = fminf(x0, fminf(x1, x2));
    float maxX = fmaxf(x0, fmaxf(x1, x2));
    float minY = fminf(y0, fminf(y1, y2));
    float maxY = fmaxf(y0, fmaxf(y1, y2));

    float area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
    float sign = (area >= 0.0f) ? 1.0f : -1.0f;

    float e0x = x1 - x0, e0y = y1 - y0; float l0 = sqrtf(e0x * e0x + e0y * e0y);
    float e1x = x2 - x1, e1y = y2 - y1; float l1 = sqrtf(e1x * e1x + e1y * e1y);
    float e2x = x0 - x2, e2y = y0 - y2; float l2 = sqrtf(e2x * e2x + e2y * e2y);
    if (l0 < 0.01f || l1 < 0.01f || l2 < 0.01f) return;

    int16_t ix0 = (int16_t)floorf(minX - 1.0f);
    int16_t ix1 = (int16_t)ceilf(maxX + 1.0f);
    int16_t iy0 = (int16_t)floorf(minY - 1.0f);
    int16_t iy1 = (int16_t)ceilf(maxY + 1.0f);

    for (int16_t py = iy0; py <= iy1; py++) {
        for (int16_t px = ix0; px <= ix1; px++) {
            float d0 = sign * ((px - x0) * e0y - (py - y0) * e0x) / l0;
            float d1 = sign * ((px - x1) * e1y - (py - y1) * e1x) / l1;
            float d2 = sign * ((px - x2) * e2y - (py - y2) * e2x) / l2;
            float d = fmaxf(d0, fmaxf(d1, d2));

            if (d <= -0.5f) {
                blendCanvasPixel(canvas, px, py, color, globalAlpha);
            } else if (d < 0.5f) {
                float cov = 0.5f - d;
                uint8_t a = (uint8_t)(cov * (float)globalAlpha + 0.5f);
                blendCanvasPixel(canvas, px, py, color, a);
            }
        }
    }
}

#endif
