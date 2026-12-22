#ifndef GRAPHICS_H
#define GRAPHICS_H

#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

#define TFT_DC      2
#define TFT_CS      5
#define TFT_RST     4

#define TFT_WIDTH   320
#define TFT_HEIGHT  240

#define TFT_FIX_COLOR_ORDER_RGB   0

#define TFT_FIX_INVERT_DISPLAY    0

#define TFT_FIX_SWAP_BYTES        0

static constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

static inline uint16_t lerpColor565(uint16_t c1, uint16_t c2, float t) {
    if (t <= 0.0f) return c1;
    if (t >= 1.0f) return c2;

    uint8_t r1 = (c1 >> 11) & 0x1F;
    uint8_t g1 = (c1 >> 5)  & 0x3F;
    uint8_t b1 =  c1        & 0x1F;

    uint8_t r2 = (c2 >> 11) & 0x1F;
    uint8_t g2 = (c2 >> 5)  & 0x3F;
    uint8_t b2 =  c2        & 0x1F;

    uint8_t r = (uint8_t)(r1 + (r2 - r1) * t + 0.5f);
    uint8_t g = (uint8_t)(g1 + (g2 - g1) * t + 0.5f);
    uint8_t b = (uint8_t)(b1 + (b2 - b1) * t + 0.5f);

    return (uint16_t)((r << 11) | (g << 5) | b);
}

static inline void pushCanvas16(Adafruit_ILI9341 &display, int16_t x, int16_t y, GFXcanvas16 &canvas) {
    uint16_t *buf = canvas.getBuffer();
    if (buf == nullptr) return;
    int16_t w = canvas.width();
    int16_t h = canvas.height();
    uint32_t total = (uint32_t)w * (uint32_t)h;
#if TFT_FIX_SWAP_BYTES
    for (uint32_t i = 0; i < total; i++) {
        uint16_t v = buf[i];
        buf[i] = (uint16_t)((v >> 8) | (v << 8));
    }
#endif
    display.startWrite();
    display.setAddrWindow(x, y, w, h);
    display.writePixels(buf, total, true, false);
    display.endWrite();
}

static constexpr uint16_t COL_BG          = 0x0000;
static constexpr uint16_t COL_BAR_DIM     = rgb565(32,  32,  32);
static constexpr uint16_t COL_DIVIDER     = rgb565(40,  40,  40);
static constexpr uint16_t COL_MUTED       = rgb565(84,  84,  84);
static constexpr uint16_t COL_LABEL       = rgb565(128, 128, 128);
static constexpr uint16_t COL_UNIT        = rgb565(160, 160, 160);
static constexpr uint16_t COL_OFF_WHITE   = rgb565(232, 232, 232);
static constexpr uint16_t COL_WHITE       = 0xFFFF;
static constexpr uint16_t COL_TEMP_COLD   = rgb565(0,   180, 255);
static constexpr uint16_t COL_TEMP_NORM   = rgb565(232, 232, 232);
static constexpr uint16_t COL_TEMP_OPT    = rgb565(0,   224, 96);
static constexpr uint16_t COL_AMBER       = rgb565(255, 190, 0);
static constexpr uint16_t COL_RED         = 0xF800;
static constexpr uint16_t COL_RED_BRIGHT  = 0xF800;

extern Adafruit_ILI9341 tft;

void setupDisplay();

#endif
