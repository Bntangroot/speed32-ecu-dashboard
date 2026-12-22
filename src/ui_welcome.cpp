#include "ui_welcome.h"
#include "graphics.h"
#include "ui_smooth_gfx.h"
#include "ui_smooth_fonts.h"

static void scaleRGB565Buffer(const uint16_t *src, uint16_t *dst, uint32_t count, uint8_t alpha) {
    if (alpha == 0) {
        memset(dst, 0, count * sizeof(uint16_t));
        return;
    }
    if (alpha == 255) {
        memcpy(dst, src, count * sizeof(uint16_t));
        return;
    }
    uint16_t a = alpha;
    for (uint32_t i = 0; i < count; i++) {
        uint16_t c = src[i];
        if (c == 0) {
            dst[i] = 0;
            continue;
        }
        uint16_t r = (((c >> 11) & 0x1F) * a + 127) / 255;
        uint16_t g = (((c >> 5)  & 0x3F) * a + 127) / 255;
        uint16_t b = (( c        & 0x1F) * a + 127) / 255;
        dst[i] = (uint16_t)((r << 11) | (g << 5) | b);
    }
}

static void buildCheckeredBandOnce(GFXcanvas16 &strip, bool isTopLeft) {
    strip.fillScreen(COL_BG);

    const float tileW = 22.0f;
    const float tileH = 14.0f;
    const float slant = -0.36f;

    for (int r = 0; r < 4; r++) {
        float y = (float)r * tileH;
        for (int c = 0; c < 7; c++) {
            if (((r + c) & 1) != 0) continue;

            float colFade = isTopLeft
                ? (1.0f - ((float)c / 6.5f) * 0.60f)
                : (0.40f + ((float)c / 6.0f) * 0.60f);
            float rowFade = isTopLeft
                ? (1.0f - ((float)r / 4.2f) * 0.25f)
                : (0.75f + ((float)r / 3.5f) * 0.25f);

            uint8_t shade = (uint8_t)(46.0f * colFade * rowFade);
            if (shade < 24) shade = 24;
            uint16_t tileCol = rgb565(shade, shade, shade);

            float rowShear = (float)(3 - r) * 5.0f;
            float x = (isTopLeft ? (-14.0f + c * tileW) : (164.0f + c * tileW)) + rowShear;

            fillSmoothSlantedPill(strip, x, y, tileW - 1.5f, tileH - 1.5f, 1.0f, slant, tileCol, 255);
        }
    }

    uint16_t railCol = rgb565(48, 48, 48);
    if (isTopLeft) {
        strip.drawFastHLine(196, 18, 96, railCol);
        fillSmoothSlantedPill(strip, 296.0f, 16.0f, 10.0f, 4.0f, 1.0f, slant, COL_RED, 255);
    } else {
        fillSmoothSlantedPill(strip, 14.0f, 36.0f, 10.0f, 4.0f, 1.0f, slant, COL_OFF_WHITE, 255);
        strip.drawFastHLine(28, 38, 96, railCol);
    }
}

static void buildLogoBandOnce(GFXcanvas16 &canvas) {
    canvas.fillScreen(COL_BG);

    int16_t wSpeed = measureSmoothText(FONT_LOGO_SPEED32, "SPEED");
    int16_t w32    = measureSmoothText(FONT_LOGO_SPEED32, "32");
    int16_t totalW = wSpeed + 4 + w32;
    int16_t startX = (canvas.width() - totalW) / 2;
    int16_t baseY  = 52;

    drawSmoothText(canvas, FONT_LOGO_SPEED32, startX, baseY, "SPEED", COL_WHITE, 255);
    drawSmoothText(canvas, FONT_LOGO_SPEED32, startX + wSpeed + 4, baseY, "32", COL_RED, 255);

    fillSmoothSlantedPill(canvas, (float)(startX + 4), 63.0f, (float)(wSpeed - 6), 3.0f, 1.2f, -0.35f, COL_OFF_WHITE, 255);
    fillSmoothSlantedPill(canvas, (float)(startX + wSpeed + 5), 63.0f, (float)(w32 - 2), 3.0f, 1.2f, -0.35f, COL_RED, 255);

    const char *sub = "HONDA PGM-FI  •  10HZ TELEMETRY";
    int16_t subW = measureSmoothText(FONT_LABEL_SM, sub);
    drawSmoothText(canvas, FONT_LABEL_SM, (canvas.width() - subW) / 2, 82, sub, COL_LABEL, 255);
}

void showWelcomeScreen(Adafruit_ILI9341 &display) {
    display.fillScreen(COL_BG);

    GFXcanvas16 logoBase(280, 96);
    GFXcanvas16 logoFrame(280, 96);
    if (logoBase.getBuffer() == nullptr || logoFrame.getBuffer() == nullptr) return;
    buildLogoBandOnce(logoBase);

    GFXcanvas16 bandCanvas(320, 56);
    bool hasBand = (bandCanvas.getBuffer() != nullptr);

    const uint32_t logoPixels = 280UL * 96UL;
    for (int i = 1; i <= 12; i++) {
        float t = (float)i / 12.0f;
        float eased = 1.0f - (1.0f - t) * (1.0f - t);
        uint8_t alpha = (uint8_t)(eased * 255.0f + 0.5f);
        scaleRGB565Buffer(logoBase.getBuffer(), logoFrame.getBuffer(), logoPixels, alpha);
        pushCanvas16(display, 20, 72, logoFrame);
        delay(12);
    }

    if (hasBand) {
        buildCheckeredBandOnce(bandCanvas, true);
        pushCanvas16(display, 0, 0, bandCanvas);
        buildCheckeredBandOnce(bandCanvas, false);
        pushCanvas16(display, 0, 184, bandCanvas);
    }

    delay(1000);

    display.fillRect(0, 0, 320, 56, COL_BG);
    display.fillRect(0, 184, 320, 56, COL_BG);
    for (int i = 7; i >= 0; i--) {
        uint8_t alpha = (uint8_t)(((float)i / 8.0f) * 255.0f + 0.5f);
        scaleRGB565Buffer(logoBase.getBuffer(), logoFrame.getBuffer(), logoPixels, alpha);
        pushCanvas16(display, 20, 72, logoFrame);
        delay(10);
    }

    display.fillScreen(COL_BG);
}
