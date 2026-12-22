#include "ui_dashboard.h"
#include "graphics.h"
#include "ui_smooth_gfx.h"
#include "ui_smooth_fonts.h"

static constexpr float    TEMP_OVERHEAT_C = 100.0f;
static constexpr float    BATT_LOW_V      = 12.0f;
static constexpr float    BATT_CRIT_LOW_V = 11.2f;
static constexpr float    BATT_HIGH_V     = 15.0f;
static constexpr uint16_t RPM_REDLINE     = 9000;

struct DashboardCache {
    bool     initialized;
    int      speedKmh;
    int      ecuVssKmh;
    bool     hasEcuVss;
    int      tempSegs;
    bool     tempOverheat;
    int      ntcTempInt;
    char     tempLabel[4];
    int      battTenths;
    int      battAlert;
    int      tpsInt;
    int      iatInt;
    bool     hasIat;
    uint16_t rpmDisplay;
    uint32_t gpsSats;
    bool     gpsLock;
    bool     gpsDetected;
    bool     sdRecording;
    int      warnState;
    char     profileTag[8];
    char     gpsDiagLine[40];
    uint16_t gpsDiagCol;
};

static DashboardCache uiCache;

static void renderTopRightStatus(
    Adafruit_ILI9341 &display,
    bool gpsLock,
    bool gpsDetected,
    uint32_t gpsSats,
    bool sdRecording
) {
    GFXcanvas16 canvas(118, 20);
    if (canvas.getBuffer() == nullptr) return;
    canvas.fillScreen(COL_BG);

    char gpsBuf[16];
    if (gpsLock) {
        snprintf(gpsBuf, sizeof(gpsBuf), "GPS %lu", (unsigned long)gpsSats);
        fillSmoothCircle(canvas, 6.0f, 10.0f, 2.6f, COL_OFF_WHITE);
        drawSmoothText(canvas, FONT_LABEL_SM, 13, 14, gpsBuf, COL_UNIT);
    } else if (gpsDetected) {

        snprintf(gpsBuf, sizeof(gpsBuf), "GPS %lu", (unsigned long)gpsSats);
        fillSmoothCircle(canvas, 6.0f, 10.0f, 2.6f, COL_AMBER);
        drawSmoothText(canvas, FONT_LABEL_SM, 13, 14, gpsBuf, COL_AMBER);
    } else {

        snprintf(gpsBuf, sizeof(gpsBuf), "GPS --");
        fillSmoothCircle(canvas, 6.0f, 10.0f, 2.4f, COL_MUTED);
        drawSmoothText(canvas, FONT_LABEL_SM, 13, 14, gpsBuf, COL_MUTED);
    }

    if (sdRecording) {
        fillSmoothCircle(canvas, 78.0f, 10.0f, 3.0f, COL_RED_BRIGHT);
        drawSmoothText(canvas, FONT_LABEL_SM, 86, 14, "REC", COL_OFF_WHITE);
    } else {
        fillSmoothCircle(canvas, 78.0f, 10.0f, 2.4f, COL_MUTED);
        drawSmoothText(canvas, FONT_LABEL_SM, 86, 14, "OFF", COL_MUTED);
    }

    pushCanvas16(display, 196, 4, canvas);
}

static void renderTopCenterSlot(
    Adafruit_ILI9341 &display,
    int warnState,
    const char *profileTag
) {
    GFXcanvas16 canvas(96, 20);
    if (canvas.getBuffer() == nullptr) return;
    canvas.fillScreen(COL_BG);

    if (warnState != 0) {
        uint16_t iconCol = (warnState == 2) ? COL_AMBER : COL_RED_BRIGHT;
        uint16_t txtCol  = (warnState == 2) ? COL_AMBER : COL_RED_BRIGHT;

        fillSmoothTriangle(canvas, 11.0f, 3.0f, 3.0f, 16.5f, 19.0f, 16.5f, iconCol);
        canvas.fillRect(10, 7, 2, 5, COL_BG);
        canvas.fillRect(10, 13, 2, 2, COL_BG);

        const char *msg = (warnState == 1) ? "OVERHEAT" : (warnState == 2) ? "LOW BATT" : "WARNING";
        drawSmoothText(canvas, FONT_LABEL_SM, 23, 14, msg, txtCol);
    } else if (profileTag != nullptr && profileTag[0] != '\0') {
        int16_t w = measureSmoothText(FONT_LABEL_SM, profileTag);
        int16_t x = (96 - w) / 2;
        if (x < 2) x = 2;
        drawSmoothText(canvas, FONT_LABEL_SM, x, 14, profileTag, COL_LABEL);
    }

    pushCanvas16(display, 98, 4, canvas);
}

static void renderTempColumn(
    Adafruit_ILI9341 &display,
    int activeSegs,
    int tempInt,
    bool hasTemp,
    bool overheat,
    const char *tempLabel
) {
    GFXcanvas16 canvas(54, 134);
    if (canvas.getBuffer() == nullptr) return;
    canvas.fillScreen(COL_BG);

    drawSmoothText(canvas, FONT_LABEL_SM, 12, 10, "H", overheat ? COL_RED_BRIGHT : COL_RED);
    drawSmoothText(canvas, FONT_LABEL_SM, 6, 108, "C", COL_TEMP_COLD);
    if (tempLabel != nullptr && tempLabel[0] != '\0') {
        drawSmoothText(canvas, FONT_LABEL_SM, 22, 108, tempLabel, COL_LABEL);
    }

    for (int i = 0; i < 9; i++) {
        float yPos   = 91.0f - (float)i * 9.5f;
        float curveX = 6.0f + (float)i * 0.65f;
        float barW   = 15.0f + (float)i * 1.15f;
        float barH   = 5.5f;

        bool isLit = hasTemp && (i < activeSegs);
        uint16_t segCol = COL_BAR_DIM;

        if (isLit) {
            if (overheat && i >= 6) {
                segCol = COL_RED_BRIGHT;
            } else if (i <= 1) {
                segCol = COL_TEMP_COLD;
            } else if (i <= 3) {
                segCol = COL_TEMP_NORM;
            } else if (i <= 6) {
                segCol = COL_TEMP_OPT;
            } else {
                segCol = COL_RED_BRIGHT;
            }
        }

        fillSmoothSlantedPill(canvas, curveX, yPos, barW, barH, 2.2f, -0.30f, segCol);
    }

    char buf[12];
    if (hasTemp) {
        snprintf(buf, sizeof(buf), "%d\xC2\xB0" "C", tempInt);
    } else {
        strlcpy(buf, "--", sizeof(buf));
    }
    uint16_t valCol = !hasTemp ? COL_MUTED : (overheat ? COL_RED_BRIGHT : COL_OFF_WHITE);
    drawSmoothText(canvas, FONT_TEMP_VAL, 4, 128, buf, valCol);

    pushCanvas16(display, 10, 32, canvas);
}

static void renderHeroSpeed(Adafruit_ILI9341 &display, int speedKmh) {
    GFXcanvas16 canvas(184, 110);
    if (canvas.getBuffer() == nullptr) return;
    canvas.fillScreen(COL_BG);

    int s = speedKmh;
    if (s < 0) s = 0;
    if (s > 299) s = 299;

    char buf[8];
    snprintf(buf, sizeof(buf), "%d", s);

    int16_t textW = measureSmoothText(FONT_HERO_SPEED, buf);
    int16_t drawX = 174 - textW;
    if (drawX < 4) drawX = 4;

    drawSmoothText(canvas, FONT_HERO_SPEED, drawX, 94, buf, COL_WHITE);

    pushCanvas16(display, 68, 42, canvas);
}

static void renderDynamicVssColumn(
    Adafruit_ILI9341 &display,
    bool hasEcuVss,
    int vssKmh
) {
    GFXcanvas16 canvas(64, 62);
    if (canvas.getBuffer() == nullptr) return;
    canvas.fillScreen(COL_BG);

    if (hasEcuVss) {

        canvas.drawFastVLine(2, 6, 50, COL_DIVIDER);

        int s = vssKmh;
        if (s < 0) s = 0;
        if (s > 299) s = 299;

        const int16_t boxX = 6;
        const int16_t boxW = 56;

        int16_t lblW = measureSmoothText(FONT_LABEL_SM, "VSS");
        drawSmoothText(canvas, FONT_LABEL_SM, boxX + (boxW - lblW) / 2, 14, "VSS", COL_LABEL);

        char valBuf[8];
        snprintf(valBuf, sizeof(valBuf), "%d", s);
        int16_t valW = measureSmoothText(FONT_TELEM_VAL, valBuf);
        int16_t valX = boxX + (boxW - valW) / 2;
        if (valX < boxX) valX = boxX;
        drawSmoothText(canvas, FONT_TELEM_VAL, valX, 39, valBuf, COL_OFF_WHITE);

        int16_t unitW = measureSmoothText(FONT_LABEL_SM, "KM/H");
        drawSmoothText(canvas, FONT_LABEL_SM, boxX + (boxW - unitW) / 2, 55, "KM/H", COL_MUTED);
    }

    pushCanvas16(display, 252, 46, canvas);
}

static void renderGpsDiagStrip(
    Adafruit_ILI9341 &display,
    const char *text,
    uint16_t color
) {
    GFXcanvas16 canvas(246, 19);
    if (canvas.getBuffer() == nullptr) return;
    canvas.fillScreen(COL_BG);

    if (text != nullptr && text[0] != '\0') {
        int16_t w = measureSmoothText(FONT_LABEL_SM, text);
        int16_t x = (246 - w) / 2;
        if (x < 2) x = 2;
        drawSmoothText(canvas, FONT_LABEL_SM, x, 13, text, color);
    }

    pushCanvas16(display, 68, 153, canvas);
}

static void renderBottomCell(
    Adafruit_ILI9341 &display,
    int16_t cellX,
    const char *label,
    const char *valueStr,
    const char *unitStr,
    uint16_t valColor,
    uint16_t unitColor
) {
    GFXcanvas16 canvas(78, 54);
    if (canvas.getBuffer() == nullptr) return;
    canvas.fillScreen(COL_BG);

    int16_t lblW = measureSmoothText(FONT_LABEL_SM, label);
    drawSmoothText(canvas, FONT_LABEL_SM, (78 - lblW) / 2, 13, label, COL_LABEL);

    int16_t valW  = measureSmoothText(FONT_TELEM_VAL, valueStr);
    int16_t unitW = (unitStr && unitStr[0]) ? measureSmoothText(FONT_UNIT_SM, unitStr) : 0;
    int16_t gap   = (unitW > 0) ? 2 : 0;
    int16_t total = valW + gap + unitW;
    int16_t startX = (78 - total) / 2;
    if (startX < 2) startX = 2;

    drawSmoothText(canvas, FONT_TELEM_VAL, startX, 42, valueStr, valColor);
    if (unitW > 0) {
        drawSmoothText(canvas, FONT_UNIT_SM, startX + valW + gap, 42, unitStr, unitColor);
    }

    pushCanvas16(display, cellX, 180, canvas);
}

void initDashboardUI(Adafruit_ILI9341 &display) {
    display.fillScreen(COL_BG);

    {
        GFXcanvas16 brand(84, 20);
        if (brand.getBuffer() != nullptr) {
            brand.fillScreen(COL_BG);
            int16_t wSpd = measureSmoothText(FONT_BRAND_SM, "SPEED");
            drawSmoothText(brand, FONT_BRAND_SM, 2, 15, "SPEED", COL_OFF_WHITE);
            drawSmoothText(brand, FONT_BRAND_SM, 2 + wSpd + 1, 15, "32", COL_RED);
            pushCanvas16(display, 12, 4, brand);
        }
    }

    {
        GFXcanvas16 unit(52, 24);
        if (unit.getBuffer() != nullptr) {
            unit.fillScreen(COL_BG);
            drawSmoothText(unit, FONT_UNIT_MD, 2, 18, "km/h", COL_UNIT);
            pushCanvas16(display, 256, 118, unit);
        }
    }

    display.drawFastHLine(14, 174, 292, COL_DIVIDER);
    display.drawFastVLine(80,  188, 36, COL_DIVIDER);
    display.drawFastVLine(160, 188, 36, COL_DIVIDER);
    display.drawFastVLine(240, 188, 36, COL_DIVIDER);

    uiCache.initialized  = false;
    uiCache.speedKmh     = -999;
    uiCache.ecuVssKmh    = -999;
    uiCache.hasEcuVss    = false;
    uiCache.tempSegs     = -1;
    uiCache.tempOverheat = false;
    uiCache.ntcTempInt   = -999;
    uiCache.tempLabel[0] = '\0';
    uiCache.battTenths   = -999;
    uiCache.battAlert    = -99;
    uiCache.tpsInt       = -999;
    uiCache.iatInt       = -999;
    uiCache.hasIat       = false;
    uiCache.rpmDisplay   = 65535;
    uiCache.gpsSats      = 9999;
    uiCache.gpsLock      = false;
    uiCache.gpsDetected  = false;
    uiCache.sdRecording  = false;
    uiCache.warnState    = -1;
    uiCache.profileTag[0]= '\0';
    uiCache.gpsDiagLine[0] = '\0';
    uiCache.gpsDiagCol   = 0;
}

void updateDashboardUI(Adafruit_ILI9341 &display, const DashboardTelemetry &data) {
    bool forceAll = !uiCache.initialized;

    if (forceAll ||
        data.gpsLock     != uiCache.gpsLock ||
        data.gpsDetected != uiCache.gpsDetected ||
        data.gpsSats     != uiCache.gpsSats ||
        data.sdRecording != uiCache.sdRecording)
    {
        renderTopRightStatus(display, data.gpsLock, data.gpsDetected, data.gpsSats, data.sdRecording);
        uiCache.gpsLock     = data.gpsLock;
        uiCache.gpsDetected = data.gpsDetected;
        uiCache.gpsSats     = data.gpsSats;
        uiCache.sdRecording = data.sdRecording;
    }

    int speedInt = (data.speedKmh < 0) ? 0 : data.speedKmh;
    if (forceAll || speedInt != uiCache.speedKmh) {
        renderHeroSpeed(display, speedInt);
        uiCache.speedKmh = speedInt;
    }

    int vssInt = (data.ecuVssKmh < 0) ? 0 : data.ecuVssKmh;
    if (forceAll ||
        data.hasEcuVss != uiCache.hasEcuVss ||
        (data.hasEcuVss && vssInt != uiCache.ecuVssKmh))
    {
        renderDynamicVssColumn(display, data.hasEcuVss, vssInt);
        uiCache.hasEcuVss = data.hasEcuVss;
        uiCache.ecuVssKmh = vssInt;
    }

    float warnC = (data.tempWarnC > 50.0f) ? data.tempWarnC : TEMP_OVERHEAT_C;
    bool tempValid    = data.hasTemp && !isnan(data.ntcTempC);
    bool tempOverheat = tempValid && (data.ntcTempC > warnC);
    float segStep = (warnC - 36.0f) / 8.0f;
    if (segStep < 4.0f) segStep = 8.5f;
    int tempSegs = tempValid ? (int)((data.ntcTempC - 36.0f) / segStep + 0.5f) : 0;
    if (tempSegs < 0) tempSegs = 0;
    if (tempSegs > 9) tempSegs = 9;
    if (tempOverheat) tempSegs = 9;

    const char *tLbl = (data.tempLabel[0] != '\0') ? data.tempLabel : "--";
    int tempInt = tempValid ? (int)(data.ntcTempC + (data.ntcTempC >= 0 ? 0.5f : -0.5f)) : -998;
    if (forceAll ||
        tempSegs     != uiCache.tempSegs ||
        tempInt      != uiCache.ntcTempInt ||
        tempOverheat != uiCache.tempOverheat ||
        strcmp(tLbl, uiCache.tempLabel) != 0)
    {
        renderTempColumn(display, tempSegs, tempInt, tempValid, tempOverheat, tLbl);
        uiCache.tempSegs     = tempSegs;
        uiCache.ntcTempInt   = tempInt;
        uiCache.tempOverheat = tempOverheat;
        strlcpy(uiCache.tempLabel, tLbl, sizeof(uiCache.tempLabel));
    }

    int battTenths = (int)(data.battVolts * 10.0f + 0.5f);
    int battAlert  = 0;
    if (data.battVolts <= 0.5f) {
        battAlert = -1;
    } else if (data.battVolts > BATT_HIGH_V || data.battVolts < BATT_CRIT_LOW_V) {
        battAlert = 2;
    } else if (data.battVolts < BATT_LOW_V) {
        battAlert = 1;
    }

    if (forceAll || battTenths != uiCache.battTenths || battAlert != uiCache.battAlert) {
        char buf[10];
        snprintf(buf, sizeof(buf), "%.1f", (float)battTenths / 10.0f);

        uint16_t valCol  = COL_WHITE;
        uint16_t unitCol = COL_UNIT;
        if (battAlert == 1) {
            valCol  = COL_AMBER;
            unitCol = COL_AMBER;
        } else if (battAlert == 2) {
            valCol  = COL_RED_BRIGHT;
            unitCol = COL_RED_BRIGHT;
        } else if (battAlert == -1) {
            valCol  = COL_MUTED;
            unitCol = COL_MUTED;
        }

        renderBottomCell(display, 1, "BATT", buf, "V", valCol, unitCol);
        uiCache.battTenths = battTenths;
        uiCache.battAlert  = battAlert;
    }

    int tpsInt = (int)(data.tpsPercent + 0.5f);
    if (tpsInt < 0) tpsInt = 0;
    if (tpsInt > 100) tpsInt = 100;
    if (forceAll || tpsInt != uiCache.tpsInt) {
        char buf[8];
        snprintf(buf, sizeof(buf), "%d", tpsInt);
        renderBottomCell(display, 81, "TPS", buf, "%", COL_WHITE, COL_UNIT);
        uiCache.tpsInt = tpsInt;
    }

    int iatInt = (int)(data.iatTempC + (data.iatTempC >= 0 ? 0.5f : -0.5f));
    if (forceAll || data.hasIat != uiCache.hasIat || (data.hasIat && iatInt != uiCache.iatInt)) {
        if (data.hasIat) {
            char buf[8];
            snprintf(buf, sizeof(buf), "%d", iatInt);
            renderBottomCell(display, 161, "IAT", buf, "\xC2\xB0" "C", COL_WHITE, COL_UNIT);
        } else {
            renderBottomCell(display, 161, "IAT", "--", "", COL_MUTED, COL_MUTED);
        }
        uiCache.hasIat = data.hasIat;
        uiCache.iatInt = iatInt;
    }

    if (forceAll || data.rpm != uiCache.rpmDisplay) {
        char buf[8];
        snprintf(buf, sizeof(buf), "%u", (unsigned int)data.rpm);
        uint16_t rpmCol = (data.rpm >= RPM_REDLINE) ? COL_RED_BRIGHT : COL_WHITE;
        renderBottomCell(display, 241, "RPM", buf, "", rpmCol, COL_UNIT);
        uiCache.rpmDisplay = data.rpm;
    }

    bool battWarn = (battAlert == 1 || battAlert == 2);
    int warnState = 0;
    if (tempOverheat && battWarn) {
        warnState = 3;
    } else if (tempOverheat) {
        warnState = 1;
    } else if (battWarn) {
        warnState = 2;
    }

    if (forceAll ||
        warnState != uiCache.warnState ||
        strcmp(data.profileTag, uiCache.profileTag) != 0)
    {
        renderTopCenterSlot(display, warnState, data.profileTag);
        uiCache.warnState = warnState;
        strlcpy(uiCache.profileTag, data.profileTag, sizeof(uiCache.profileTag));
    }

    char diagBuf[40];
    uint16_t diagCol = COL_MUTED;
    unsigned baudK = (unsigned)(data.gpsBaud / 1000U);
    unsigned rateInt = (unsigned)(data.gpsRateHz + 0.5f);
    bool showHwPage = data.gpsHwValid && (((millis() / 3000UL) & 1UL) == 1UL);

    if (data.gpsLock) {
        snprintf(diagBuf, sizeof(diagBuf), "FIX %luS SNR:%uDB %uK %uHZ",
                 (unsigned long)data.gpsSats,
                 (unsigned)data.gpsMaxSnr,
                 baudK,
                 rateInt);
        diagCol = COL_TEMP_OPT;
    } else if (data.gpsDetected && showHwPage) {
        const char *antTxt = "UNK";
        if (data.gpsAntStatus == 0) antTxt = "INIT";
        else if (data.gpsAntStatus == 2) antTxt = "OK";
        else if (data.gpsAntStatus == 3) antTxt = "SHRT";
        else if (data.gpsAntStatus == 4) antTxt = "OPEN";

        if (data.gpsJamState == 3) {
            snprintf(diagBuf, sizeof(diagBuf), "ANT:%s JAM:%u! CRIT N:%u",
                     antTxt, (unsigned)data.gpsJamInd, (unsigned)data.gpsNoise);
        } else {
            snprintf(diagBuf, sizeof(diagBuf), "ANT:%s JAM:%u N:%u A:%u",
                     antTxt, (unsigned)data.gpsJamInd, (unsigned)data.gpsNoise, (unsigned)data.gpsAgc);
        }

        if (data.gpsAntStatus == 3 || data.gpsAntStatus == 4 || data.gpsJamState == 3 || data.gpsJamInd >= 120) {
            diagCol = COL_RED_BRIGHT;
        } else if (data.gpsJamState == 2 || data.gpsJamInd >= 50) {
            diagCol = COL_AMBER;
        } else {
            diagCol = COL_TEMP_OPT;
        }
    } else if (data.gpsDetected) {
        if (data.gpsGsvCount == 0) {
            snprintf(diagBuf, sizeof(diagBuf), "%uK NOGSV %uHZ CS:%lu",
                     baudK,
                     rateInt,
                     (unsigned long)data.gpsCsErr);
            diagCol = COL_AMBER;
        } else if (data.gpsCsErr > 5) {
            snprintf(diagBuf, sizeof(diagBuf), "%uK V:%u S:%u SNR:%uDB E:%lu",
                     baudK,
                     (unsigned)data.gpsInView,
                     (unsigned)data.gpsTracked,
                     (unsigned)data.gpsMaxSnr,
                     (unsigned long)data.gpsCsErr);
            diagCol = (data.gpsMaxSnr == 0) ? COL_RED_BRIGHT : (data.gpsMaxSnr < 28 ? COL_AMBER : COL_TEMP_OPT);
        } else {
            snprintf(diagBuf, sizeof(diagBuf), "%uK V:%u S:%u SNR:%uDB %uHZ",
                     baudK,
                     (unsigned)data.gpsInView,
                     (unsigned)data.gpsTracked,
                     (unsigned)data.gpsMaxSnr,
                     rateInt);
            diagCol = (data.gpsMaxSnr == 0) ? COL_RED_BRIGHT : (data.gpsMaxSnr < 28 ? COL_AMBER : COL_TEMP_OPT);
        }
    } else if (data.gpsRxBytes > 0) {
        snprintf(diagBuf, sizeof(diagBuf), "RAW %luB CS:%lu %uK",
                 (unsigned long)data.gpsRxBytes,
                 (unsigned long)data.gpsCsErr,
                 baudK);
        diagCol = COL_AMBER;
    } else {
        snprintf(diagBuf, sizeof(diagBuf), "NO RX 0B P14:%c P12:%c",
                 data.gpsIdle14 ? 'H' : 'L',
                 data.gpsIdle12 ? 'H' : 'L');
        diagCol = COL_RED_BRIGHT;
    }

    if (forceAll || diagCol != uiCache.gpsDiagCol || strcmp(diagBuf, uiCache.gpsDiagLine) != 0) {
        renderGpsDiagStrip(display, diagBuf, diagCol);
        strlcpy(uiCache.gpsDiagLine, diagBuf, sizeof(uiCache.gpsDiagLine));
        uiCache.gpsDiagCol = diagCol;
    }

    uiCache.initialized = true;
}
