#include "gps.h"
#include <stdlib.h>
#include <string.h>

#define gpsUART Serial1
#define GPS_RX_BUF_SIZE 1024

TinyGPSPlus gps;

static GPSRESPONSE currentGpsData = {
    0.0,
    0.0,
    0,
    "---",
    0.0,
    0.0,
    0.0,
    0,
    0,
    0,
    0.0f,
    false,
    false,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    false,
    false,
    1,
    2,
    0,
    0,
    0,
    0,
    "",
    ""
};

static portMUX_TYPE gpsDataMux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t xGpsTaskHandle = NULL;
static int g_rxPin = GPS_RX;
static int g_txPin = GPS_TX;
static uint32_t g_activeBaud = GPS_DEFAULT_BAUD;
static uint8_t g_idlePin14 = 0;
static uint8_t g_idlePin12 = 0;
static bool g_rate10HzActive = false;
static uint32_t g_totalRxBytes = 0;
static uint32_t g_lastRxByteMs = 0;
static uint32_t g_lastValidNmeaMs = 0;
static char g_nmeaBuildBuf[96] = {0};
static uint8_t g_nmeaBuildIdx = 0;
static char g_lastCompleteNmea[96] = {0};

static uint8_t  g_inViewByTalker[5] = {0};
static uint16_t g_winSeenSats[32]   = {0};
static uint8_t  g_winSeenCount      = 0;
static uint8_t  g_winMaxSnr         = 0;
static uint32_t g_gsvWindowStartMs  = 0;
static uint32_t g_lastGsvMs         = 0;
static uint8_t  g_pubSatsInView     = 0;
static uint8_t  g_pubSatsWithSnr    = 0;
static uint8_t  g_pubMaxSnrDb       = 0;
static uint32_t g_gsvSentenceCount  = 0;
static uint32_t g_lastGsvKickMs     = 0;

static bool     g_hwMonValid        = false;
static uint8_t  g_antStatus         = 1;
static uint8_t  g_antPower          = 2;
static uint8_t  g_jamState          = 0;
static uint8_t  g_jamInd            = 0;
static uint16_t g_noisePerMS        = 0;
static uint16_t g_agcCnt            = 0;
static char     g_chipVersion[36]   = {0};
static uint32_t g_lastHwPollMs      = 0;
static volatile bool g_gpsResetPending  = false;
static bool     g_stayStockFactory  = false;

static uint8_t  g_ubxState          = 0;
static uint8_t  g_ubxCls            = 0;
static uint8_t  g_ubxId             = 0;
static uint16_t g_ubxLen            = 0;
static uint16_t g_ubxIdx            = 0;
static uint8_t  g_ubxCkA            = 0;
static uint8_t  g_ubxCkB            = 0;
static uint8_t  g_ubxRxCkA          = 0;
static uint8_t  g_ubxPayload[96]    = {0};

static void calculateUBXChecksum(uint8_t cls, uint8_t id, uint16_t len, const uint8_t* payload, uint8_t &ckA, uint8_t &ckB) {
    ckA = 0;
    ckB = 0;

    auto update = [&](uint8_t b) {
        ckA = (uint8_t)(ckA + b);
        ckB = (uint8_t)(ckB + ckA);
    };

    update(cls);
    update(id);
    update((uint8_t)(len & 0xFF));
    update((uint8_t)((len >> 8) & 0xFF));

    for (uint16_t i = 0; i < len; i++) {
        update(payload[i]);
    }
}

static void sendUBXPacket(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
    uint8_t ckA = 0, ckB = 0;
    calculateUBXChecksum(cls, id, len, payload, ckA, ckB);

    gpsUART.write(0xB5);
    gpsUART.write(0x62);
    gpsUART.write(cls);
    gpsUART.write(id);
    gpsUART.write((uint8_t)(len & 0xFF));
    gpsUART.write((uint8_t)((len >> 8) & 0xFF));

    if (len > 0 && payload != nullptr) {
        gpsUART.write(payload, len);
    }

    gpsUART.write(ckA);
    gpsUART.write(ckB);
    gpsUART.flush();
}

static void openGpsUart(uint32_t baud, int rxPin, int txPin) {
    gpsUART.flush();
    gpsUART.end();
    delay(25);
    gpsUART.setRxBufferSize(GPS_RX_BUF_SIZE);
    gpsUART.begin(baud, SERIAL_8N1, rxPin, txPin);
    delay(25);
}

static const uint8_t ubx_cfg_prt_38400[20] = {
    0x01, 0x00, 0x00, 0x00,
    0xD0, 0x08, 0x00, 0x00,
    0x00, 0x96, 0x00, 0x00,
    0x07, 0x00,
    0x03, 0x00,
    0x00, 0x00,
    0x00, 0x00
};

static const uint8_t ubx_cfg_rate_1hz[6] = {
    0xE8, 0x03,
    0x01, 0x00,
    0x01, 0x00
};

static const uint8_t ubx_cfg_rate_10hz[6] = {
    0x64, 0x00,
    0x01, 0x00,
    0x01, 0x00
};

static const uint8_t ubx_disable_gll[8] = { 0xF0, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
static const uint8_t ubx_disable_gsa[8] = { 0xF0, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
static const uint8_t ubx_disable_vtg[8] = { 0xF0, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
static const uint8_t ubx_enable_rmc[8]  = { 0xF0, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00 };
static const uint8_t ubx_enable_gga[8]  = { 0xF0, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00 };
static const uint8_t ubx_enable_gsv_1[8]= { 0xF0, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00 };
static const uint8_t ubx_enable_gsv_10[8]={ 0xF0, 0x03, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00 };

static void handleCompleteUbxFrame() {
    if (g_ubxCls == 0x0A && g_ubxId == 0x09 && g_ubxLen >= 60) {

        uint16_t noise = (uint16_t)g_ubxPayload[16] | ((uint16_t)g_ubxPayload[17] << 8);
        uint16_t agc   = (uint16_t)g_ubxPayload[18] | ((uint16_t)g_ubxPayload[19] << 8);
        uint8_t  aStat = g_ubxPayload[20];
        uint8_t  aPwr  = g_ubxPayload[21];
        uint8_t  flags = g_ubxPayload[22];
        uint8_t  jStat = (uint8_t)((flags >> 2) & 0x03);
        uint8_t  jInd  = g_ubxPayload[45];

        g_hwMonValid = true;
        g_noisePerMS = noise;
        g_agcCnt     = agc;
        g_antStatus  = aStat;
        g_antPower   = aPwr;
        g_jamState   = jStat;
        g_jamInd     = jInd;
    } else if (g_ubxCls == 0x0A && g_ubxId == 0x04 && g_ubxLen >= 40) {

        char sw[31] = {0};
        char hw[11] = {0};
        memcpy(sw, g_ubxPayload, 30);
        memcpy(hw, g_ubxPayload + 30, 10);

        for (int i = 0; i < 30; i++) if (sw[i] < 32 || sw[i] > 126) sw[i] = '\0';
        for (int i = 0; i < 10; i++) if (hw[i] < 32 || hw[i] > 126) hw[i] = '\0';
        snprintf(g_chipVersion, sizeof(g_chipVersion), "%s/%s", hw[0] ? hw : "UBX", sw[0] ? sw : "?");
        Serial.printf("[GPS VER]   Chip Teridentifikasi (UBX-MON-VER): HW=%s | SW=%s\n", hw, sw);
    }
}

static bool feedUbxByte(uint8_t b) {
    switch (g_ubxState) {
        case 0:
            if (b == 0xB5) {
                g_ubxState = 1;
                return true;
            }
            return false;
        case 1:
            if (b == 0x62) {
                g_ubxState = 2;
                g_ubxCkA = 0;
                g_ubxCkB = 0;
                return true;
            }
            g_ubxState = 0;
            return false;
        case 2:
            g_ubxCls = b;
            g_ubxCkA = (uint8_t)(g_ubxCkA + b);
            g_ubxCkB = (uint8_t)(g_ubxCkB + g_ubxCkA);
            g_ubxState = 3;
            return true;
        case 3:
            g_ubxId = b;
            g_ubxCkA = (uint8_t)(g_ubxCkA + b);
            g_ubxCkB = (uint8_t)(g_ubxCkB + g_ubxCkA);
            g_ubxState = 4;
            return true;
        case 4:
            g_ubxLen = b;
            g_ubxCkA = (uint8_t)(g_ubxCkA + b);
            g_ubxCkB = (uint8_t)(g_ubxCkB + g_ubxCkA);
            g_ubxState = 5;
            return true;
        case 5:
            g_ubxLen |= ((uint16_t)b << 8);
            g_ubxCkA = (uint8_t)(g_ubxCkA + b);
            g_ubxCkB = (uint8_t)(g_ubxCkB + g_ubxCkA);
            g_ubxIdx = 0;
            if (g_ubxLen > 512) {
                g_ubxState = 0;
            } else if (g_ubxLen == 0) {
                g_ubxState = 7;
            } else {
                g_ubxState = 6;
            }
            return true;
        case 6:
            if (g_ubxIdx < sizeof(g_ubxPayload)) {
                g_ubxPayload[g_ubxIdx] = b;
            }
            g_ubxCkA = (uint8_t)(g_ubxCkA + b);
            g_ubxCkB = (uint8_t)(g_ubxCkB + g_ubxCkA);
            g_ubxIdx++;
            if (g_ubxIdx >= g_ubxLen) {
                g_ubxState = 7;
            }
            return true;
        case 7:
            g_ubxRxCkA = b;
            g_ubxState = 8;
            return true;
        case 8:
            g_ubxState = 0;
            if (g_ubxRxCkA == g_ubxCkA && b == g_ubxCkB) {
                handleCompleteUbxFrame();
            }
            return true;
    }
    g_ubxState = 0;
    return false;
}

static int hexNibble(char ch) {
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    return -1;
}

static bool verifyNmeaChecksum(const char *line) {
    if (!line || line[0] != '$') return false;
    const char *star = strchr(line, '*');
    if (!star || star[1] == '\0' || star[2] == '\0') return false;
    int hi = hexNibble(star[1]);
    int lo = hexNibble(star[2]);
    if (hi < 0 || lo < 0) return false;
    uint8_t expected = (uint8_t)((hi << 4) | lo);
    uint8_t calc = 0;
    for (const char *p = line + 1; p < star; p++) {
        calc ^= (uint8_t)(*p);
    }
    return (calc == expected);
}

static uint8_t computeTotalInView() {
    uint16_t sum = 0;
    for (int i = 0; i < 5; i++) sum += g_inViewByTalker[i];
    return (sum > 99) ? 99 : (uint8_t)sum;
}

static void parseGsvLine(const char *line, uint32_t now) {
    if (!line || strlen(line) < 12) return;
    if (strncmp(line + 3, "GSV,", 4) != 0) return;
    if (!verifyNmeaChecksum(line)) return;
    g_gsvSentenceCount++;

    int talkerIdx = 4;
    if (line[1] == 'G' && line[2] == 'P') talkerIdx = 0;
    else if (line[1] == 'G' && line[2] == 'L') talkerIdx = 1;
    else if ((line[1] == 'B' && line[2] == 'D') || (line[1] == 'G' && line[2] == 'B')) talkerIdx = 2;
    else if (line[1] == 'G' && line[2] == 'A') talkerIdx = 3;

    char work[96];
    strncpy(work, line, sizeof(work) - 1);
    work[sizeof(work) - 1] = '\0';
    char *star = strchr(work, '*');
    if (star) *star = '\0';

    char *fields[22];
    int fCount = 0;
    char *p = work;
    while (fCount < 22) {
        fields[fCount++] = p;
        char *comma = strchr(p, ',');
        if (!comma) break;
        *comma = '\0';
        p = comma + 1;
    }
    if (fCount < 4) return;

    int inView = atoi(fields[3]);
    if (inView < 0) inView = 0;
    if (inView > 64) inView = 64;
    g_inViewByTalker[talkerIdx] = (uint8_t)inView;

    if (g_gsvWindowStartMs == 0) {
        g_gsvWindowStartMs = now;
    }
    g_lastGsvMs = now;

    for (int base = 4; base + 3 < fCount; base += 4) {
        if (fields[base][0] == '\0' || fields[base + 3][0] == '\0') continue;
        int prn = atoi(fields[base]);
        int snr = atoi(fields[base + 3]);
        if (snr > 0 && snr <= 99) {
            if ((uint8_t)snr > g_winMaxSnr) {
                g_winMaxSnr = (uint8_t)snr;
            }
            uint16_t satKey = (uint16_t)(((uint16_t)talkerIdx << 10) | ((uint16_t)(prn & 0x3FF)));
            bool exists = false;
            for (uint8_t i = 0; i < g_winSeenCount; i++) {
                if (g_winSeenSats[i] == satKey) {
                    exists = true;
                    break;
                }
            }
            if (!exists && g_winSeenCount < 32) {
                g_winSeenSats[g_winSeenCount++] = satKey;
            }
        }
    }

    uint8_t totView = computeTotalInView();
    if (totView > g_pubSatsInView) g_pubSatsInView = totView;
    if (g_winSeenCount > g_pubSatsWithSnr) g_pubSatsWithSnr = g_winSeenCount;
    if (g_winMaxSnr > g_pubMaxSnrDb) g_pubMaxSnrDb = g_winMaxSnr;
}

static void flushGsvWindowIfDue(uint32_t now) {
    if (g_lastGsvMs > 0 && (now - g_lastGsvMs) > 4500) {
        memset(g_inViewByTalker, 0, sizeof(g_inViewByTalker));
        g_winSeenCount = 0;
        g_winMaxSnr = 0;
        g_pubSatsInView = 0;
        g_pubSatsWithSnr = 0;
        g_pubMaxSnrDb = 0;
        g_gsvWindowStartMs = now;
        return;
    }

    if (g_gsvWindowStartMs > 0 && (now - g_gsvWindowStartMs) >= 2000) {
        g_pubSatsInView  = computeTotalInView();
        g_pubSatsWithSnr = g_winSeenCount;
        g_pubMaxSnrDb    = g_winMaxSnr;
        g_winSeenCount   = 0;
        g_winMaxSnr      = 0;
        g_gsvWindowStartMs = now;
    }
}

void processGPSStream() {
    static uint32_t sentenceCounter = 0;
    static uint32_t rmcCounter = 0;
    static uint32_t lastRateCheck = 0;
    static uint32_t rmcAtLastCheck = 0;
    static float calculatedHz = 0.0f;

    bool newParsed = false;
    uint32_t now = millis();

    while (gpsUART.available() > 0) {
        uint8_t rawB = (uint8_t)gpsUART.read();
        g_totalRxBytes++;
        g_lastRxByteMs = now;

        if (feedUbxByte(rawB)) {
            continue;
        }

        char c = (char)rawB;

        if (c == '$') {
            g_nmeaBuildIdx = 0;
            g_nmeaBuildBuf[g_nmeaBuildIdx++] = c;
        } else if (g_nmeaBuildIdx > 0) {
            if (c == '\r' || c == '\n') {
                g_nmeaBuildBuf[g_nmeaBuildIdx] = '\0';
                if (g_nmeaBuildIdx > 6) {
                    strncpy(g_lastCompleteNmea, g_nmeaBuildBuf, sizeof(g_lastCompleteNmea) - 1);
                    g_lastCompleteNmea[sizeof(g_lastCompleteNmea) - 1] = '\0';

                    if (strncmp(g_nmeaBuildBuf + 3, "GSV,", 4) == 0) {
                        parseGsvLine(g_nmeaBuildBuf, now);
                    } else if (strncmp(g_nmeaBuildBuf + 3, "RMC,", 4) == 0 && verifyNmeaChecksum(g_nmeaBuildBuf)) {
                        rmcCounter++;
                    }
                }
                g_nmeaBuildIdx = 0;
            } else if (g_nmeaBuildIdx < sizeof(g_nmeaBuildBuf) - 1) {
                if (c >= 32 && c <= 126) {
                    g_nmeaBuildBuf[g_nmeaBuildIdx++] = c;
                } else {
                    g_nmeaBuildIdx = 0;
                }
            } else {
                g_nmeaBuildIdx = 0;
            }
        }

        if (gps.encode(c)) {
            newParsed = true;
            sentenceCounter++;
            g_lastValidNmeaMs = now;
        }
    }

    flushGsvWindowIfDue(now);

    if (now - lastRateCheck >= 1000) {
        uint32_t diffRmc = rmcCounter - rmcAtLastCheck;
        calculatedHz = ((float)diffRmc * 1000.0f) / (float)(now - lastRateCheck);
        rmcAtLastCheck = rmcCounter;
        lastRateCheck = now;
    }

    bool rxAlive = (g_totalRxBytes > 0) && ((now - g_lastRxByteMs) < 3000);
    bool nmeaAlive = (sentenceCounter > 0) && ((now - g_lastValidNmeaMs) < 3000);
    bool hasFix = nmeaAlive && (gps.location.isValid() && gps.location.age() < 2000);

    if (nmeaAlive && !hasFix && (now - g_lastHwPollMs >= 2000)) {
        g_lastHwPollMs = now;
        sendUBXPacket(0x0A, 0x09, nullptr, 0);
    }

    static uint8_t gsvKickAttempts = 0;
    if (!g_stayStockFactory && nmeaAlive && !hasFix && g_gsvSentenceCount == 0 && gsvKickAttempts < 3 && (now - g_lastGsvKickMs > 5000)) {
        g_lastGsvKickMs = now;
        gsvKickAttempts++;
        sendUBXPacket(0x06, 0x08, ubx_cfg_rate_1hz, sizeof(ubx_cfg_rate_1hz));
        delay(10);
        sendUBXPacket(0x06, 0x01, ubx_enable_gsv_1, sizeof(ubx_enable_gsv_1));
    }

    if (!g_stayStockFactory && hasFix && !g_rate10HzActive && g_activeBaud == GPS_TARGET_BAUD) {
        sendUBXPacket(0x06, 0x08, ubx_cfg_rate_10hz, sizeof(ubx_cfg_rate_10hz));
        delay(20);
        sendUBXPacket(0x06, 0x01, ubx_enable_gsv_10, sizeof(ubx_enable_gsv_10));
        g_rate10HzActive = true;
        Serial.println("[GPS] >>> 3D FIX TERKUNCI! Auto-upgrade RAM-only ke 10 Hz (RMC+GGA 10Hz, GSV SNR 1Hz)!");
    }

    portENTER_CRITICAL(&gpsDataMux);

    currentGpsData.rxActive        = rxAlive;
    currentGpsData.gpsDetected     = nmeaAlive;
    currentGpsData.rxBytes         = g_totalRxBytes;
    currentGpsData.failedChecksums = gps.failedChecksum();
    currentGpsData.activeBaud      = g_activeBaud;
    currentGpsData.sentencesParsed = sentenceCounter;
    currentGpsData.updateRateHz    = calculatedHz;
    currentGpsData.satsInView      = g_pubSatsInView;
    currentGpsData.satsWithSnr     = g_pubSatsWithSnr;
    currentGpsData.maxSnrDb        = g_pubMaxSnrDb;
    currentGpsData.gsvSentences    = g_gsvSentenceCount;
    currentGpsData.idlePin14       = g_idlePin14;
    currentGpsData.idlePin12       = g_idlePin12;
    currentGpsData.rate10HzActive  = g_rate10HzActive;
    currentGpsData.hwMonValid      = g_hwMonValid;
    currentGpsData.antStatus       = g_antStatus;
    currentGpsData.antPower        = g_antPower;
    currentGpsData.jamState        = g_jamState;
    currentGpsData.jamInd          = g_jamInd;
    currentGpsData.noisePerMS      = g_noisePerMS;
    currentGpsData.agcCnt          = g_agcCnt;
    if (g_chipVersion[0] != '\0') {
        strlcpy(currentGpsData.chipVersion, g_chipVersion, sizeof(currentGpsData.chipVersion));
    }
    if (g_lastCompleteNmea[0] != '\0') {
        strlcpy(currentGpsData.lastNmea, g_lastCompleteNmea, sizeof(currentGpsData.lastNmea));
    }

    if (newParsed || !nmeaAlive) {
        currentGpsData.gpsLock = hasFix ? 1 : 0;
        currentGpsData.gpsValid = currentGpsData.gpsLock;

        if (hasFix) {
            currentGpsData.speedKPH = gps.speed.kmph();
            currentGpsData.speedMPH = gps.speed.mph();
            currentGpsData.latitude = gps.location.lat();
            currentGpsData.longitude = gps.location.lng();
            currentGpsData.altitudeMeters = gps.altitude.meters();
            currentGpsData.satellites = gps.satellites.isValid() ? gps.satellites.value() : 0;
            currentGpsData.cardinalDirection = gps.course.isValid() ? gps.cardinal(gps.course.deg()) : "---";
        } else {
            currentGpsData.speedKPH = 0.0;
            currentGpsData.speedMPH = 0.0;
            currentGpsData.latitude = 0.0;
            currentGpsData.longitude = 0.0;
            currentGpsData.altitudeMeters = 0.0;
            currentGpsData.satellites = (nmeaAlive && gps.satellites.isValid()) ? gps.satellites.value() : 0;
            currentGpsData.cardinalDirection = "---";
        }
    }

    portEXIT_CRITICAL(&gpsDataMux);
}

static bool probeGpsRxOnly(int rxPin, uint32_t baud, uint32_t durationMs, uint32_t &outBytes, uint32_t &outValidNmea, char *sampleOut, size_t sampleLen) {
    outBytes = 0;
    outValidNmea = 0;
    if (sampleOut && sampleLen > 0) sampleOut[0] = '\0';

    openGpsUart(baud, rxPin, -1);
    while (gpsUART.available() > 0) gpsUART.read();

    char lineBuf[96];
    uint8_t idx = 0;
    uint32_t start = millis();

    while (millis() - start < durationMs) {
        while (gpsUART.available() > 0) {
            uint8_t rawB = (uint8_t)gpsUART.read();
            outBytes++;
            g_totalRxBytes++;
            g_lastRxByteMs = millis();

            if (feedUbxByte(rawB)) continue;
            char c = (char)rawB;

            if (c == '$') {
                idx = 0;
                lineBuf[idx++] = c;
            } else if (idx > 0) {
                if (c == '\r' || c == '\n') {
                    lineBuf[idx] = '\0';
                    if (idx > 6) {
                        if (sampleOut && sampleOut[0] == '\0') {
                            strncpy(sampleOut, lineBuf, sampleLen - 1);
                            sampleOut[sampleLen - 1] = '\0';
                        }
                        if (strncmp(lineBuf + 3, "GSV,", 4) == 0) {
                            parseGsvLine(lineBuf, millis());
                        }
                    }
                    idx = 0;
                } else if (idx < sizeof(lineBuf) - 1) {
                    if (c >= 32 && c <= 126) lineBuf[idx++] = c;
                    else idx = 0;
                } else {
                    idx = 0;
                }
            }

            if (gps.encode(c)) {
                outValidNmea++;
                g_lastValidNmeaMs = millis();
            }
        }
        delay(5);
    }

    return (outValidNmea > 0);
}

static void executeHardColdResetOnCore0();

static void vGpsReaderTask(void* pvParameters) {
    (void)pvParameters;
    while (1) {
        if (g_gpsResetPending) {
            g_gpsResetPending = false;
            executeHardColdResetOnCore0();
        }
        processGPSStream();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void initGpsM8N() {
    Serial.println();
    Serial.println("[GPS] ==================================================");
    Serial.println("[GPS] Inisialisasi U-blox NEO-M8N (Safe RX-Only Scan + 1024B Buf + UBX-MON-HW)");

    pinMode(14, INPUT_PULLDOWN);
    pinMode(12, INPUT_PULLDOWN);
    delay(15);
    g_idlePin14 = (uint8_t)(digitalRead(14) ? 1 : 0);
    g_idlePin12 = (uint8_t)(digitalRead(12) ? 1 : 0);
    Serial.printf("[GPS] Idle pin (PULLDOWN): GPIO 14=%s | GPIO 12=%s\n",
                  g_idlePin14 ? "HIGH (3.3V)" : "LOW (0V)",
                  g_idlePin12 ? "HIGH (3.3V)" : "LOW (0V)");
    if (!g_idlePin14 && !g_idlePin12) {
        Serial.println("[GPS] PERINGATAN: Kedua pin LOW (0V) -> Cek VCC=5V/VIN, GND, kabel jumper!");
    }

    int firstPin  = (g_idlePin12 && !g_idlePin14) ? 12 : 14;
    int secondPin = (firstPin == 12) ? 14 : 12;

    struct ScanCandidate { int rx; uint32_t baud; };
    const ScanCandidate candidates[4] = {
        { firstPin,  GPS_TARGET_BAUD  },
        { firstPin,  GPS_DEFAULT_BAUD },
        { secondPin, GPS_TARGET_BAUD  },
        { secondPin, GPS_DEFAULT_BAUD }
    };

    bool found = false;
    uint32_t maxAnyBytes = 0;
    int bestRx = firstPin;
    uint32_t bestBaud = GPS_DEFAULT_BAUD;
    char sampleLine[96] = {0};

    for (int i = 0; i < 4; i++) {
        uint32_t b = 0, v = 0;
        char smp[96] = {0};
        Serial.printf("[GPS] Scan RX-Only [%d/4] RX=GPIO %d @ %lu bps ... ",
                      i + 1, candidates[i].rx, (unsigned long)candidates[i].baud);

        if (probeGpsRxOnly(candidates[i].rx, candidates[i].baud, 1100, b, v, smp, sizeof(smp))) {
            Serial.printf("KETEMU! (%lu B, %lu NMEA valid)\n", (unsigned long)b, (unsigned long)v);
            g_rxPin = candidates[i].rx;
            g_txPin = (g_rxPin == 12) ? 14 : 12;
            g_activeBaud = candidates[i].baud;
            found = true;
            strlcpy(sampleLine, smp, sizeof(sampleLine));
            break;
        } else {
            Serial.printf("rx=%lu B\n", (unsigned long)b);
            if (b > maxAnyBytes) {
                maxAnyBytes = b;
                bestRx = candidates[i].rx;
                bestBaud = candidates[i].baud;
            }
        }
    }

    g_rate10HzActive = false;

    if (found) {

        openGpsUart(g_activeBaud, g_rxPin, g_txPin);
        Serial.printf("[GPS] >>> MODUL TERDETEKSI! TX GPS -> GPIO %d, RX GPS -> GPIO %d @ %lu bps\n",
                      g_rxPin, g_txPin, (unsigned long)g_activeBaud);
        if (sampleLine[0] != '\0') {
            Serial.printf("[GPS] >>> RAW SAMPLE: %s\n", sampleLine);
        }

        uint32_t initialBaud = g_activeBaud;
        if (initialBaud != GPS_TARGET_BAUD) {
            Serial.println("[GPS] Mode RAM-Only: UBX-CFG-PRT -> 38400 bps...");
            sendUBXPacket(0x06, 0x00, ubx_cfg_prt_38400, sizeof(ubx_cfg_prt_38400));
            delay(120);
            uint32_t bCheck = 0, vCheck = 0;
            char smpCheck[96] = {0};
            if (probeGpsRxOnly(g_rxPin, GPS_TARGET_BAUD, 1000, bCheck, vCheck, smpCheck, sizeof(smpCheck))) {
                g_activeBaud = GPS_TARGET_BAUD;
                openGpsUart(g_activeBaud, g_rxPin, g_txPin);
            } else {
                g_activeBaud = initialBaud;
                openGpsUart(g_activeBaud, g_rxPin, g_txPin);
            }
        }

        if (g_activeBaud == GPS_TARGET_BAUD) {
            Serial.println("[GPS] >>> 38400 bps OK! Set Cold-Start 1 Hz + RMC/GGA/GSV (8-byte standar, 0x EEPROM).");
            sendUBXPacket(0x06, 0x08, ubx_cfg_rate_1hz, sizeof(ubx_cfg_rate_1hz));
            delay(25);
            sendUBXPacket(0x06, 0x01, ubx_disable_gll, sizeof(ubx_disable_gll));
            delay(15);
            sendUBXPacket(0x06, 0x01, ubx_disable_gsa, sizeof(ubx_disable_gsa));
            delay(15);
            sendUBXPacket(0x06, 0x01, ubx_disable_vtg, sizeof(ubx_disable_vtg));
            delay(15);
            sendUBXPacket(0x06, 0x01, ubx_enable_rmc, sizeof(ubx_enable_rmc));
            delay(15);
            sendUBXPacket(0x06, 0x01, ubx_enable_gga, sizeof(ubx_enable_gga));
            delay(15);
            sendUBXPacket(0x06, 0x01, ubx_enable_gsv_1, sizeof(ubx_enable_gsv_1));
            delay(15);
        } else {
            Serial.printf("[GPS] >>> Tetap di %lu bps (mode aman 1 Hz + GSV aktif, bebas overflow).\n",
                          (unsigned long)g_activeBaud);
        }

        sendUBXPacket(0x0A, 0x04, nullptr, 0);
        delay(40);
        sendUBXPacket(0x0A, 0x09, nullptr, 0);
        uint32_t tMon = millis();
        while (millis() - tMon < 350) {
            while (gpsUART.available() > 0) {
                feedUbxByte((uint8_t)gpsUART.read());
            }
            delay(5);
        }
        g_lastHwPollMs = millis();
        if (g_hwMonValid) {
            Serial.printf("[GPS HWMON] aStatus=%u | aPower=%u | jamState=%u | jamInd=%u | noise=%u | agc=%u\n",
                          (unsigned)g_antStatus, (unsigned)g_antPower, (unsigned)g_jamState,
                          (unsigned)g_jamInd, (unsigned)g_noisePerMS, (unsigned)g_agcCnt);
        } else {
            Serial.println("[GPS HWMON] Chip belum merespons UBX-MON-HW (akan di-poll ulang tiap 2 dtk; cek kabel TX ESP32->RX GPS atau chip clone).");
        }
    } else if (maxAnyBytes > 0) {
        g_rxPin = bestRx;
        g_txPin = (g_rxPin == 12) ? 14 : 12;
        g_activeBaud = bestBaud;
        openGpsUart(g_activeBaud, g_rxPin, -1);
        Serial.println("[GPS] >>> STATUS: ADA BYTE MASUK TAPI GARBAGE -> Cek GND bersama / baud rate!");
    } else {
        g_rxPin = GPS_RX;
        g_txPin = GPS_TX;
        g_activeBaud = GPS_DEFAULT_BAUD;
        openGpsUart(g_activeBaud, g_rxPin, -1);
        Serial.println("[GPS] >>> STATUS: TIDAK KEBACA (0 byte di GPIO 12 & 14 @ 9600/38400 bps)!");
    }

    portENTER_CRITICAL(&gpsDataMux);
    currentGpsData.idlePin14  = g_idlePin14;
    currentGpsData.idlePin12  = g_idlePin12;
    currentGpsData.activeBaud = g_activeBaud;
    currentGpsData.hwMonValid = g_hwMonValid;
    currentGpsData.antStatus  = g_antStatus;
    currentGpsData.antPower   = g_antPower;
    currentGpsData.jamState   = g_jamState;
    currentGpsData.jamInd     = g_jamInd;
    currentGpsData.noisePerMS = g_noisePerMS;
    currentGpsData.agcCnt     = g_agcCnt;
    if (g_chipVersion[0] != '\0') {
        strlcpy(currentGpsData.chipVersion, g_chipVersion, sizeof(currentGpsData.chipVersion));
    }
    portEXIT_CRITICAL(&gpsDataMux);

    xTaskCreatePinnedToCore(
        vGpsReaderTask,
        "GPS_M8N_Task",
        4096,
        NULL,
        2,
        &xGpsTaskHandle,
        0
    );

    Serial.println("[GPS] ==================================================");
}

void setupGPS() {
    initGpsM8N();
}

GPSRESPONSE readGPS() {
    if (xGpsTaskHandle == NULL) {
        processGPSStream();
    }

    GPSRESPONSE copy;
    portENTER_CRITICAL(&gpsDataMux);
    copy = currentGpsData;
    portEXIT_CRITICAL(&gpsDataMux);

    return copy;
}

static void executeHardColdResetOnCore0() {
    static const uint8_t ubx_factory_reset[13] = {
        0xFF, 0xFF, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0xFF, 0xFF, 0x00, 0x00,
        0x17
    };

    static const uint8_t ubx_cold_reset_sw[4]   = { 0xFF, 0xFF, 0x01, 0x00 };

    static const uint8_t ubx_cold_reset_gnss[4] = { 0xFF, 0xFF, 0x02, 0x00 };

    Serial.println();
    Serial.println("[GPS RESET] ==================================================");
    Serial.printf("[GPS RESET] [1/4] Mengirim UBX-CFG-CFG (Factory ROM Default) @ %lu bps...\n",
                  (unsigned long)g_activeBaud);
    openGpsUart(g_activeBaud, g_rxPin, g_txPin);
    sendUBXPacket(0x06, 0x09, ubx_factory_reset, sizeof(ubx_factory_reset));
    delay(250);

    Serial.println("[GPS RESET] [2/4] Mengirim UBX-CFG-RST (Hard Cold Start 0xFFFF — hapus almanak/ephemeris/RTC)...");
    sendUBXPacket(0x06, 0x04, ubx_cold_reset_sw, sizeof(ubx_cold_reset_sw));
    delay(600);

    g_activeBaud = GPS_DEFAULT_BAUD;
    openGpsUart(GPS_DEFAULT_BAUD, g_rxPin, g_txPin);
    sendUBXPacket(0x06, 0x09, ubx_factory_reset, sizeof(ubx_factory_reset));
    delay(150);
    sendUBXPacket(0x06, 0x04, ubx_cold_reset_gnss, sizeof(ubx_cold_reset_gnss));
    delay(400);

    uint32_t b96 = 0, v96 = 0;
    char smp96[96] = {0};
    if (!probeGpsRxOnly(g_rxPin, GPS_DEFAULT_BAUD, 1200, b96, v96, smp96, sizeof(smp96))) {
        uint32_t b38 = 0, v38 = 0;
        char smp38[96] = {0};
        if (probeGpsRxOnly(g_rxPin, GPS_TARGET_BAUD, 1200, b38, v38, smp38, sizeof(smp38))) {
            g_activeBaud = GPS_TARGET_BAUD;
            strlcpy(smp96, smp38, sizeof(smp96));
        }
    }
    openGpsUart(g_activeBaud, g_rxPin, g_txPin);

    g_rate10HzActive   = false;
    g_stayStockFactory = true;
    g_gsvSentenceCount = 0;
    g_pubSatsInView    = 0;
    g_pubSatsWithSnr   = 0;
    g_pubMaxSnrDb      = 0;
    g_winSeenCount     = 0;
    g_winMaxSnr        = 0;
    g_hwMonValid       = false;
    g_chipVersion[0]   = '\0';
    memset(g_inViewByTalker, 0, sizeof(g_inViewByTalker));

    Serial.printf("[GPS RESET] [3/4] Baud aktif pasca-reset: %lu bps (Mode Pabrik Murni 1 Hz) | Sample: %s\n",
                  (unsigned long)g_activeBaud, smp96[0] ? smp96 : "(menunggu NMEA)");

    Serial.println("[GPS RESET] [4/4] Membaca UBX-MON-VER (identitas chip) & UBX-MON-HW...");
    sendUBXPacket(0x0A, 0x04, nullptr, 0);
    delay(50);
    sendUBXPacket(0x0A, 0x09, nullptr, 0);
    uint32_t tMon = millis();
    while (millis() - tMon < 450) {
        while (gpsUART.available() > 0) {
            feedUbxByte((uint8_t)gpsUART.read());
        }
        delay(5);
    }
    g_lastHwPollMs = millis();
    Serial.printf("[GPS RESET] Selesai! Chip=%s | HWMON=%s (Ant=%u Jam=%u N=%u A=%u)\n",
                  g_chipVersion[0] ? g_chipVersion : "TIDAK MERESPONS",
                  g_hwMonValid ? "OK" : "N/A",
                  (unsigned)g_antStatus, (unsigned)g_jamInd,
                  (unsigned)g_noisePerMS, (unsigned)g_agcCnt);
    Serial.println("[GPS RESET] >>> Bawa ke halaman terbuka tanpa atap, diamkan 5-10 menit untuk Cold Start penuh!");
    Serial.println("[GPS RESET] ==================================================");
}

void factoryResetGpsToRomDefaults() {
    if (xGpsTaskHandle != NULL) {
        Serial.println("[GPS RESET] Menjadwalkan Factory Reset + Hard Cold Start 0xFFFF di Core 0...");
        g_gpsResetPending = true;
    } else {
        executeHardColdResetOnCore0();
    }
}
