#include "logger.h"
#include <SPI.h>
#include <SD.h>

static bool     sdReady = false;
static File     logFile;
static char     logFileName[32] = "/trip_001.csv";
static uint32_t logCounter = 0;

static TelemetryLogSample logRing[LOG_RING_CAPACITY];
static uint32_t           ringLatestSeq = 0;
static uint32_t           ringCount     = 0;
static portMUX_TYPE       logRingMux    = portMUX_INITIALIZER_UNLOCKED;

bool setupLogger() {
    Serial.println();
    Serial.println("[LOGGER] ==================================================");
    Serial.printf("[LOGGER] RAM Ring Buffer 10 Hz (13-col): %u slot (%.1f dtk | %u B statis)\n",
                  (unsigned)LOG_RING_CAPACITY,
                  (float)LOG_RING_CAPACITY / 10.0f,
                  (unsigned)sizeof(logRing));
    Serial.printf("[LOGGER] Mengecek MicroSD SPI opsional (CS=GPIO %d)...\n", SD_CS_PIN);

    pinMode(SD_CS_PIN, OUTPUT);
    digitalWrite(SD_CS_PIN, HIGH);

    if (!SD.begin(SD_CS_PIN)) {
        SD.end();
        digitalWrite(SD_CS_PIN, HIGH);
        sdReady = false;
        Serial.println("[LOGGER] MicroSD tidak terpasang — Graceful No-SD Mode aktif (BLE Android Recorder).");
        Serial.println("[LOGGER] ==================================================");
        return false;
    }

    uint8_t cardType = SD.cardType();
    if (cardType == CARD_NONE) {
        SD.end();
        digitalWrite(SD_CS_PIN, HIGH);
        sdReady = false;
        Serial.println("[LOGGER] Kartu MicroSD kosong (CARD_NONE) — Graceful No-SD Mode aktif.");
        Serial.println("[LOGGER] ==================================================");
        return false;
    }

    for (int i = 1; i < 1000; i++) {
        snprintf(logFileName, sizeof(logFileName), "/trip_%03d.csv", i);
        if (!SD.exists(logFileName)) {
            break;
        }
    }

    logFile = SD.open(logFileName, FILE_WRITE);
    if (!logFile) {
        SD.end();
        digitalWrite(SD_CS_PIN, HIGH);
        sdReady = false;
        Serial.println("[LOGGER] Gagal membuka file log MicroSD — beralih ke Graceful No-SD Mode.");
        Serial.println("[LOGGER] ==================================================");
        return false;
    }

    logFile.println(CSV_HEADER_LINE);
    logFile.flush();

    sdReady = true;
    Serial.printf("[LOGGER] MicroSD OK (%s, 13 kolom) + RAM Ring Buffer 10 Hz aktif!\n", logFileName);
    Serial.println("[LOGGER] ==================================================");
    return true;
}

bool isLoggerReady() {
    return sdReady;
}

uint32_t getLatestLogSeq() {
    portENTER_CRITICAL(&logRingMux);
    uint32_t seq = ringLatestSeq;
    portEXIT_CRITICAL(&logRingMux);
    return seq;
}

bool clearLogRingBuffer() {
    portENTER_CRITICAL(&logRingMux);
    ringLatestSeq = 0;
    ringCount     = 0;
    memset(logRing, 0, sizeof(logRing));
    portEXIT_CRITICAL(&logRingMux);

    Serial.println("[LOGGER] RAM Ring Buffer dibersihkan & seq direset ke 0 (MicroSD tidak terganggu).");
    return true;
}

size_t formatTelemetryCsvLine(const TelemetryLogSample& s, char* outBuf, size_t outBufSize) {
    char ecuTempBuf[16];
    if (!s.hasEcuTemp || isnan(s.ecuTempC)) {
        strlcpy(ecuTempBuf, "NaN", sizeof(ecuTempBuf));
    } else {
        snprintf(ecuTempBuf, sizeof(ecuTempBuf), "%.1f", s.ecuTempC);
    }

    int written = snprintf(
        outBuf,
        outBufSize,
        "%lu,%u,%.1f,%.1f,%.1f,%.2f,%.2f,%.6f,%.6f,%u,%u,%.1f,%s",
        (unsigned long)s.timestampMs,
        (unsigned int)s.rpm,
        s.tpsPercent,
        s.mapPressure,
        s.iatTemp,
        s.battVolts,
        s.gpsSpeedKmh,
        s.gpsLat,
        s.gpsLon,
        (unsigned int)s.gpsSats,
        (unsigned int)(s.gpsValid ? 1 : 0),
        s.ecuVssKmh,
        ecuTempBuf
    );

    if (written < 0) return 0;
    if ((size_t)written >= outBufSize) return outBufSize - 1;
    return (size_t)written;
}

uint32_t logTelemetryCSV(
    uint32_t timestampMs,
    uint16_t rpm,
    float tpsPercent,
    float mapPressure,
    float iatTemp,
    float battVolts,
    const GPSRESPONSE& gpsData,
    float ecuVssKmh,
    float ecuTempC,
    char* outCsvLine,
    size_t outCsvSize
) {

    TelemetryLogSample sample = {};
    sample.timestampMs = timestampMs;
    sample.rpm         = rpm;
    sample.gpsSats     = (gpsData.satellites > 65535UL) ? 65535U : (uint16_t)gpsData.satellites;
    sample.gpsValid    = gpsData.gpsLock ? 1 : 0;
    sample.hasEcuTemp  = isnan(ecuTempC) ? 0 : 1;
    sample.tpsPercent  = tpsPercent;
    sample.mapPressure = mapPressure;
    sample.iatTemp     = iatTemp;
    sample.battVolts   = battVolts;
    sample.gpsSpeedKmh = (float)gpsData.speedKPH;
    sample.gpsLat      = gpsData.latitude;
    sample.gpsLon      = gpsData.longitude;
    sample.ecuVssKmh   = ecuVssKmh;
    sample.ecuTempC    = ecuTempC;

    portENTER_CRITICAL(&logRingMux);
    ringLatestSeq++;
    sample.seq = ringLatestSeq;
    logRing[(ringLatestSeq - 1U) % LOG_RING_CAPACITY] = sample;
    if (ringCount < LOG_RING_CAPACITY) {
        ringCount++;
    }
    portEXIT_CRITICAL(&logRingMux);

    char lineBuffer[176];
    formatTelemetryCsvLine(sample, lineBuffer, sizeof(lineBuffer));
    if (outCsvLine && outCsvSize > 0) {
        strlcpy(outCsvLine, lineBuffer, outCsvSize);
    }

    if (sdReady && logFile) {
        logFile.println(lineBuffer);
        logCounter++;
        if (logCounter % 10 == 0) {
            logFile.flush();
        }
    }

    return sample.seq;
}

size_t readLogRingBatch(
    uint32_t sinceSeq,
    TelemetryLogSample* outSamples,
    size_t maxSamples,
    uint32_t* outLatestSeq,
    uint32_t* outDropped,
    bool* outReset
) {
    size_t copied = 0;
    uint32_t latest = 0;
    uint32_t dropped = 0;
    bool resetDetected = false;

    portENTER_CRITICAL(&logRingMux);
    latest = ringLatestSeq;

    if (ringCount > 0 && outSamples && maxSamples > 0) {
        uint32_t oldestSeq = latest - ringCount + 1U;

        if (sinceSeq == 0U) {
            outSamples[0] = logRing[(latest - 1U) % LOG_RING_CAPACITY];
            copied = 1;
        } else if (sinceSeq < latest) {
            uint32_t startSeq = sinceSeq + 1U;
            if (startSeq < oldestSeq) {
                dropped = oldestSeq - startSeq;
                startSeq = oldestSeq;
            }
            uint32_t available = latest - startSeq + 1U;
            size_t toCopy = (available < maxSamples) ? (size_t)available : maxSamples;
            for (size_t i = 0; i < toCopy; i++) {
                uint32_t s = startSeq + (uint32_t)i;
                outSamples[i] = logRing[(s - 1U) % LOG_RING_CAPACITY];
            }
            copied = toCopy;
        } else if (sinceSeq > latest) {
            resetDetected = true;
            uint32_t startSeq = oldestSeq;
            uint32_t available = latest - startSeq + 1U;
            size_t toCopy = (available < maxSamples) ? (size_t)available : maxSamples;
            for (size_t i = 0; i < toCopy; i++) {
                uint32_t s = startSeq + (uint32_t)i;
                outSamples[i] = logRing[(s - 1U) % LOG_RING_CAPACITY];
            }
            copied = toCopy;
        }
    }
    portEXIT_CRITICAL(&logRingMux);

    if (outLatestSeq) *outLatestSeq = latest;
    if (outDropped)   *outDropped   = dropped;
    if (outReset)     *outReset     = resetDetected;
    return copied;
}

void flushLogger() {
    if (sdReady && logFile) {
        logFile.flush();
    }
}
