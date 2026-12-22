#ifndef LOGGER_H
#define LOGGER_H

#include <Arduino.h>
#include "gps.h"

#define SD_CS_PIN 33

static constexpr size_t LOG_RING_CAPACITY = 100;

static constexpr const char* CSV_HEADER_LINE =
    "timestamp_ms,rpm,tps_percent,map_kpa,iat_c,batt_v,"
    "gps_speed_kmh,gps_lat,gps_lon,gps_sats,gps_valid,ecu_vss_kmh,ecu_temp_c";

struct TelemetryLogSample {
    uint32_t seq;
    uint32_t timestampMs;
    uint16_t rpm;
    uint16_t gpsSats;
    uint8_t  gpsValid;
    uint8_t  hasEcuTemp;
    uint8_t  reserved[2];
    float    tpsPercent;
    float    mapPressure;
    float    iatTemp;
    float    battVolts;
    float    gpsSpeedKmh;
    double   gpsLat;
    double   gpsLon;
    float    ecuVssKmh;
    float    ecuTempC;
};

bool setupLogger();

bool isLoggerReady();

uint32_t getLatestLogSeq();

bool clearLogRingBuffer();

uint32_t logTelemetryCSV(
    uint32_t timestampMs,
    uint16_t rpm,
    float tpsPercent,
    float mapPressure,
    float iatTemp,
    float battVolts,
    const GPSRESPONSE& gpsData,
    float ecuVssKmh = 0.0f,
    float ecuTempC = NAN,
    char* outCsvLine = nullptr,
    size_t outCsvSize = 0
);

size_t formatTelemetryCsvLine(const TelemetryLogSample& sample, char* outBuf, size_t outBufSize);

size_t readLogRingBatch(
    uint32_t sinceSeq,
    TelemetryLogSample* outSamples,
    size_t maxSamples,
    uint32_t* outLatestSeq,
    uint32_t* outDropped,
    bool* outReset = nullptr
);

void flushLogger();

#endif
