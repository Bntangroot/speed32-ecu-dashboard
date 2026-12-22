#ifndef UI_DASHBOARD_H
#define UI_DASHBOARD_H

#include <Arduino.h>
#include <Adafruit_ILI9341.h>

struct DashboardTelemetry {
    int      speedKmh;
    int      ecuVssKmh;
    bool     hasEcuVss;
    float    ntcTempC;
    bool     hasTemp;
    float    tempWarnC;
    float    battVolts;
    float    tpsPercent;
    float    iatTempC;
    bool     hasIat;
    uint16_t rpm;
    uint32_t gpsSats;
    bool     gpsLock;
    bool     gpsDetected;
    bool     gpsRxActive;
    uint32_t gpsRxBytes;
    uint32_t gpsBaud;
    uint32_t gpsCsErr;
    uint8_t  gpsInView;
    uint8_t  gpsTracked;
    uint8_t  gpsMaxSnr;
    uint32_t gpsGsvCount;
    float    gpsRateHz;
    uint8_t  gpsIdle14;
    uint8_t  gpsIdle12;
    bool     gpsHwValid;
    uint8_t  gpsAntStatus;
    uint8_t  gpsJamState;
    uint8_t  gpsJamInd;
    uint16_t gpsNoise;
    uint16_t gpsAgc;
    bool     sdRecording;
    bool     ecuConnected;
    char     profileTag[8];
    char     tempLabel[4];
};

void initDashboardUI(Adafruit_ILI9341 &display);

void updateDashboardUI(Adafruit_ILI9341 &display, const DashboardTelemetry &data);

#endif
