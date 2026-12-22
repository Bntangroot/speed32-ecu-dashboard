#ifndef GPS_H
#define GPS_H

#include <Arduino.h>
#include <TinyGPS++.h>

#define GPS_RX 12
#define GPS_TX 14

#define GPS_DEFAULT_BAUD 9600
#define GPS_TARGET_BAUD  38400

struct GPSRESPONSE {
    double speedMPH;
    double speedKPH;
    int gpsLock;
    const char* cardinalDirection;
    double latitude;
    double longitude;
    double altitudeMeters;
    uint32_t satellites;
    int gpsValid;
    uint32_t sentencesParsed;
    float updateRateHz;

    bool rxActive;
    bool gpsDetected;
    uint32_t rxBytes;
    uint32_t failedChecksums;
    uint32_t activeBaud;
    uint8_t  satsInView;
    uint8_t  satsWithSnr;
    uint8_t  maxSnrDb;
    uint32_t gsvSentences;
    uint8_t  idlePin14;
    uint8_t  idlePin12;
    bool     rate10HzActive;

    bool     hwMonValid;
    uint8_t  antStatus;
    uint8_t  antPower;
    uint8_t  jamState;
    uint8_t  jamInd;
    uint16_t noisePerMS;
    uint16_t agcCnt;
    char     chipVersion[36];
    char lastNmea[96];
};

extern TinyGPSPlus gps;

void initGpsM8N();

void setupGPS();

GPSRESPONSE readGPS();

void processGPSStream();

void factoryResetGpsToRomDefaults();

#endif
