#ifndef ECU_H
#define ECU_H

#include <Arduino.h>

enum BikeProfile : uint8_t {
    PROFILE_UNKNOWN = 0,
    PROFILE_VARIO_K60,
    PROFILE_BEAT_K25G,
    PROFILE_BEAT_K0J
};

enum TableLayout : uint8_t {
    LAYOUT_NONE = 0,
    LAYOUT_WIDE_11_10,
    LAYOUT_17A_STD,
    LAYOUT_17B_ALT
};

struct EcuSessionInfo {
    uint8_t     ecmId[5];
    bool        hasEcmId;
    BikeProfile profile;
    uint8_t     liveTable;
    TableLayout layout;
    bool        detected;
    char        profileLabel[8];
    char        tempLabel[4];
};

static constexpr uint8_t DTC_MAX_CODES = 16;

struct DtcEntry {
    uint8_t mainCode;
    uint8_t subCode;
    bool    isCurrent;
};

struct DtcScanResult {
    bool     hasScanned;
    bool     scanSuccess;
    uint32_t lastScanMs;
    uint8_t  activeCount;
    uint8_t  storedCount;
    uint8_t  totalCount;
    DtcEntry entries[DTC_MAX_CODES];
    char     rawActiveHex[48];
    char     rawStoredHex[48];
};

enum DtcClearStatus : uint8_t {
    DTC_CLEAR_OK = 0,
    DTC_CLEAR_ERR_SCAN_FIRST,
    DTC_CLEAR_ERR_ENGINE_RUNNING,
    DTC_CLEAR_ERR_ECU_OFFLINE,
    DTC_CLEAR_ERR_NO_ACK,
    DTC_CLEAR_ERR_STILL_PRESENT
};

struct DtcClearResult {
    DtcClearStatus status;
    uint8_t        remainingActive;
    uint8_t        remainingStored;
    char           ackHex[24];
    char           message[96];
};

struct TABLE11RESPONSE {
    uint16_t rpm;
    float speedKPH;

    float tpsPercent;
    float tpsDeg;
    float tpsVolts;

    float ectTemp;
    float ectVolts;
    bool  hasEcuTemp;

    float iatTemp;
    float iatVolts;
    bool  hasIat;

    float battVolts;

    float mapPressure;
    float mapVolts;
    bool  hasMap;

    float injectorMs;
    float ignitionDeg;

    uint8_t iacvRaw;
    bool    hasIacv;

    bool  hasEcuVss;

    bool    hasO2;
    uint8_t o2SourceTable;
    uint8_t o2Raw;
    float   o2Volts;
    float   afrEst;
    uint8_t stftRaw;
    float   stftPercent;
    uint8_t o2HeaterRaw;
    float   o2HeaterVolts;

    uint32_t pollOkCount;
    uint32_t pollFailCount;
    uint16_t lastPollMs;
    char     rawLiveHex[80];
    char     rawO2Hex[32];
    char     rawD1Hex[48];
};

struct TABLED1RESPONSE {
    uint8_t engState;
    uint8_t switchState;
    uint8_t frameLen;
    bool    valid;
};

byte setupECU(bool debugMode);

void runHondaTableScanner();

void runWheelSpinByteDiffScanner(uint32_t durationMs = 5000);

bool autoDetectHondaECU();

EcuSessionInfo getEcuSessionInfo();

bool readHondaDtc(DtcScanResult *outResult = nullptr);

DtcScanResult getLastDtcScanResult();

void resetDtcScanState();

const char *getHondaDtcDescription(uint8_t mainCode, uint8_t subCode);

DtcClearResult clearHondaDtc(bool ecuIsConnected);

TABLE11RESPONSE showDataTable11();

TABLED1RESPONSE showDataTableD1();

byte bufferECUResponse();

void testTPS();

void testRPM();

uint16_t getLatestRPM();

float getLatestTPS();

bool pollLiveEcuFast();

void pollAuxEcuTablesThrottled();

bool pollLiveTable17Fast();

#endif
