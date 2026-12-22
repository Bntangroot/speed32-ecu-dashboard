#include <Arduino.h>

#include "utils.h"
#include "ecu.h"

#define bike Serial2
#define debug Serial

#define TX_PIN 17
#define RX_PIN 16

#define PACKET_BUFFER_SIZE 128

const byte ECU_WAKEUP[] = {
    0xFE,
    0x04,
    0x72,
    0x8C
};

const byte ECU_WAKEUP_RESPONSE[] = {
    0x0E,
    0x04,
    0x72,
    0x7C
};

const byte ECU_INIT[] = {
    0x72,
    0x05,
    0x00,
    0xF0,
    0x99
};

const byte ECU_INIT_RESPONSE[] = {
    0x02,
    0x04,
    0x00,
    0xFA
};

#define TPS_RAW_MIN 5888.0f
#define TPS_RAW_MAX 57244.0f

static uint16_t latestRPM = 0;
static float latestTPS = 0.0f;

void printHexBuffer(
    const byte *buffer,
    int length
) {

    if (length <= 0) {

        debug.println("NONE");

        return;
    }

    for (
        int i = 0;
        i < length;
        i++
    ) {

        if (
            buffer[i] < 0x10
        ) {

            debug.print("0");
        }

        debug.print(
            buffer[i],
            HEX
        );

        if (
            i < length - 1
        ) {

            debug.print(" ");
        }
    }

    debug.println();
}

void printTX(
    const char *name,
    const byte *buffer,
    int length
) {

    debug.print(
        "[ECU TX] "
    );

    debug.print(
        name
    );

    debug.print(
        " : "
    );

    printHexBuffer(
        buffer,
        length
    );
}

void clearECURX() {

    while (
        bike.available() > 0
    ) {

        bike.read();
    }
}

bool packetEquals(
    const byte *received,
    int receivedLength,
    const byte *expected,
    int expectedLength
) {

    if (
        receivedLength !=
        expectedLength
    ) {

        return false;
    }

    for (
        int i = 0;
        i < expectedLength;
        i++
    ) {

        if (
            received[i] !=
            expected[i]
        ) {

            return false;
        }
    }

    return true;
}

int captureResponse(
    byte *buffer,
    int maxLength,
    const byte *txPacket,
    int txLength,
    unsigned long timeout
) {

    byte raw[
        PACKET_BUFFER_SIZE
    ];

    int rawCount = 0;

    unsigned long start =
        millis();

    while (
        millis() - start <
        timeout
    ) {

        while (
            bike.available() > 0
        ) {

            byte value =
                bike.read();

            if (
                rawCount <
                PACKET_BUFFER_SIZE
            ) {

                raw[
                    rawCount++
                ] = value;
            }
        }

        delay(1);
    }

    int responseStart = 0;

    if (
        rawCount >= txLength
    ) {

        bool echoFound = true;

        for (
            int i = 0;
            i < txLength;
            i++
        ) {

            if (
                raw[i] !=
                txPacket[i]
            ) {

                echoFound = false;

                break;
            }
        }

        if (echoFound) {

            responseStart =
                txLength;

            debug.print(
                "[ECU] TX echo removed: "
            );

            printHexBuffer(
                raw,
                txLength
            );
        }
    }

    int responseCount = 0;

    for (
        int i = responseStart;
        i < rawCount;
        i++
    ) {

        if (
            responseCount >=
            maxLength
        ) {

            break;
        }

        buffer[
            responseCount++
        ] =
            raw[i];
    }

    return responseCount;
}

void fastInit() {

    debug.println();

    debug.println(
        "[ECU] FAST INIT"
    );

    pinMode(
        TX_PIN,
        OUTPUT
    );

    debug.println(
        "[ECU] K-Line LOW 70 ms"
    );

    digitalWrite(
        TX_PIN,
        LOW
    );

    delay(70);

    debug.println(
        "[ECU] K-Line HIGH 120 ms"
    );

    digitalWrite(
        TX_PIN,
        HIGH
    );

    delay(120);
}

byte setupECU(
    bool debugMode
) {

    debug.println();

    debug.println(
        "================================"
    );

    debug.println(
        " HONDA K-LINE ECU"
    );

    debug.println(
        "================================"
    );

    debug.println(
        "UART : Serial2"
    );

    debug.println(
        "Baud : 10400"
    );

    debug.println(
        "Mode : 8N1"
    );

    debug.println(
        "RX   : GPIO16"
    );

    debug.println(
        "TX   : GPIO17"
    );

    bike.end();

    fastInit();

    debug.println(
        "[ECU] Starting UART 10400..."
    );

    bike.begin(
        10400,
        SERIAL_8N1,
        RX_PIN,
        TX_PIN
    );

    delay(20);

    clearECURX();

    debug.println();

    debug.println(
        "[ECU] Sending WAKEUP..."
    );

    printTX(
        "WAKEUP",
        ECU_WAKEUP,
        sizeof(ECU_WAKEUP)
    );

    bike.write(
        ECU_WAKEUP,
        sizeof(ECU_WAKEUP)
    );

    bike.flush();

    debug.println(
        "[ECU] Waiting wakeup response..."
    );

    byte wakeResponse[
        PACKET_BUFFER_SIZE
    ];

    int wakeCount =
        captureResponse(
            wakeResponse,
            PACKET_BUFFER_SIZE,
            ECU_WAKEUP,
            sizeof(ECU_WAKEUP),
            500
        );

    debug.print(
        "[ECU RX] Wakeup: "
    );

    printHexBuffer(
        wakeResponse,
        wakeCount
    );

    if (
        !packetEquals(
            wakeResponse,
            wakeCount,
            ECU_WAKEUP_RESPONSE,
            sizeof(ECU_WAKEUP_RESPONSE)
        )
    ) {

        debug.println(
            "[ECU] WAKEUP FAILED"
        );

        return 0;
    }

    debug.println(
        "[ECU] WAKEUP OK"
    );

    delay(20);

    clearECURX();

    debug.println();

    debug.println(
        "[ECU] Sending INIT..."
    );

    printTX(
        "INIT",
        ECU_INIT,
        sizeof(ECU_INIT)
    );

    bike.write(
        ECU_INIT,
        sizeof(ECU_INIT)
    );

    bike.flush();

    debug.println(
        "[ECU] Waiting INIT response..."
    );

    byte initResponse[
        PACKET_BUFFER_SIZE
    ];

    int initCount =
        captureResponse(
            initResponse,
            PACKET_BUFFER_SIZE,
            ECU_INIT,
            sizeof(ECU_INIT),
            1000
        );

    debug.print(
        "[ECU RX] INIT: "
    );

    printHexBuffer(
        initResponse,
        initCount
    );

    if (
        !packetEquals(
            initResponse,
            initCount,
            ECU_INIT_RESPONSE,
            sizeof(ECU_INIT_RESPONSE)
        )
    ) {

        debug.println(
            "[ECU] INIT FAILED"
        );

        return 0;
    }

    debug.println();

    debug.println(
        "================================"
    );

    debug.println(
        " ECU STATUS: CONNECTED"
    );

    debug.println(
        "================================"
    );

    return 1;
}

int requestTable(
    byte tableID,
    byte *response,
    int maxLength,
    unsigned long timeout
) {

    byte data[] = {
        0x72,
        0x05,
        0x71,
        tableID
    };

    byte checksum =
        calcChecksum(
            data,
            sizeof(data)
        );

    byte request[] = {
        0x72,
        0x05,
        0x71,
        tableID,
        checksum
    };

    clearECURX();

    debug.print(
        "[ECU TX] TABLE 0x"
    );

    if (
        tableID < 0x10
    ) {

        debug.print("0");
    }

    debug.print(
        tableID,
        HEX
    );

    debug.print(
        " : "
    );

    printHexBuffer(
        request,
        sizeof(request)
    );

    bike.write(
        request,
        sizeof(request)
    );

    bike.flush();

    int count =
        captureResponse(
            response,
            maxLength,
            request,
            sizeof(request),
            timeout
        );

    debug.print(
        "[ECU RX] TABLE 0x"
    );

    if (
        tableID < 0x10
    ) {

        debug.print("0");
    }

    debug.print(
        tableID,
        HEX
    );

    debug.print(
        " : "
    );

    printHexBuffer(
        response,
        count
    );

    return count;
}

float convertTPS(
    uint16_t raw
) {

    float percentage =
        (
            (float)raw -
            TPS_RAW_MIN
        )
        /
        (
            TPS_RAW_MAX -
            TPS_RAW_MIN
        )
        *
        100.0f;

    if (
        percentage < 0.0f
    ) {

        percentage = 0.0f;
    }

    if (
        percentage > 100.0f
    ) {

        percentage = 100.0f;
    }

    return percentage;
}

void testTPS() {

    byte response[
        PACKET_BUFFER_SIZE
    ];

    int count =
        requestTable(
            0x17,
            response,
            PACKET_BUFFER_SIZE,
            500
        );

    if (
        count < 8
    ) {

        debug.println(
            "[TPS] No valid Table 17 response"
        );

        return;
    }

    if (
        response[0] != 0x02 ||
        response[2] != 0x71 ||
        response[3] != 0x17
    ) {

        debug.println(
            "[TPS] Invalid Table 17 packet"
        );

        return;
    }

    uint16_t rawTPS =
        (
            (uint16_t)response[6]
            << 8
        )
        |
        response[7];

    float tps =
        convertTPS(
            rawTPS
        );

    latestTPS =
        tps;

    debug.println();

    debug.println(
        "================================"
    );

    debug.println(
        " TPS LIVE DATA"
    );

    debug.println(
        "================================"
    );

    debug.print(
        "RAW TPS    : "
    );

    debug.println(
        rawTPS
    );

    debug.print(
        "TPS        : "
    );

    debug.print(
        tps,
        1
    );

    debug.println(
        " %"
    );

    debug.println(
        "================================"
    );
}

void testRPM() {

    byte response[
        PACKET_BUFFER_SIZE
    ];

    int count =
        requestTable(
            0x17,
            response,
            PACKET_BUFFER_SIZE,
            500
        );

    if (
        count < 8
    ) {

        debug.println(
            "[RPM] No valid Table 17 response"
        );

        return;
    }

    if (
        response[0] != 0x02 ||
        response[2] != 0x71 ||
        response[3] != 0x17
    ) {

        debug.println(
            "[RPM] Invalid Table 17 packet"
        );

        return;
    }

    uint16_t rawRPM =
        (
            (uint16_t)response[4]
            << 8
        )
        |
        response[5];

    latestRPM =
        rawRPM;

    debug.println();

    debug.println(
        "================================"
    );

    debug.println(
        " RPM LIVE TEST"
    );

    debug.println(
        "================================"
    );

    debug.print(
        "TABLE 17 : "
    );

    printHexBuffer(
        response,
        count
    );

    debug.print(
        "BYTE[4]  : 0x"
    );

    if (
        response[4] < 0x10
    ) {

        debug.print("0");
    }

    debug.println(
        response[4],
        HEX
    );

    debug.print(
        "BYTE[5]  : 0x"
    );

    if (
        response[5] < 0x10
    ) {

        debug.print("0");
    }

    debug.println(
        response[5],
        HEX
    );

    debug.print(
        "RAW RPM  : "
    );

    debug.println(
        rawRPM
    );

    debug.println(
        "================================"
    );
}

uint16_t getLatestRPM() {

    return latestRPM;
}

float getLatestTPS() {

    return latestTPS;
}

struct KnownEcmEntry {
    uint8_t     id[5];
    BikeProfile profile;
    const char *name;
};

static const KnownEcmEntry KNOWN_ECM_IDS[] = {

    { { 0x01, 0x01, 0x34, 0x0F, 0x01 }, PROFILE_BEAT_K25G, "Honda Beat FI K25-901" },

};

static EcuSessionInfo ecuSession = {
    { 0, 0, 0, 0, 0 },
    false,
    PROFILE_UNKNOWN,
    0x17,
    LAYOUT_NONE,
    false,
    "",
    "NTC"
};

static TABLE11RESPONSE latestTableData = {};
static TABLED1RESPONSE latestTableD1   = { 0, 0, 0, false };
static bool sessionVssDetected         = false;
static DtcScanResult dtcState          = {};
static uint8_t auxO2Table              = 0x20;
static bool    auxO2Disabled           = false;
static bool    auxD1Disabled           = false;
static uint32_t lastO2PollMs           = 0;
static uint32_t lastD1PollMs           = 0;

static void formatHexStr(const byte *buf, int len, char *out, size_t outSize);

static float estimateNarrowbandAfr(float volts) {
    static const float V[]   = { 0.00f, 0.10f, 0.20f, 0.45f, 0.60f, 0.75f, 0.90f, 1.00f };
    static const float AFR[] = { 15.8f, 15.4f, 15.1f, 14.7f, 14.2f, 13.6f, 13.0f, 12.6f };
    const int n = (int)(sizeof(V) / sizeof(V[0]));
    if (volts <= V[0]) return AFR[0];
    for (int i = 1; i < n; i++) {
        if (volts <= V[i]) {
            return AFR[i - 1] + (volts - V[i - 1]) / (V[i] - V[i - 1]) * (AFR[i] - AFR[i - 1]);
        }
    }
    return AFR[n - 1];
}

static const char *layoutNameStr(TableLayout layout) {
    switch (layout) {
        case LAYOUT_WIDE_11_10: return "LAYOUT_WIDE (Table 0x11/0x10)";
        case LAYOUT_17A_STD:    return "LAYOUT_17A (Table 0x17 Std, EOT/ECT @ resp[9])";
        case LAYOUT_17B_ALT:    return "LAYOUT_17B (Table 0x17 Alt, ECT/EOT @ resp[13], VSS @ resp[19])";
        default:                return "LAYOUT_NONE";
    }
}

static const char *profileNameStr(BikeProfile profile) {
    switch (profile) {
        case PROFILE_VARIO_K60: return "PROFILE_VARIO_K60 (Vario 125 LED Old - ECT)";
        case PROFILE_BEAT_K25G: return "PROFILE_BEAT_K25G (Beat FI eSP K25G/K44 - EOT)";
        case PROFILE_BEAT_K0J:  return "PROFILE_BEAT_K0J (Beat K0J/K1A 2020-2023 - EOT/VSS)";
        default:                return "PROFILE_UNKNOWN (Generic Honda K-Line)";
    }
}

static void syncSessionLabels() {
    if (ecuSession.profile == PROFILE_VARIO_K60) {
        strlcpy(ecuSession.profileLabel, "K60", sizeof(ecuSession.profileLabel));
        strlcpy(ecuSession.tempLabel, "ECT", sizeof(ecuSession.tempLabel));
    } else if (ecuSession.profile == PROFILE_BEAT_K25G) {
        strlcpy(ecuSession.profileLabel, "K25G", sizeof(ecuSession.profileLabel));
        strlcpy(ecuSession.tempLabel, "EOT", sizeof(ecuSession.tempLabel));
    } else if (ecuSession.profile == PROFILE_BEAT_K0J) {
        strlcpy(ecuSession.profileLabel, "K0J", sizeof(ecuSession.profileLabel));
        strlcpy(ecuSession.tempLabel, "EOT", sizeof(ecuSession.tempLabel));
    } else if (ecuSession.detected) {
        strlcpy(ecuSession.profileLabel, "ECU", sizeof(ecuSession.profileLabel));
        strlcpy(ecuSession.tempLabel, "ECT", sizeof(ecuSession.tempLabel));
    } else {
        ecuSession.profileLabel[0] = '\0';
        strlcpy(ecuSession.tempLabel, "--", sizeof(ecuSession.tempLabel));
    }
}

static bool queryHondaServiceWhitelisted(
    uint8_t serviceID,
    uint8_t argByte,
    byte *respOut,
    int maxLen,
    int *respLenOut,
    bool *csOkOut,
    unsigned long timeoutMs = 180
) {
    if (respLenOut) *respLenOut = 0;
    if (csOkOut)    *csOkOut    = false;

    bool allowed = (serviceID == 0x71) ||
                   (serviceID == 0x74) ||
                   (serviceID == 0x73) ||
                   (serviceID == 0x60 && argByte == 0x03);
    if (!allowed) {
        return false;
    }

    byte request[5] = { 0x72, 0x05, serviceID, argByte, 0x00 };
    request[4] = calcChecksum(request, 4);

    clearECURX();
    bike.write(request, sizeof(request));
    bike.flush();

    byte raw[PACKET_BUFFER_SIZE];
    int rawCount = 0;
    const int txLen = (int)sizeof(request);

    unsigned long startMs    = millis();
    unsigned long lastByteMs = startMs;
    const unsigned long idleGapMs = 15;

    while (millis() - startMs < timeoutMs) {
        bool gotByte = false;
        while (bike.available() > 0) {
            byte b = bike.read();
            if (rawCount < PACKET_BUFFER_SIZE) {
                raw[rawCount++] = b;
            }
            gotByte = true;
            lastByteMs = millis();
        }

        if (rawCount >= txLen + 2) {
            bool hasEcho = true;
            for (int i = 0; i < txLen; i++) {
                if (raw[i] != request[i]) {
                    hasEcho = false;
                    break;
                }
            }
            int respStart = hasEcho ? txLen : 0;
            int respAvail = rawCount - respStart;
            if (respAvail >= 2) {
                int expectedLen = raw[respStart + 1];
                if (expectedLen >= 5 && expectedLen <= 64 && respAvail >= expectedLen) {
                    break;
                }
            }
        }

        if (rawCount >= txLen + 5 && (millis() - lastByteMs) >= idleGapMs) {
            break;
        }

        if (!gotByte) {
            delay(1);
        }
    }

    int respStart = 0;
    if (rawCount >= txLen) {
        bool echoFound = true;
        for (int i = 0; i < txLen; i++) {
            if (raw[i] != request[i]) {
                echoFound = false;
                break;
            }
        }
        if (echoFound) {
            respStart = txLen;
        }
    }

    int count = rawCount - respStart;
    if (count < 5) {
        return false;
    }

    const byte *resp = &raw[respStart];
    int copyLen = (count < maxLen) ? count : maxLen;
    if (respOut && copyLen > 0) {
        memcpy(respOut, resp, copyLen);
    }

    int frameLen = resp[1];
    int validLen = (frameLen >= 5 && frameLen <= copyLen) ? frameLen : copyLen;
    if (respLenOut) {
        *respLenOut = validLen;
    }

    bool csOk = false;
    if (frameLen >= 5 && frameLen <= count) {
        uint8_t sum = 0;
        for (int i = 0; i < frameLen; i++) {
            sum += resp[i];
        }
        csOk = (sum == 0);
    }
    if (csOkOut) {
        *csOkOut = csOk;
    }

    return true;
}

static bool queryHondaTableReadOnly(
    uint8_t tableID,
    byte *respOut,
    int maxLen,
    int *respLenOut,
    bool *csOkOut,
    unsigned long timeoutMs = 180
) {
    return queryHondaServiceWhitelisted(0x71, tableID, respOut, maxLen, respLenOut, csOkOut, timeoutMs);
}

static bool decodeHondaLiveFrame(
    uint8_t tableID,
    TableLayout layout,
    const byte *resp,
    int len,
    TABLE11RESPONSE &out,
    bool updateVssLatch = true
) {
    if (len < 19) {
        return false;
    }
    if (resp[0] != 0x02 || resp[2] != 0x71 || resp[3] != tableID) {
        return false;
    }

    if (layout == LAYOUT_NONE) {
        if (tableID == 0x11 || tableID == 0x10) {
            layout = LAYOUT_WIDE_11_10;
        } else if (tableID == 0x17) {
            layout = (resp[9] == 0xFF) ? LAYOUT_17B_ALT : LAYOUT_17A_STD;
        } else {
            layout = LAYOUT_17A_STD;
        }
    }

    out.rpm        = ((uint16_t)resp[4] << 8) | resp[5];
    out.tpsVolts   = (float)resp[6] * (5.0f / 256.0f);
    out.tpsDeg     = (float)resp[7] * 0.5f;
    out.tpsPercent = constrain((float)resp[7] / 1.6f, 0.0f, 100.0f);

    uint8_t rawVssByte = 0x00;
    bool vssBytePresent = false;

    if (layout == LAYOUT_WIDE_11_10) {

        bool openTemp  = (resp[8] == 0xFF && resp[9] <= 0x14);
        out.ectVolts   = (float)resp[8] * (5.0f / 256.0f);
        out.hasEcuTemp = (resp[9] != 0xFF && !openTemp);
        out.ectTemp    = out.hasEcuTemp ? ((float)resp[9] - 40.0f) : 0.0f;

        out.iatVolts   = (float)resp[10] * (5.0f / 256.0f);
        out.hasIat     = (resp[11] != 0xFF);
        out.iatTemp    = out.hasIat ? ((float)resp[11] - 40.0f) : 0.0f;

        out.mapVolts    = (float)resp[12] * (5.0f / 256.0f);
        out.hasMap      = (resp[13] != 0xFF);
        out.mapPressure = out.hasMap ? (float)resp[13] : 0.0f;

        out.battVolts   = (len >= 18) ? ((float)resp[16] / 10.0f) : 0.0f;
        out.injectorMs  = (len >= 21) ? ((((uint16_t)resp[18] << 8) | resp[19]) / 65535.0f * 265.5f) : 0.0f;
        out.ignitionDeg = (len >= 22) ? (-64.0f + (float)resp[20] * 0.5f) : 0.0f;
        out.hasIacv     = (len >= 23 && resp[21] != 0xFF);
        out.iacvRaw     = out.hasIacv ? resp[21] : 0;

        if (len >= 19) {
            rawVssByte = resp[17];
            vssBytePresent = true;
        }
    } else if (layout == LAYOUT_17B_ALT) {

        out.iatVolts   = (float)resp[10] * (5.0f / 256.0f);
        out.hasIat     = (resp[11] != 0xFF);
        out.iatTemp    = out.hasIat ? ((float)resp[11] - 40.0f) : 0.0f;

        bool openTemp  = (resp[12] == 0xFF && resp[13] <= 0x14);
        out.ectVolts   = (float)resp[12] * (5.0f / 256.0f);
        out.hasEcuTemp = (resp[13] != 0xFF && !openTemp);
        out.ectTemp    = out.hasEcuTemp ? ((float)resp[13] - 40.0f) : 0.0f;

        out.hasMap      = false;
        out.mapVolts    = 0.0f;
        out.mapPressure = 0.0f;

        out.battVolts   = (float)resp[14] / 10.0f;
        out.injectorMs  = (len >= 18) ? ((((uint16_t)resp[15] << 8) | resp[16]) / 65535.0f * 265.5f) : 0.0f;
        out.ignitionDeg = (len >= 19) ? (-64.0f + (float)resp[17] * 0.5f) : 0.0f;
        out.hasIacv     = (len >= 20 && resp[18] != 0xFF);
        out.iacvRaw     = out.hasIacv ? resp[18] : 0;

        if (len >= 21) {
            rawVssByte = resp[19];
            vssBytePresent = true;
        }
    } else {

        bool openTemp  = (resp[8] == 0xFF && resp[9] <= 0x14);
        out.ectVolts   = (float)resp[8] * (5.0f / 256.0f);
        out.hasEcuTemp = (resp[9] != 0xFF && !openTemp);
        out.ectTemp    = out.hasEcuTemp ? ((float)resp[9] - 40.0f) : 0.0f;

        out.iatVolts   = (float)resp[10] * (5.0f / 256.0f);
        out.hasIat     = (resp[11] != 0xFF);
        out.iatTemp    = out.hasIat ? ((float)resp[11] - 40.0f) : 0.0f;

        out.mapVolts    = (float)resp[12] * (5.0f / 256.0f);
        out.hasMap      = (resp[13] != 0xFF);
        out.mapPressure = out.hasMap ? (float)resp[13] : 0.0f;

        out.battVolts   = (float)resp[14] / 10.0f;
        out.injectorMs  = (len >= 18) ? ((((uint16_t)resp[15] << 8) | resp[16]) / 65535.0f * 265.5f) : 0.0f;
        out.ignitionDeg = (len >= 19) ? (-64.0f + (float)resp[17] * 0.5f) : 0.0f;
        out.hasIacv     = (len >= 20 && resp[18] != 0xFF);
        out.iacvRaw     = out.hasIacv ? resp[18] : 0;

        if (len >= 21) {
            rawVssByte = resp[19];
            vssBytePresent = true;
        }
    }

    formatHexStr(resp, len, out.rawLiveHex, sizeof(out.rawLiveHex));

    if (vssBytePresent && rawVssByte != 0xFF) {
        out.speedKPH = (float)rawVssByte;
        if (updateVssLatch && rawVssByte > 0) {
            sessionVssDetected = true;
        }
    } else {
        out.speedKPH = 0.0f;
    }
    out.hasEcuVss = sessionVssDetected;

    return true;
}

void runHondaTableScanner() {
    static const uint8_t scanTables[] = { 0x00, 0x11, 0x17, 0x20, 0xD1 };
    static const char   *scanDesc[]   = {
        "ECM ID (5-Byte)",
        "Live Data Wide",
        "Live Data Scooter",
        "O2 Sensor & STFT",
        "Switch / Eng State"
    };

    debug.println();
    debug.println("============================================================");
    debug.println(" [K-LINE SCANNER] LIVE TABLE & ECM ID DUMP (100% READ-ONLY)");
    debug.println(" Ketik 's' di Serial Monitor kapan saja untuk scan ulang.");
    debug.println("============================================================");

    for (size_t i = 0; i < sizeof(scanTables); i++) {
        uint8_t tbl = scanTables[i];
        byte req[5] = { 0x72, 0x05, 0x71, tbl, 0x00 };
        req[4] = calcChecksum(req, 4);

        byte resp[64];
        int respLen = 0;
        bool csOk   = false;
        bool gotReply = queryHondaTableReadOnly(tbl, resp, sizeof(resp), &respLen, &csOk, 220);

        debug.printf("\n[SCAN %u/5] Table 0x%02X (%s)\n", (unsigned)(i + 1), tbl, scanDesc[i]);
        debug.printf("  TX  : %02X %02X %02X %02X %02X\n", req[0], req[1], req[2], req[3], req[4]);

        if (!gotReply || respLen <= 0) {
            debug.println("  RX  : (NO REPLY / TIMEOUT)");
        } else {
            debug.printf("  RX  : ");
            printHexBuffer(resp, respLen);
            debug.printf("  META: Len=%d (0x%02X) | CS=%s | Status=%s\n",
                         respLen, (unsigned)respLen,
                         csOk ? "OK" : "ERR",
                         (respLen == 5) ? "EMPTY (Tidak Didukung)" : "ACTIVE");

            if (tbl == 0x00 && csOk && respLen >= 10 && resp[0] == 0x02 && resp[2] == 0x71 && resp[3] == 0x00) {
                debug.printf("  >>> ECM ID 5-BYTE (resp[4..8]) : %02X %02X %02X %02X %02X\n",
                             resp[4], resp[5], resp[6], resp[7], resp[8]);
                debug.printf("  >>> COPY KE KNOWN_ECM_IDS[]    : { 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X }\n",
                             resp[4], resp[5], resp[6], resp[7], resp[8]);
            }

            if ((tbl == 0x17 || tbl == 0x11) && csOk && respLen >= 19 && resp[0] == 0x02 && resp[2] == 0x71 && resp[3] == tbl) {
                TableLayout previewLayout = (tbl == 0x11) ? LAYOUT_WIDE_11_10
                                          : (resp[9] == 0xFF ? LAYOUT_17B_ALT : LAYOUT_17A_STD);
                TABLE11RESPONSE preview = {};
                if (decodeHondaLiveFrame(tbl, previewLayout, resp, respLen, preview, false)) {
                    debug.printf("  >>> DETECTED LAYOUT : %s\n", layoutNameStr(previewLayout));
                    debug.printf("  >>> QUICK DECODE    : RPM=%u | TPS=%.1f%% (%.2fV, %.1f deg) | BATT=%.1fV | TEMP=%s (%.1fC) | IAT=%s (%.1fC) | MAP=%s (%.0fkPa) | INJ=%.2fms | IGN=%.1fdeg | VSS=%.0fkm/h\n",
                                 (unsigned)preview.rpm,
                                 preview.tpsPercent, preview.tpsVolts, preview.tpsDeg,
                                 preview.battVolts,
                                 preview.hasEcuTemp ? "OK" : "N/A(FF)", preview.ectTemp,
                                 preview.hasIat     ? "OK" : "N/A(FF)", preview.iatTemp,
                                 preview.hasMap     ? "OK" : "N/A(FF)", preview.mapPressure,
                                 preview.injectorMs, preview.ignitionDeg, preview.speedKPH);
                }
            }

            if (tbl == 0xD1 && csOk && respLen >= 11 && resp[0] == 0x02 && resp[2] == 0x71 && resp[3] == 0xD1) {
                latestTableD1.switchState = resp[4];
                latestTableD1.engState    = resp[9];
                debug.printf("  >>> D1 DECODED      : switchState=0x%02X | engState=0x%02X (Len=%d)\n",
                             latestTableD1.switchState, latestTableD1.engState, respLen);
            }
        }

        delay(45);
    }

    debug.println("\n[SCAN 6/6] Scan Error (Current DTC 0x74 & Stored DTC 0x73)");
    readHondaDtc(nullptr);

    debug.println("============================================================");
    debug.println();
}

void runWheelSpinByteDiffScanner(uint32_t durationMs) {
    uint8_t tbl = ecuSession.liveTable ? ecuSession.liveTable : 0x17;
    byte base[64] = {0};
    int baseLen = 0;
    bool csOk = false;

    debug.println();
    debug.println("============================================================");
    debug.printf(" [VSS DIFF SCANNER] Table 0x%02X (100%% READ-ONLY, %lu ms)\n",
                 (unsigned)tbl, (unsigned long)durationMs);
    debug.println(" Putar roda belakang sekarang untuk melihat byte yang berubah!");
    debug.println("============================================================");

    if (!queryHondaTableReadOnly(tbl, base, sizeof(base), &baseLen, &csOk, 220) || !csOk || baseLen < 10) {
        debug.println("[VSS DIFF] GAGAL mengambil frame baseline dari ECU.");
        return;
    }

    debug.print("  BASELINE: ");
    printHexBuffer(base, baseLen);

    uint8_t minVal[64];
    uint8_t maxVal[64];
    memcpy(minVal, base, baseLen);
    memcpy(maxVal, base, baseLen);

    uint32_t framesOk = 0;
    uint32_t startMs = millis();
    while (millis() - startMs < durationMs) {
        byte cur[64];
        int curLen = 0;
        bool curCs = false;
        if (queryHondaTableReadOnly(tbl, cur, sizeof(cur), &curLen, &curCs, 180) && curCs && curLen == baseLen) {
            framesOk++;
            for (int i = 4; i < baseLen - 1; i++) {
                if (cur[i] < minVal[i]) minVal[i] = cur[i];
                if (cur[i] > maxVal[i]) maxVal[i] = cur[i];
            }
        }
        delay(45);
    }

    debug.printf("  SELESAI (%lu frame valid). Ringkasan byte payload yang berubah:\n", (unsigned long)framesOk);
    int changedCnt = 0;
    for (int i = 4; i < baseLen - 1; i++) {
        if (minVal[i] != maxVal[i]) {
            changedCnt++;
            debug.printf("    -> resp[%2d] (d[%2d]) : base=0x%02X | min=0x%02X (%3u) .. max=0x%02X (%3u)\n",
                         i, i - 4, base[i], minVal[i], (unsigned)minVal[i], maxVal[i], (unsigned)maxVal[i]);
        }
    }
    if (changedCnt == 0) {
        debug.println("    (Tidak ada byte payload yang berubah — cek apakah motor punya VSS digital atau putar roda lebih cepat)");
    }
    debug.println("============================================================");
}

bool autoDetectHondaECU() {
    memset(&ecuSession, 0, sizeof(ecuSession));
    ecuSession.profile   = PROFILE_UNKNOWN;
    ecuSession.liveTable = 0x17;
    ecuSession.layout    = LAYOUT_NONE;
    ecuSession.detected  = false;
    sessionVssDetected   = false;
    auxO2Table           = 0x20;
    auxO2Disabled        = false;
    auxD1Disabled        = false;
    lastO2PollMs         = 0;
    lastD1PollMs         = 0;
    syncSessionLabels();

    byte buf[64];
    int len   = 0;
    bool csOk = false;

    if (queryHondaTableReadOnly(0x00, buf, sizeof(buf), &len, &csOk, 220) &&
        csOk && len >= 10 && buf[0] == 0x02 && buf[2] == 0x71 && buf[3] == 0x00)
    {
        memcpy(ecuSession.ecmId, &buf[4], 5);
        ecuSession.hasEcmId = true;

        for (size_t i = 0; i < sizeof(KNOWN_ECM_IDS) / sizeof(KNOWN_ECM_IDS[0]); i++) {
            if (memcmp(ecuSession.ecmId, KNOWN_ECM_IDS[i].id, 5) == 0) {
                ecuSession.profile = KNOWN_ECM_IDS[i].profile;
                debug.printf("[AUTO-DETECT] Tier 1 MATCH ECM ID -> %s\n", KNOWN_ECM_IDS[i].name);
                break;
            }
        }
        if (ecuSession.profile == PROFILE_UNKNOWN) {
            debug.printf("[AUTO-DETECT] Tier 1 ECM ID %02X %02X %02X %02X %02X belum terdaftar -> lanjut Tier 2 Probing\n",
                         ecuSession.ecmId[0], ecuSession.ecmId[1], ecuSession.ecmId[2],
                         ecuSession.ecmId[3], ecuSession.ecmId[4]);
        }
    }
    delay(45);

    static const uint8_t candidates[] = { 0x17, 0x11, 0x10, 0x13 };
    for (size_t i = 0; i < sizeof(candidates); i++) {
        uint8_t tbl = candidates[i];
        len = 0;
        csOk = false;

        if (!queryHondaTableReadOnly(tbl, buf, sizeof(buf), &len, &csOk, 220)) {
            delay(40);
            continue;
        }

        if (!csOk || len <= 5 || len < 19 || buf[0] != 0x02 || buf[2] != 0x71 || buf[3] != tbl) {
            delay(40);
            continue;
        }

        ecuSession.liveTable = tbl;
        ecuSession.detected  = true;

        if (tbl == 0x11 || tbl == 0x10) {
            ecuSession.layout = LAYOUT_WIDE_11_10;
        } else if (tbl == 0x17) {
            ecuSession.layout = (buf[9] == 0xFF) ? LAYOUT_17B_ALT : LAYOUT_17A_STD;
        } else {
            ecuSession.layout = LAYOUT_17A_STD;
        }

        if (ecuSession.profile == PROFILE_UNKNOWN) {
            if (ecuSession.layout == LAYOUT_17B_ALT) {

                ecuSession.profile = PROFILE_VARIO_K60;
            } else if (ecuSession.layout == LAYOUT_17A_STD &&
                       buf[10] == 0xFF && buf[11] == 0xFF && buf[12] == 0xFF && buf[13] == 0xFF) {

                ecuSession.profile = PROFILE_BEAT_K25G;
            } else {

                delay(45);
                byte d1Buf[32];
                int d1Len = 0;
                bool d1Cs = false;
                if (queryHondaTableReadOnly(0xD1, d1Buf, sizeof(d1Buf), &d1Len, &d1Cs, 200) &&
                    d1Cs && d1Len >= 12 && d1Buf[0] == 0x02 && d1Buf[2] == 0x71 && d1Buf[3] == 0xD1)
                {
                    ecuSession.profile        = PROFILE_VARIO_K60;
                    latestTableD1.switchState = d1Buf[4];
                    latestTableD1.engState    = d1Buf[9];
                } else {
                    ecuSession.profile = PROFILE_BEAT_K25G;
                    if (d1Cs && d1Len >= 11 && d1Buf[0] == 0x02 && d1Buf[2] == 0x71 && d1Buf[3] == 0xD1) {
                        latestTableD1.switchState = d1Buf[4];
                        latestTableD1.engState    = d1Buf[9];
                    }
                }
            }
        }

        syncSessionLabels();

        if (decodeHondaLiveFrame(tbl, ecuSession.layout, buf, len, latestTableData)) {
            latestRPM = latestTableData.rpm;
            latestTPS = latestTableData.tpsPercent;
        }

        debug.println("------------------------------------------------------------");
        debug.printf("[AUTO-DETECT] HASIL : %s\n", profileNameStr(ecuSession.profile));
        debug.printf("[AUTO-DETECT] TABEL : 0x%02X | %s\n", ecuSession.liveTable, layoutNameStr(ecuSession.layout));
        debug.printf("[AUTO-DETECT] LABEL : Profil='%s' | Suhu='%s' (ECU Temp=%s)\n",
                     ecuSession.profileLabel,
                     latestTableData.hasEcuTemp ? ecuSession.tempLabel : "NTC",
                     latestTableData.hasEcuTemp ? "ACTIVE" : "FALLBACK_NTC");
        debug.println("------------------------------------------------------------");
        return true;
    }

    ecuSession.liveTable = 0x17;
    ecuSession.layout    = LAYOUT_NONE;
    ecuSession.detected  = false;
    syncSessionLabels();
    debug.println("[AUTO-DETECT] PERINGATAN: Tidak ada tabel live merespons; fallback default Table 0x17.");
    return false;
}

EcuSessionInfo getEcuSessionInfo() {
    return ecuSession;
}

TABLE11RESPONSE showDataTable11() {
    return latestTableData;
}

TABLED1RESPONSE showDataTableD1() {
    return latestTableD1;
}

byte bufferECUResponse() {

    byte buff[
        PACKET_BUFFER_SIZE
    ];

    int count = 0;

    while (
        bike.available() > 0 &&
        count < PACKET_BUFFER_SIZE
    ) {

        buff[
            count++
        ] =
            bike.read();
    }

    debug.print(
        "[ECU RAW] "
    );

    printHexBuffer(
        buff,
        count
    );

    return 0;
}

bool pollLiveEcuFast() {
    uint8_t tbl = ecuSession.liveTable ? ecuSession.liveTable : 0x17;
    byte resp[64];
    int respLen = 0;
    bool csOk   = false;

    uint32_t t0 = millis();
    if (!queryHondaTableReadOnly(tbl, resp, sizeof(resp), &respLen, &csOk, 180)) {
        latestTableData.pollFailCount++;
        return false;
    }
    if (!csOk || respLen < 19) {
        latestTableData.pollFailCount++;
        return false;
    }

    if (!decodeHondaLiveFrame(tbl, ecuSession.layout, resp, respLen, latestTableData)) {
        latestTableData.pollFailCount++;
        return false;
    }

    latestTableData.pollOkCount++;
    latestTableData.lastPollMs = (uint16_t)(millis() - t0);
    latestRPM = latestTableData.rpm;
    latestTPS = latestTableData.tpsPercent;
    return true;
}

void pollAuxEcuTablesThrottled() {
    uint32_t now = millis();

    if (!auxO2Disabled && (now - lastO2PollMs >= 500UL)) {
        lastO2PollMs = now;
        byte resp[64];
        int respLen = 0;
        bool csOk   = false;

        if (queryHondaTableReadOnly(auxO2Table, resp, sizeof(resp), &respLen, &csOk, 120) && csOk) {
            if (auxO2Table == 0x20 && respLen >= 8 && resp[0] == 0x02 && resp[2] == 0x71 && resp[3] == 0x20 && resp[4] != 0xFF) {
                latestTableData.hasO2         = true;
                latestTableData.o2SourceTable = 0x20;
                latestTableData.o2Raw         = resp[4];
                latestTableData.o2Volts       = (float)resp[4] / 256.0f;
                latestTableData.afrEst        = estimateNarrowbandAfr(latestTableData.o2Volts);
                latestTableData.stftRaw       = resp[5];
                latestTableData.stftPercent   = ((float)resp[5] - 128.0f) / 128.0f * 100.0f;
                latestTableData.o2HeaterRaw   = resp[6];
                latestTableData.o2HeaterVolts = (float)resp[6] * (5.0f / 255.0f);
                formatHexStr(resp, respLen, latestTableData.rawO2Hex, sizeof(latestTableData.rawO2Hex));
            } else if (auxO2Table == 0xD0 && respLen >= 18 && resp[0] == 0x02 && resp[2] == 0x71 && resp[3] == 0xD0 && resp[16] != 0xFF) {
                latestTableData.hasO2         = true;
                latestTableData.o2SourceTable = 0xD0;
                latestTableData.o2Raw         = resp[16];
                latestTableData.o2Volts       = (float)resp[16] * (1.25f / 255.0f);
                latestTableData.afrEst        = estimateNarrowbandAfr(latestTableData.o2Volts);
                latestTableData.stftRaw       = 0x80;
                latestTableData.stftPercent   = 0.0f;
                latestTableData.o2HeaterRaw   = 0;
                latestTableData.o2HeaterVolts = 0.0f;
                formatHexStr(resp, (respLen > 10 ? 10 : respLen), latestTableData.rawO2Hex, sizeof(latestTableData.rawO2Hex));
            } else if (respLen == 5 || (auxO2Table == 0x20 && respLen >= 5 && resp[4] == 0xFF)) {

                if (auxO2Table == 0x20) {
                    auxO2Table = 0xD0;
                } else {
                    auxO2Disabled = true;
                    latestTableData.hasO2 = false;
                }
            }
        }
        return;
    }

    if (!auxD1Disabled && (now - lastD1PollMs >= 1000UL)) {
        lastD1PollMs = now;
        byte resp[32];
        int respLen = 0;
        bool csOk   = false;

        if (queryHondaTableReadOnly(0xD1, resp, sizeof(resp), &respLen, &csOk, 120) && csOk) {
            if (respLen >= 11 && resp[0] == 0x02 && resp[2] == 0x71 && resp[3] == 0xD1) {
                latestTableD1.switchState = resp[4];
                latestTableD1.engState    = resp[9];
                latestTableD1.frameLen    = (uint8_t)respLen;
                latestTableD1.valid       = true;
                formatHexStr(resp, respLen, latestTableData.rawD1Hex, sizeof(latestTableData.rawD1Hex));
            } else if (respLen == 5) {
                auxD1Disabled = true;
                latestTableD1.valid = false;
            }
        }
    }
}

bool pollLiveTable17Fast() {
    return pollLiveEcuFast();
}

static void formatHexStr(const byte *buf, int len, char *out, size_t outSize) {
    if (!out || outSize == 0) return;
    out[0] = '\0';
    if (!buf || len <= 0) return;
    size_t pos = 0;
    for (int i = 0; i < len && pos + 3 < outSize; i++) {
        int written = snprintf(out + pos, outSize - pos, (i == 0) ? "%02X" : " %02X", buf[i]);
        if (written <= 0) break;
        pos += (size_t)written;
    }
}

const char *getHondaDtcDescription(uint8_t mainCode, uint8_t subCode) {
    switch (mainCode) {
        case 1:
            if (subCode == 1) return "Sensor MAP: tegangan terlalu rendah";
            if (subCode == 2) return "Sensor MAP: tegangan terlalu tinggi";
            return "Gangguan rangkaian sensor MAP";
        case 2:
            return "Kinerja sensor MAP abnormal (cek selang vakum)";
        case 7:
            if (subCode == 1) return "Sensor suhu mesin (EOT/ECT): tegangan rendah";
            if (subCode == 2) return "Sensor suhu mesin (EOT/ECT): tegangan tinggi / putus";
            return "Gangguan sensor suhu mesin (EOT/ECT)";
        case 8:
            if (subCode == 1) return "Sensor TPS (bukaan gas): tegangan terlalu rendah";
            if (subCode == 2) return "Sensor TPS (bukaan gas): tegangan terlalu tinggi";
            return "Gangguan rangkaian sensor TPS";
        case 9:
            if (subCode == 1) return "Sensor IAT (suhu udara masuk): tegangan rendah";
            if (subCode == 2) return "Sensor IAT (suhu udara masuk): tegangan tinggi";
            return "Gangguan sensor IAT";
        case 11:
            return "Sensor kecepatan (VSS): tidak ada sinyal";
        case 12:
            return "Injektor bahan bakar #1: gangguan rangkaian";
        case 18:
            return "Sensor CMP: tidak ada sinyal";
        case 19:
            return "Sensor CKP / Pulser: tidak ada sinyal";
        case 21:
            if (subCode == 1) return "Sensor O2: tegangan rendah / gangguan";
            if (subCode == 2) return "Sensor O2: tegangan tinggi";
            return "Gangguan sensor O2";
        case 23:
            return "Pemanas sensor O2 (Heater): gangguan rangkaian";
        case 29:
            return "Katup IACV (idle air control): gangguan rangkaian";
        case 33:
            return "Memori EEPROM ECM/ECU bermasalah";
        case 52:
            return "Sensor CKP (ACG eSP): gangguan rangkaian / pulser";
        case 54:
            if (subCode == 1) return "Bank Angle Sensor (kemiringan): tegangan rendah";
            if (subCode == 2) return "Bank Angle Sensor (kemiringan): tegangan tinggi";
            return "Gangguan Bank Angle Sensor";
        case 82:
            return "Fast Idle Solenoid Valve bermasalah";
        case 86:
            return "Gangguan komunikasi serial speedometer / DLC";
        case 88:
            return "EVAP purge solenoid valve bermasalah";
        case 91:
            return "Koil pengapian (primer): gangguan rangkaian";
        default:
            return "Kode DTC Honda PGM-FI (cek Service Manual)";
    }
}

static void addDtcUnique(DtcScanResult &res, uint8_t mainCode, uint8_t subCode, bool isCurrent) {
    if (mainCode == 0) return;
    for (uint8_t i = 0; i < res.totalCount; i++) {
        if (res.entries[i].mainCode == mainCode &&
            res.entries[i].subCode == subCode &&
            res.entries[i].isCurrent == isCurrent) {
            return;
        }
    }
    if (res.totalCount >= DTC_MAX_CODES) return;
    res.entries[res.totalCount].mainCode  = mainCode;
    res.entries[res.totalCount].subCode   = subCode;
    res.entries[res.totalCount].isCurrent = isCurrent;
    res.totalCount++;
    if (isCurrent) {
        res.activeCount++;
    } else {
        res.storedCount++;
    }
}

void resetDtcScanState() {
    memset(&dtcState, 0, sizeof(dtcState));
}

DtcScanResult getLastDtcScanResult() {
    return dtcState;
}

bool readHondaDtc(DtcScanResult *outResult) {
    DtcScanResult work = {};
    work.lastScanMs = millis();

    bool anyValidReply = false;
    static const uint8_t services[2] = { 0x74, 0x73 };

    debug.println("------------------------------------------------------------");
    debug.println("[DTC SCAN] Memindai Current DTC (0x74) & Stored DTC (0x73)...");

    for (int sIdx = 0; sIdx < 2; sIdx++) {
        uint8_t svc      = services[sIdx];
        bool    isCurr   = (svc == 0x74);
        const char *tag  = isCurr ? "CURRENT(0x74)" : "STORED(0x73)";

        for (uint8_t page = 1; page <= 0x0B; page++) {
            byte resp[32];
            int  respLen = 0;
            bool csOk    = false;

            bool got = queryHondaServiceWhitelisted(svc, page, resp, sizeof(resp), &respLen, &csOk, 200);
            if (!got || !csOk || respLen < 12 || resp[0] != 0x02 || resp[2] != svc || resp[3] != page) {
                if (page == 1) {
                    debug.printf("  [%s p%u] Tidak ada balasan valid (got=%d, len=%d, cs=%s)\n",
                                 tag, (unsigned)page, got ? 1 : 0, respLen, csOk ? "OK" : "ERR");
                }
                break;
            }

            anyValidReply = true;

            if (page == 1) {
                formatHexStr(resp, respLen,
                             isCurr ? work.rawActiveHex : work.rawStoredHex,
                             sizeof(work.rawActiveHex));
                debug.printf("  [%s p1] RX: %s (CS=OK)\n",
                             tag, isCurr ? work.rawActiveHex : work.rawStoredHex);
            }

            uint8_t pairsOnPage = 0;
            for (int idx = 5; idx <= 9; idx += 2) {
                uint8_t m = resp[idx];
                uint8_t s = resp[idx + 1];
                if (m != 0) {
                    addDtcUnique(work, m, s, isCurr);
                    pairsOnPage++;
                }
            }

            delay(35);

            if (pairsOnPage < 3) {
                break;
            }
        }
    }

    work.scanSuccess = anyValidReply;
    work.hasScanned  = anyValidReply;

    if (anyValidReply) {
        dtcState = work;
        debug.printf("[DTC SCAN] SELESAI: Active=%u | Stored=%u\n",
                     (unsigned)work.activeCount, (unsigned)work.storedCount);
        if (work.totalCount == 0) {
            debug.println("  >>> ECU BERSIH (0 Error Terdeteksi)");
        } else {
            for (uint8_t i = 0; i < work.totalCount; i++) {
                const DtcEntry &e = work.entries[i];
                debug.printf("  >>> [%s] %02u-%02u : %s\n",
                             e.isCurrent ? "AKTIF " : "STORED",
                             (unsigned)e.mainCode, (unsigned)e.subCode,
                             getHondaDtcDescription(e.mainCode, e.subCode));
            }
        }
    } else {

        dtcState.scanSuccess = false;
        debug.println("[DTC SCAN] GAGAL: ECU tidak merespons kueri 0x74/0x73.");
    }
    debug.println("------------------------------------------------------------");

    if (outResult) {
        *outResult = dtcState;
    }
    return anyValidReply;
}

DtcClearResult clearHondaDtc(bool ecuIsConnected) {
    DtcClearResult res = {};
    res.remainingActive = dtcState.activeCount;
    res.remainingStored = dtcState.storedCount;
    res.ackHex[0]       = '\0';

    if (!ecuIsConnected) {
        res.status = DTC_CLEAR_ERR_ECU_OFFLINE;
        strlcpy(res.message, "DITOLAK: ECU belum terkoneksi.", sizeof(res.message));
        debug.println("[DTC CLEAR] DITOLAK (ERR_ECU_OFFLINE)");
        return res;
    }

    if (!dtcState.hasScanned) {
        res.status = DTC_CLEAR_ERR_SCAN_FIRST;
        strlcpy(res.message, "DITOLAK: Wajib Scan Error (DTC) terlebih dahulu sebelum Reset.", sizeof(res.message));
        debug.println("[DTC CLEAR] DITOLAK (ERR_SCAN_FIRST)");
        return res;
    }

    if (latestRPM > 0) {
        res.status = DTC_CLEAR_ERR_ENGINE_RUNNING;
        strlcpy(res.message, "DITOLAK: Mesin sedang hidup (RPM > 0). Matikan mesin lalu kunci kontak ON.", sizeof(res.message));
        debug.printf("[DTC CLEAR] DITOLAK (ERR_ENGINE_RUNNING, RPM=%u)\n", (unsigned)latestRPM);
        return res;
    }
    pollLiveEcuFast();
    if (latestRPM > 0) {
        res.status = DTC_CLEAR_ERR_ENGINE_RUNNING;
        strlcpy(res.message, "DITOLAK: Mesin terdeteksi hidup saat verifikasi live (RPM > 0).", sizeof(res.message));
        debug.printf("[DTC CLEAR] DITOLAK (ERR_ENGINE_RUNNING live, RPM=%u)\n", (unsigned)latestRPM);
        return res;
    }

    delay(40);

    debug.println("------------------------------------------------------------");
    debug.println("[DTC CLEAR] Mengirim perintah Clear DTC: 72 05 60 03 26");

    bool ackAccepted = false;
    for (int attempt = 1; attempt <= 2; attempt++) {
        byte resp[32];
        int  respLen = 0;
        bool csOk    = false;

        bool got = queryHondaServiceWhitelisted(0x60, 0x03, resp, sizeof(resp), &respLen, &csOk, 260);
        if (!got || respLen <= 0) {
            debug.printf("[DTC CLEAR] Attempt %d: Tidak ada balasan dari ECU.\n", attempt);
            delay(120);
            continue;
        }

        formatHexStr(resp, respLen, res.ackHex, sizeof(res.ackHex));
        debug.printf("[DTC CLEAR] Attempt %d RX: %s (Len=%d, CS=%s)\n",
                     attempt, res.ackHex, respLen, csOk ? "OK" : "ERR");

        if (csOk && respLen >= 5 && resp[0] == 0x02 && resp[2] == 0x60 &&
            (resp[3] == 0x00 || resp[3] == 0x01))
        {
            ackAccepted = true;
        }
        break;
    }

    if (!ackAccepted) {
        res.status = DTC_CLEAR_ERR_NO_ACK;
        snprintf(res.message, sizeof(res.message),
                 "Clear DTC gagal: ECU tidak mengirim ACK valid (%s).",
                 res.ackHex[0] ? res.ackHex : "timeout");
        debug.println("[DTC CLEAR] GAGAL: Tidak menerima ACK 02 05 60 00/01.");
        debug.println("------------------------------------------------------------");
        return res;
    }

    delay(200);
    DtcScanResult verify = {};
    bool rescanOk = readHondaDtc(&verify);

    res.remainingActive = verify.activeCount;
    res.remainingStored = verify.storedCount;

    if (rescanOk && verify.activeCount == 0 && verify.storedCount == 0) {
        res.status = DTC_CLEAR_OK;
        strlcpy(res.message, "Reset Error BERHASIL — ECU bersih (0 error tersisa).", sizeof(res.message));
        debug.println("[DTC CLEAR] SUKSES: Verifikasi re-scan menunjukkan 0 error.");
    } else {
        res.status = DTC_CLEAR_ERR_STILL_PRESENT;
        snprintf(res.message, sizeof(res.message),
                 "ACK diterima, namun masih tersisa %u error aktif & %u riwayat (cek fisik sensor).",
                 (unsigned)verify.activeCount, (unsigned)verify.storedCount);
        debug.printf("[DTC CLEAR] PERINGATAN: Masih tersisa Active=%u, Stored=%u.\n",
                     (unsigned)verify.activeCount, (unsigned)verify.storedCount);
    }
    debug.println("------------------------------------------------------------");
    return res;
}
