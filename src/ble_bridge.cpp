#include "ble_bridge.h"

#include <NimBLEDevice.h>
#include <ctype.h>
#include <string.h>

static NimBLEServer*         pBleServer     = nullptr;
static NimBLECharacteristic* pCharTelemetry = nullptr;
static NimBLECharacteristic* pCharCommand   = nullptr;
static NimBLECharacteristic* pCharDiagResp  = nullptr;

static volatile bool bleConnected           = false;
static volatile bool bleTelemSubscribed     = false;
static volatile bool bleDiagSubscribed      = false;
static volatile bool bleRadioActive         = false;

static BleCmdDispatcherFn cmdDispatcher     = nullptr;
static BleCommand         pendingBleCmd     = BLE_CMD_NONE;
static portMUX_TYPE       bleCmdMux         = portMUX_INITIALIZER_UNLOCKED;

static void enqueueBleCommand(BleCommand cmd) {
    if (cmd == BLE_CMD_NONE) return;
    portENTER_CRITICAL(&bleCmdMux);
    pendingBleCmd = cmd;
    portEXIT_CRITICAL(&bleCmdMux);
}

static BleCommand popBleCommand() {
    BleCommand cmd = BLE_CMD_NONE;
    portENTER_CRITICAL(&bleCmdMux);
    cmd = pendingBleCmd;
    pendingBleCmd = BLE_CMD_NONE;
    portEXIT_CRITICAL(&bleCmdMux);
    return cmd;
}

class Speed32ServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer) override {
        (void)pServer;
        bleConnected = true;
        Serial.println("[BLE] Android client TERHUBUNG.");
    }

    void onDisconnect(NimBLEServer* pServer) override {
        (void)pServer;
        bleConnected       = false;
        bleTelemSubscribed = false;
        bleDiagSubscribed  = false;
        if (bleRadioActive) {
            Serial.println("[BLE] Android client terputus — memulai auto-advertising ulang...");
            NimBLEDevice::startAdvertising();
        } else {
            Serial.println("[BLE] Android client terputus (radio BLE sedang dipause).");
        }
    }
};

class TelemSubCallbacks : public NimBLECharacteristicCallbacks {
    void onSubscribe(NimBLECharacteristic* pChar, ble_gap_conn_desc* desc, uint16_t subValue) override {
        (void)pChar;
        (void)desc;
        bleTelemSubscribed = (subValue != 0);
        Serial.printf("[BLE] CHAR_TELEMETRY subscribe=%u\n", (unsigned)subValue);
    }
};

class DiagSubCallbacks : public NimBLECharacteristicCallbacks {
    void onSubscribe(NimBLECharacteristic* pChar, ble_gap_conn_desc* desc, uint16_t subValue) override {
        (void)pChar;
        (void)desc;
        bleDiagSubscribed = (subValue != 0);
        Serial.printf("[BLE] CHAR_DIAG_RESP subscribe=%u\n", (unsigned)subValue);
    }
};

class CommandWriteCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* pChar) override {
        std::string raw = pChar->getValue();
        if (raw.empty()) return;

        char cmdBuf[32];
        size_t outIdx = 0;
        for (size_t i = 0; i < raw.size() && outIdx + 1 < sizeof(cmdBuf); i++) {
            unsigned char ch = (unsigned char)raw[i];
            if (ch == '\r' || ch == '\n' || ch == ' ' || ch == '\t') continue;
            cmdBuf[outIdx++] = (char)toupper(ch);
        }
        cmdBuf[outIdx] = '\0';

        if (strcmp(cmdBuf, "SCAN_DTC") == 0) {
            enqueueBleCommand(BLE_CMD_SCAN_DTC);
        } else if (strcmp(cmdBuf, "CLEAR_DTC") == 0) {
            enqueueBleCommand(BLE_CMD_CLEAR_DTC);
        } else if (strcmp(cmdBuf, "RESCAN_ECU") == 0) {
            enqueueBleCommand(BLE_CMD_RESCAN_ECU);
        } else if (strcmp(cmdBuf, "CLEAR_BUFFER") == 0) {
            enqueueBleCommand(BLE_CMD_CLEAR_BUFFER);
        } else if (strcmp(cmdBuf, "GET_STATUS") == 0) {
            enqueueBleCommand(BLE_CMD_GET_STATUS);
        } else {
            Serial.printf("[BLE] Perintah tidak dikenal diabaikan: '%s'\n", cmdBuf);
        }
    }
};

static Speed32ServerCallbacks serverCallbacks;
static TelemSubCallbacks      telemCallbacks;
static DiagSubCallbacks       diagCallbacks;
static CommandWriteCallbacks  cmdCallbacks;

void registerBleCommandDispatcher(BleCmdDispatcherFn fn) {
    cmdDispatcher = fn;
}

void setupBleBridge() {
    Serial.println();
    Serial.println("================================================");
    Serial.println(" SPEED32 Low-Noise BLE GATT Bridge (NimBLE)");
    Serial.println("================================================");

    NimBLEDevice::init(BLE_DEVICE_NAME);
    NimBLEDevice::setPower(BLE_TX_POWER_LEVEL);
    NimBLEDevice::setMTU(256);

    pBleServer = NimBLEDevice::createServer();
    pBleServer->setCallbacks(&serverCallbacks);

    NimBLEService* pService = pBleServer->createService(BLE_SERVICE_UUID);

    pCharTelemetry = pService->createCharacteristic(
        BLE_CHAR_TELEM_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
    );
    pCharTelemetry->setCallbacks(&telemCallbacks);
    pCharTelemetry->setValue("T|0|0,0,0.0,0.0,0.0,0.00,0.00,0.000000,0.000000,0,0,0.0,NaN|OFFLINE|--|0|0|0|0|--|0.00|0.0|0.00|0");

    pCharCommand = pService->createCharacteristic(
        BLE_CHAR_CMD_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
    );
    pCharCommand->setCallbacks(&cmdCallbacks);

    pCharDiagResp = pService->createCharacteristic(
        BLE_CHAR_DIAG_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
    );
    pCharDiagResp->setCallbacks(&diagCallbacks);
    pCharDiagResp->setValue("STAT|0|OFFLINE|--|0|0|0|0");

    pService->start();

    NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
    pAdv->addServiceUUID(BLE_SERVICE_UUID);
    pAdv->setScanResponse(true);

    pAdv->setMinInterval(320);
    pAdv->setMaxInterval(512);
    pAdv->setMinPreferred(0x06);
    pAdv->setMaxPreferred(0x12);
    pAdv->start();
    bleRadioActive = true;

    Serial.printf(" BLE Name : %s\n", BLE_DEVICE_NAME);
    Serial.println(" TX Power : -6 dBm (ESP_PWR_LVL_N6, Ultra Low-Noise untuk GPS)");
    Serial.println(" MTU Max  : 256 B (1 paket Notify utuh @ 10 Hz)");
    Serial.printf(" Service  : %s\n", BLE_SERVICE_UUID);
    Serial.println(" Wi-Fi    : DISABLED (0% RF Wi-Fi interference)");
    Serial.println("================================================");
}

bool isBleClientConnected() {
    return bleConnected;
}

bool isBleRadioEnabled() {
    return bleRadioActive;
}

bool toggleBleAdvertising() {
    if (!pBleServer) return false;
    if (bleRadioActive) {
        bleRadioActive = false;
        NimBLEDevice::stopAdvertising();
        Serial.println("[BLE] Radio advertising DIMATIKAN (mode tes isolasi RF GPS — ketik 'b' lagi untuk hidupkan).");
    } else {
        bleRadioActive = true;
        NimBLEDevice::startAdvertising();
        Serial.println("[BLE] Radio advertising DIAKTIFKAN kembali (SPEED32-ECU, -6 dBm).");
    }
    return bleRadioActive;
}

void bleProcessPendingCommands() {
    BleCommand cmd = popBleCommand();
    if (cmd != BLE_CMD_NONE && cmdDispatcher != nullptr) {
        cmdDispatcher(cmd);
    }
}

void blePublishTelemetry10Hz(
    uint32_t seq,
    const char* csv13Line,
    const EcuSessionInfo& sess,
    const TABLE11RESPONSE& ecuData,
    bool ecuConnected,
    bool sdReady
) {
    if (!pCharTelemetry || !csv13Line) return;

    char ecmHex[12];
    if (ecuConnected && sess.hasEcmId) {
        snprintf(ecmHex, sizeof(ecmHex), "%02X%02X%02X%02X%02X",
                 sess.ecmId[0], sess.ecmId[1], sess.ecmId[2], sess.ecmId[3], sess.ecmId[4]);
    } else {
        strlcpy(ecmHex, "--", sizeof(ecmHex));
    }

    const char* prof = (ecuConnected && sess.profileLabel[0]) ? sess.profileLabel : "OFFLINE";
    const char* tLbl = (ecuConnected && ecuData.hasEcuTemp && sess.tempLabel[0]) ? sess.tempLabel : "--";

    char payload[240];
    int n = snprintf(
        payload,
        sizeof(payload),
        "T|%lu|%s|%s|%s|%u|%u|%u|%u|%s|%.2f|%.1f|%.2f|%u",
        (unsigned long)seq,
        csv13Line,
        prof,
        ecmHex,
        (unsigned)(ecuConnected && ecuData.hasEcuVss ? 1 : 0),
        (unsigned)(ecuConnected && ecuData.hasIat ? 1 : 0),
        (unsigned)(ecuConnected && ecuData.hasMap ? 1 : 0),
        (unsigned)(ecuConnected ? 1 : 0),
        tLbl,
        ecuConnected ? ecuData.injectorMs : 0.0f,
        ecuConnected ? ecuData.ignitionDeg : 0.0f,
        ecuConnected ? ecuData.tpsVolts : 0.0f,
        (unsigned)(sdReady ? 1 : 0)
    );

    if (n <= 0) return;
    size_t len = ((size_t)n >= sizeof(payload)) ? (sizeof(payload) - 1U) : (size_t)n;

    pCharTelemetry->setValue((const uint8_t*)payload, len);
    if (bleConnected && bleTelemSubscribed) {
        pCharTelemetry->notify();
    }
}

void bleNotifyDiagMessage(const char* payload) {
    if (!pCharDiagResp || !payload) return;
    size_t len = strlen(payload);
    if (len > 240) len = 240;
    pCharDiagResp->setValue((const uint8_t*)payload, len);
    if (bleConnected && bleDiagSubscribed) {
        pCharDiagResp->notify();
    }
}

static void appendSanitizedDtcList(const DtcScanResult& dtc, bool activeOnly, char* out, size_t outSize) {
    size_t pos = 0;
    uint8_t added = 0;
    for (uint8_t i = 0; i < dtc.totalCount; i++) {
        if (dtc.entries[i].isCurrent != activeOnly) continue;
        const char* desc = getHondaDtcDescription(dtc.entries[i].mainCode, dtc.entries[i].subCode);

        char cleanDesc[40];
        size_t dPos = 0;
        for (size_t k = 0; desc[k] != '\0' && dPos + 1 < sizeof(cleanDesc); k++) {
            char c = desc[k];
            if (c == '|' || c == ';' || c == '~') c = ' ';
            cleanDesc[dPos++] = c;
        }
        cleanDesc[dPos] = '\0';

        int w = snprintf(
            out + pos,
            outSize - pos,
            "%s%02u-%02u~%s",
            (added > 0 ? ";" : ""),
            (unsigned)dtc.entries[i].mainCode,
            (unsigned)dtc.entries[i].subCode,
            cleanDesc
        );
        if (w <= 0 || pos + (size_t)w >= outSize) break;
        pos += (size_t)w;
        added++;
    }
    if (added == 0) {
        strlcpy(out, "-", outSize);
    }
}

void bleNotifyDtcResult(const DtcScanResult& dtc, bool ok, const char* msg) {
    char actBuf[110];
    char stoBuf[110];
    appendSanitizedDtcList(dtc, true, actBuf, sizeof(actBuf));
    appendSanitizedDtcList(dtc, false, stoBuf, sizeof(stoBuf));

    char payload[244];
    snprintf(
        payload,
        sizeof(payload),
        "DTC|%u|%u|%u|%u|%s|%s|%s",
        (unsigned)(ok ? 1 : 0),
        (unsigned)(dtc.hasScanned ? 1 : 0),
        (unsigned)dtc.activeCount,
        (unsigned)dtc.storedCount,
        actBuf,
        stoBuf,
        (msg && msg[0]) ? msg : (ok ? "Scan DTC selesai" : "Scan DTC gagal")
    );
    bleNotifyDiagMessage(payload);
}

void bleNotifyClearResult(const DtcClearResult& clr) {
    const char* stCode = "ERR_UNKNOWN";
    switch (clr.status) {
        case DTC_CLEAR_OK:                 stCode = "OK"; break;
        case DTC_CLEAR_ERR_SCAN_FIRST:     stCode = "ERR_SCAN_FIRST"; break;
        case DTC_CLEAR_ERR_ENGINE_RUNNING: stCode = "ERR_ENGINE_RUNNING"; break;
        case DTC_CLEAR_ERR_ECU_OFFLINE:    stCode = "ERR_ECU_OFFLINE"; break;
        case DTC_CLEAR_ERR_NO_ACK:         stCode = "ERR_NO_ACK"; break;
        case DTC_CLEAR_ERR_STILL_PRESENT:  stCode = "ERR_STILL_PRESENT"; break;
    }

    char payload[244];
    snprintf(
        payload,
        sizeof(payload),
        "CLR|%u|%s|%u|%u|%s",
        (unsigned)(clr.status == DTC_CLEAR_OK ? 1 : 0),
        stCode,
        (unsigned)clr.remainingActive,
        (unsigned)clr.remainingStored,
        clr.message
    );
    bleNotifyDiagMessage(payload);
}
