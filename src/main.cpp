#include <Arduino.h>

#include "utils.h"
#include "graphics.h"
#include "ui_welcome.h"
#include "ui_dashboard.h"
#include "ecu.h"
#include "gps.h"
#include "logger.h"
#include "ble_bridge.h"

#define DEBUG true
#define BIKE true

#define ESP32_LOW_EMI_CPU_MHZ 80
#define ENABLE_BLE_RADIO      true

#define BLE_START_DELAY_MS    90000UL

static bool     bleStarted   = false;
static uint32_t bleBootRefMs = 0;

int ecuConnected = 0;

TABLE11RESPONSE table11;
TABLED1RESPONSE tableD1;

GPSRESPONSE gpsValues;

static void executeBleCmdOnCore1(BleCommand cmd) {
    if (xPortGetCoreID() != 1) {
        bleNotifyDiagMessage("ERR|CORE|Akses K-Line hanya diizinkan dari Core 1");
        return;
    }

    if (cmd == BLE_CMD_SCAN_DTC) {
        if (!ecuConnected) {
            DtcScanResult cached = getLastDtcScanResult();
            cached.scanSuccess = false;
            bleNotifyDtcResult(cached, false, "ECU belum terkoneksi (nyalakan kontak ON)");
            return;
        }
        DtcScanResult scanRes = {};
        bool ok = readHondaDtc(&scanRes);
        bleNotifyDtcResult(scanRes, ok, ok ? "Scan Error selesai" : "ECU tidak merespons kueri 0x74/0x73");
    } else if (cmd == BLE_CMD_CLEAR_DTC) {

        DtcClearResult clrRes = clearHondaDtc(ecuConnected != 0);
        if (ecuConnected && pollLiveEcuFast()) {
            table11 = showDataTable11();
        }
        bleNotifyClearResult(clrRes);

        DtcScanResult after = getLastDtcScanResult();
        if (after.hasScanned) {
            delay(25);
            bleNotifyDtcResult(after, after.scanSuccess, clrRes.message);
        }
    } else if (cmd == BLE_CMD_RESCAN_ECU) {
        if (!ecuConnected) {
            bleNotifyDiagMessage("RESCAN|0|OFFLINE|--|0x00|ECU belum terkoneksi");
            return;
        }
        runHondaTableScanner();
        bool ok = autoDetectHondaECU();
        if (pollLiveEcuFast()) {
            table11 = showDataTable11();
        }
        EcuSessionInfo sess = getEcuSessionInfo();
        char ecmHex[12] = "--";
        if (sess.hasEcmId) {
            snprintf(ecmHex, sizeof(ecmHex), "%02X%02X%02X%02X%02X",
                     sess.ecmId[0], sess.ecmId[1], sess.ecmId[2], sess.ecmId[3], sess.ecmId[4]);
        }
        char msg[128];
        snprintf(msg, sizeof(msg), "RESCAN|%u|%s|%s|0x%02X|%s",
                 (unsigned)(ok ? 1 : 0),
                 sess.profileLabel[0] ? sess.profileLabel : "ECU",
                 ecmHex,
                 (unsigned)sess.liveTable,
                 ok ? "Auto-Detect profil selesai" : "Fallback Table 0x17");
        bleNotifyDiagMessage(msg);
    } else if (cmd == BLE_CMD_CLEAR_BUFFER) {

        clearLogRingBuffer();
        bleNotifyDiagMessage("BUF|OK|Cleared");
    } else if (cmd == BLE_CMD_GET_STATUS) {
        EcuSessionInfo sess = getEcuSessionInfo();
        DtcScanResult  dtc  = getLastDtcScanResult();
        char ecmHex[12] = "--";
        if (ecuConnected && sess.hasEcmId) {
            snprintf(ecmHex, sizeof(ecmHex), "%02X%02X%02X%02X%02X",
                     sess.ecmId[0], sess.ecmId[1], sess.ecmId[2], sess.ecmId[3], sess.ecmId[4]);
        }
        char msg[128];
        snprintf(msg, sizeof(msg), "STAT|%u|%s|%s|%u|%lu|%u|%u",
                 (unsigned)(ecuConnected ? 1 : 0),
                 (ecuConnected && sess.profileLabel[0]) ? sess.profileLabel : "OFFLINE",
                 ecmHex,
                 (unsigned)(isLoggerReady() ? 1 : 0),
                 (unsigned long)getLatestLogSeq(),
                 (unsigned)(dtc.hasScanned ? 1 : 0),
                 (unsigned)dtc.totalCount);
        bleNotifyDiagMessage(msg);
    }
}

void setup() {

    setCpuFrequencyMhz(ESP32_LOW_EMI_CPU_MHZ);

    Serial.begin(115200);

    delay(300);

    Serial.println();
    Serial.println("================================");
    Serial.println(" SPEED32 MOTORCYCLE EDGE DAQ");
    Serial.printf(" LOW-EMI %uMHz + BLE + K-LINE + GPS\n", (unsigned)getCpuFrequencyMhz());
    Serial.println("================================");

    Serial.println();
    Serial.println("Starting Telemetry Datalogger (SD Optional + 13-Col Ring Buffer)...");
    bool sdOk = setupLogger();
    Serial.println(sdOk ? "Logger OK (MicroSD + RAM Ring Buffer 10 Hz)" : "Logger OK (No-SD Mode: BLE Android Recorder 10 Hz)");

    Serial.println();
    Serial.println("Starting display...");
    setupDisplay();
    showWelcomeScreen(tft);
    initDashboardUI(tft);
    Serial.println("Display OK");

    Serial.println();
    Serial.println("Starting GPS U-blox NEO-M8N...");
    initGpsM8N();
    Serial.println("GPS OK");

    Serial.println();
    Serial.println("--------------------------------");
    Serial.println("Starting ECU handshake...");
    Serial.println("--------------------------------");

    ecuConnected = setupECU(true);

    Serial.println();
    Serial.print("ECU Status: ");

    if (ecuConnected) {
        Serial.println("CONNECTED");

        runHondaTableScanner();

        autoDetectHondaECU();
    } else {
        Serial.println("DISCONNECTED");
    }

    Serial.println();
#if ENABLE_BLE_RADIO
    registerBleCommandDispatcher(executeBleCmdOnCore1);
    bleBootRefMs = millis();
    bleStarted   = false;
    Serial.printf("BLE Bridge DITUNDA %lu detik (radio 2.4 GHz 100%% OFF agar GPS cold-start tenang; otomatis ON lebih cepat bila GPS FIX, atau ketik 'b').\n",
                  (unsigned long)(BLE_START_DELAY_MS / 1000UL));
#else
    Serial.println("BLE Bridge DISABLED (ENABLE_BLE_RADIO=false, 0% RF 2.4 GHz mode)");
#endif

    Serial.println();
    Serial.println("================================");
    Serial.println(" SYSTEM READY - 10 HZ BLE + DAQ");
    Serial.println("================================");
    Serial.println();

    if (ecuConnected) {
        EcuSessionInfo sess = getEcuSessionInfo();
        Serial.printf("[ECU] UNIVERSAL LIVE PARSER ACTIVE (Profil=%s | Table=0x%02X | Ketik 's'=Full Scan, 'd'=Scan DTC, 'v'=Wheel-Spin VSS Diff)\n",
                      sess.profileLabel[0] ? sess.profileLabel : "ECU",
                      (unsigned)sess.liveTable);
    } else {
        Serial.println("[ECU] No ECU connection - DAQ running in GPS/BLE standby mode (Ketik 's'/'d'/'v' setelah ECU konek)");
    }
}

void loop() {

    while (Serial.available() > 0) {
        char cmd = (char)Serial.read();
        if (cmd == 's' || cmd == 'S') {
            if (ecuConnected) {
                runHondaTableScanner();
                autoDetectHondaECU();
            } else {
                Serial.println("[K-LINE SCANNER] ECU belum terhubung (ecuConnected=0).");
            }
        } else if (cmd == 'd' || cmd == 'D') {
            if (ecuConnected) {
                readHondaDtc(nullptr);
            } else {
                Serial.println("[DTC SCAN] ECU belum terhubung (ecuConnected=0).");
            }
        } else if (cmd == 'v' || cmd == 'V') {
            if (ecuConnected) {
                runWheelSpinByteDiffScanner(5000);
            } else {
                Serial.println("[VSS DIFF] ECU belum terhubung (ecuConnected=0).");
            }
        } else if (cmd == 'g' || cmd == 'G') {
            factoryResetGpsToRomDefaults();
        } else if (cmd == 'b' || cmd == 'B') {
#if ENABLE_BLE_RADIO
            if (!bleStarted) {
                bleStarted = true;
                Serial.println("[BLE] Diaktifkan manual via 'b' sebelum delay selesai.");
                setupBleBridge();
            } else {
                toggleBleAdvertising();
            }
#endif
        }
    }

#if ENABLE_BLE_RADIO
    if (!bleStarted) {
        bool gpsLockedNow = (gpsValues.gpsLock == 1);
        bool delayElapsed = (millis() - bleBootRefMs >= BLE_START_DELAY_MS);
        if (gpsLockedNow || delayElapsed) {
            bleStarted = true;
            Serial.println(gpsLockedNow
                ? "[BLE] GPS sudah 3D FIX! Mengaktifkan BLE SPEED32-ECU (-6 dBm)..."
                : "[BLE] Delay cold-start GPS selesai -> mengaktifkan BLE SPEED32-ECU (-6 dBm)...");
            setupBleBridge();
        }
    }
#endif

    bleProcessPendingCommands();

    gpsValues = readGPS();

    if (BIKE) {
        if (ecuConnected) {
            if (pollLiveEcuFast()) {
                table11 = showDataTable11();
            }
            pollAuxEcuTablesThrottled();
            table11 = showDataTable11();
            tableD1 = showDataTableD1();
        } else {
            memset(&table11, 0, sizeof(table11));
            tableD1.engState    = 0;
            tableD1.switchState = 0;
            tableD1.valid       = false;
        }
    } else {
        memset(&table11, 0, sizeof(table11));
        tableD1.engState    = 0;
        tableD1.switchState = 0;
        tableD1.valid       = false;
    }

    static uint32_t lastLogTime = 0;
    uint32_t now = millis();

    if (now - lastLogTime >= 100) {
        lastLogTime = now;

        char csv13Line[176];
        uint32_t seq = logTelemetryCSV(
            now,
            table11.rpm,
            table11.tpsPercent,
            table11.mapPressure,
            table11.iatTemp,
            table11.battVolts,
            gpsValues,
            (ecuConnected && table11.hasEcuVss) ? table11.speedKPH : 0.0f,
            (ecuConnected && table11.hasEcuTemp) ? table11.ectTemp : NAN,
            csv13Line,
            sizeof(csv13Line)
        );

        EcuSessionInfo sess = getEcuSessionInfo();
        blePublishTelemetry10Hz(
            seq,
            csv13Line,
            sess,
            table11,
            ecuConnected != 0,
            isLoggerReady()
        );
    }

    static uint32_t lastDiagTime = 0;
    static uint32_t diagTick = 0;
    if (now - lastDiagTime >= 1000) {
        lastDiagTime = now;
        diagTick++;

        const char* gpsLinkStatus = "TIDAK KEBACA (0 byte)";
        if (gpsValues.gpsDetected && gpsValues.gpsLock) {
            gpsLinkStatus = "KEBACA & FIX OK";
        } else if (gpsValues.gpsDetected) {
            gpsLinkStatus = "KEBACA (No Fix - indoor normal)";
        } else if (gpsValues.rxActive) {
            gpsLinkStatus = "BYTE MASUK TAPI GARBAGE (cek GND/baud)";
        }

        char bleStatBuf[20];
        if (!ENABLE_BLE_RADIO) {
            strlcpy(bleStatBuf, "DISABLED", sizeof(bleStatBuf));
        } else if (!bleStarted) {
            uint32_t elapsed = millis() - bleBootRefMs;
            uint32_t remSec = (elapsed < BLE_START_DELAY_MS) ? ((BLE_START_DELAY_MS - elapsed + 999UL) / 1000UL) : 0UL;
            snprintf(bleStatBuf, sizeof(bleStatBuf), "DELAY(%lus)", (unsigned long)remSec);
        } else if (isBleClientConnected()) {
            strlcpy(bleStatBuf, "CONNECTED", sizeof(bleStatBuf));
        } else {
            strlcpy(bleStatBuf, isBleRadioEnabled() ? "ADV" : "PAUSED", sizeof(bleStatBuf));
        }

        Serial.printf("[GPS CHECK] Status: %s | Baud: %lu | RX: %lu B | NMEA OK: %lu | GSV: %lu | CS Err: %lu | Rate: %.1f Hz | FixSats: %lu | InView: %u | Trk: %u | MaxSNR: %u dB | Spd: %.1f km/h | BLE: %s\n",
                      gpsLinkStatus,
                      (unsigned long)gpsValues.activeBaud,
                      (unsigned long)gpsValues.rxBytes,
                      (unsigned long)gpsValues.sentencesParsed,
                      (unsigned long)gpsValues.gsvSentences,
                      (unsigned long)gpsValues.failedChecksums,
                      gpsValues.updateRateHz,
                      (unsigned long)gpsValues.satellites,
                      (unsigned)gpsValues.satsInView,
                      (unsigned)gpsValues.satsWithSnr,
                      (unsigned)gpsValues.maxSnrDb,
                      gpsValues.speedKPH,
                      bleStatBuf);

        if (gpsValues.hwMonValid) {
            const char *aTxt = (gpsValues.antStatus == 2) ? "OK" :
                               (gpsValues.antStatus == 3) ? "SHORT" :
                               (gpsValues.antStatus == 4) ? "OPEN" :
                               (gpsValues.antStatus == 0) ? "INIT" : "UNK";
            const char *jTxt = (gpsValues.jamState == 1) ? "OK" :
                               (gpsValues.jamState == 2) ? "WARN" :
                               (gpsValues.jamState == 3) ? "CRIT" : "UNK";
            Serial.printf("[GPS HWMON] Ant:%s(Pwr=%u) | Jam:%s(Ind=%u/255) | Noise:%u | AGC:%u | Chip:%s\n",
                          aTxt, (unsigned)gpsValues.antPower, jTxt, (unsigned)gpsValues.jamInd,
                          (unsigned)gpsValues.noisePerMS, (unsigned)gpsValues.agcCnt,
                          gpsValues.chipVersion[0] ? gpsValues.chipVersion : "--");
        }

        if (ecuConnected) {
            EcuSessionInfo sess = getEcuSessionInfo();
            Serial.printf("[ECU LIVE]  Prof:%s T0x%02X | RPM:%u | TPS:%.1f%%(%.2fV) | BATT:%.1fV | %s:%s(%.1fC) | IAT:%s(%.1fC) | MAP:%s(%.0fkPa) | VSS:%s(%.0fkm/h) | INJ:%.2fms | IGN:%.1fdeg\n",
                          sess.profileLabel[0] ? sess.profileLabel : "ECU",
                          (unsigned)sess.liveTable,
                          (unsigned)table11.rpm,
                          table11.tpsPercent, table11.tpsVolts,
                          table11.battVolts,
                          sess.tempLabel, table11.hasEcuTemp ? "OK" : "N/A", table11.ectTemp,
                          table11.hasIat ? "OK" : "N/A", table11.iatTemp,
                          table11.hasMap ? "OK" : "N/A", table11.mapPressure,
                          table11.hasEcuVss ? "ON" : "OFF", table11.speedKPH,
                          table11.injectorMs, table11.ignitionDeg);
        }

        if (diagTick % 5 == 0 && gpsValues.lastNmea[0] != '\0') {
            Serial.print("[GPS RAW]   ");
            Serial.println(gpsValues.lastNmea);
        }
    }

    static uint32_t lastUiTime = 0;
    if (now - lastUiTime >= 100) {
        lastUiTime = now;

        EcuSessionInfo sess = getEcuSessionInfo();
        bool useEcuTemp = (ecuConnected != 0) && table11.hasEcuTemp;

        DashboardTelemetry uiData = {};
        uiData.speedKmh     = (int)(gpsValues.speedKPH + 0.5f);
        uiData.ecuVssKmh    = (int)(table11.speedKPH + 0.5f);
        uiData.hasEcuVss    = (ecuConnected != 0) && table11.hasEcuVss;
        uiData.ntcTempC     = useEcuTemp ? table11.ectTemp : NAN;
        uiData.hasTemp      = useEcuTemp;
        bool isAirCooledEot = useEcuTemp && (sess.profile == PROFILE_BEAT_K25G || sess.profile == PROFILE_BEAT_K0J);
        uiData.tempWarnC    = isAirCooledEot ? 125.0f : 100.0f;
        uiData.battVolts    = table11.battVolts;
        uiData.tpsPercent   = table11.tpsPercent;
        uiData.iatTempC     = table11.iatTemp;
        uiData.hasIat       = (ecuConnected != 0) && table11.hasIat;
        uiData.rpm          = table11.rpm;
        uiData.gpsSats      = gpsValues.satellites;
        uiData.gpsLock      = (gpsValues.gpsLock == 1);
        uiData.gpsDetected  = gpsValues.gpsDetected;
        uiData.gpsRxActive  = gpsValues.rxActive;
        uiData.gpsRxBytes   = gpsValues.rxBytes;
        uiData.gpsBaud      = gpsValues.activeBaud;
        uiData.gpsCsErr     = gpsValues.failedChecksums;
        uiData.gpsInView    = gpsValues.satsInView;
        uiData.gpsTracked   = gpsValues.satsWithSnr;
        uiData.gpsMaxSnr    = gpsValues.maxSnrDb;
        uiData.gpsGsvCount  = gpsValues.gsvSentences;
        uiData.gpsRateHz    = gpsValues.updateRateHz;
        uiData.gpsIdle14    = gpsValues.idlePin14;
        uiData.gpsIdle12    = gpsValues.idlePin12;
        uiData.gpsHwValid   = gpsValues.hwMonValid;
        uiData.gpsAntStatus = gpsValues.antStatus;
        uiData.gpsJamState  = gpsValues.jamState;
        uiData.gpsJamInd    = gpsValues.jamInd;
        uiData.gpsNoise     = gpsValues.noisePerMS;
        uiData.gpsAgc       = gpsValues.agcCnt;
        uiData.sdRecording  = isLoggerReady() || isBleClientConnected();
        uiData.ecuConnected = (ecuConnected != 0);

        if (ecuConnected && sess.profileLabel[0] != '\0') {
            strlcpy(uiData.profileTag, sess.profileLabel, sizeof(uiData.profileTag));
        } else {
            uiData.profileTag[0] = '\0';
        }
        strlcpy(uiData.tempLabel, useEcuTemp ? sess.tempLabel : "--", sizeof(uiData.tempLabel));

        updateDashboardUI(tft, uiData);
    }

    delay(2);
}
