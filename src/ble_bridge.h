#ifndef BLE_BRIDGE_H
#define BLE_BRIDGE_H

#include <Arduino.h>
#include "ecu.h"

#define BLE_DEVICE_NAME      "SPEED32-ECU"
#define BLE_SERVICE_UUID     "4f9a0001-8c3b-4e1d-9b2a-7e6f5c4d3a00"
#define BLE_CHAR_TELEM_UUID  "4f9a0002-8c3b-4e1d-9b2a-7e6f5c4d3a00"
#define BLE_CHAR_CMD_UUID    "4f9a0003-8c3b-4e1d-9b2a-7e6f5c4d3a00"
#define BLE_CHAR_DIAG_UUID   "4f9a0004-8c3b-4e1d-9b2a-7e6f5c4d3a00"

#define BLE_TX_POWER_LEVEL   ESP_PWR_LVL_N6

enum BleCommand : uint8_t {
    BLE_CMD_NONE = 0,
    BLE_CMD_SCAN_DTC,
    BLE_CMD_CLEAR_DTC,
    BLE_CMD_RESCAN_ECU,
    BLE_CMD_CLEAR_BUFFER,
    BLE_CMD_GET_STATUS
};

typedef void (*BleCmdDispatcherFn)(BleCommand cmd);

void registerBleCommandDispatcher(BleCmdDispatcherFn fn);

void setupBleBridge();

bool isBleClientConnected();

bool toggleBleAdvertising();
bool isBleRadioEnabled();

void bleProcessPendingCommands();

void blePublishTelemetry10Hz(
    uint32_t seq,
    const char* csv13Line,
    const EcuSessionInfo& sess,
    const TABLE11RESPONSE& ecuData,
    bool ecuConnected,
    bool sdReady
);

void bleNotifyDtcResult(const DtcScanResult& dtc, bool ok, const char* msg);
void bleNotifyClearResult(const DtcClearResult& clr);
void bleNotifyDiagMessage(const char* payload);

#endif
