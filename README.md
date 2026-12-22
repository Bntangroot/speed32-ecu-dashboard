# SPEED32 — Smart Motorcycle Dashboard, Performance Recorder & ECU Diagnostic Logger

ESP32-based digital instrument cluster, real-time ECU diagnostic logger, and telemetry system built for Honda PGM-FI motorcycles (Honda Vario LED Old).

## Overview

SPEED32 connects directly to the motorcycle's Honda PGM-FI K-Line diagnostic port (DLC) via an L9637D transceiver, combining live ECU telemetry with U-blox NEO-M8N GPS speed data, smooth anti-pixelated ILI9341 TFT rendering, microSD blackbox CSV logging, and a low-noise NimBLE GATT bridge for the Android companion app ([speed32-android](https://github.com/Bntangroot/speed32-android)).

In addition to acting as a daily digital dashboard, SPEED32 records ride performance and cross-correlates ECU sensor channels (RPM, speed, TPS, engine temperature, battery voltage, and acceleration) to help isolate intermittent riding faults (such as hesitation or misfire) that rarely reproduce during stationary workshop checks.

## Key Features

- **Real-Time Honda K-Line ECU Telemetry:** Reads live RPM, Throttle Position Sensor (TPS), engine temperature, battery voltage, MAP/IAT (when supported by ECM profile), injector pulse, ignition advance, and diagnostic trouble codes (DTCs).
- **High-Rate GPS & Performance Telemetry:** 10 Hz U-blox NEO-M8N GPS acquisition fused with ECU metrics for acceleration and speed tracking.
- **Anti-Pixelated TFT Dashboard UI:** Custom smooth fonts, animated welcome screen, real-time warning state indicators, and support for an external physical LED RPM indicator.
- **10 Hz Blackbox Data Logging:** Logs 13-column synchronized CSV telemetry directly to microSD (`FAT32`) for post-ride diagnostics and fault correlation.
- **Low-Noise BLE GATT Bridge:** Streams live telemetry at 10 Hz and handles remote diagnostic commands (`SCAN_DTC`, `CLEAR_DTC`, `RESCAN_ECU`, `GET_STATUS`) over NimBLE at reduced TX power to avoid RF interference with the GPS receiver.

## UI & Hardware Documentation

| Welcome Screen | Normal Mode | Warning Mode |
| :---: | :---: | :---: |
| ![Welcome Screen](img/welcome_screen.png) | ![Normal Dashboard](img/dashboard_normal.png) | ![Warning Dashboard](img/dashboard_warning.png) |

### Wiring Diagram & GPIO Allocation

![Wiring Diagram](img/wiring_diagram.png)

![GPIO Pinout Table](img/gpio_pinout_table.jpeg)

## Tech Stack & Hardware

- **MCU:** ESP32 DevKit (WROOM-32, dual-core)
- **Firmware:** C/C++, PlatformIO, Arduino Framework
- **Display:** ILI9341 2.8" / 3.2" SPI TFT (`Adafruit GFX`, `Adafruit ILI9341`)
- **ECU Interface:** L9637D ISO 9141 K-Line Transceiver (UART2 @ 10400 bps)
- **GPS:** U-blox NEO-M8N (UART1, `TinyGPSPlus`)
- **Wireless:** `NimBLE-Arduino` (BLE GATT, 10 Hz notifications)
- **Storage:** microSD SPI (shared VSPI bus with dedicated CS pin)

## Project Structure

```text
.
├── platformio.ini          # PlatformIO build configuration and dependencies
├── src/
│   ├── main.cpp            # Main scheduler, low-EMI init, and subsystem orchestration
│   ├── ecu.cpp / ecu.h     # Honda K-Line ECU protocol, profile detection, and DTC handling
│   ├── gps.cpp / gps.h     # U-blox NEO-M8N GPS parser and UBX 10 Hz setup
│   ├── ui_dashboard.*      # Real-time dashboard rendering and warning states
│   ├── ui_welcome.*        # Animated startup sequence
│   ├── ui_smooth_*         # Custom anti-aliased fonts and graphics primitives
│   ├── logger.*            # 10 Hz CSV microSD data logger
│   └── ble_bridge.*        # NimBLE GATT server for Android companion app
├── data/                   # LittleFS static web assets
└── img/                    # UI previews, wiring diagram, and GPIO pinout table
```

## Build & Flash

1. Install [PlatformIO](https://platformio.org/).
2. Connect the ESP32 board over USB and verify `upload_port` in `platformio.ini`.
3. Build and upload firmware:

```bash
pio run
pio run --target upload
pio device monitor
```
