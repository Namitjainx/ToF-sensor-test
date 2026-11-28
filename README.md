# Parvai Wireless ToF + IMU Sensor Module (ESP32-S3 + TMF8829 + BMI323)

A hand-soldered wireless telemetry prototype integrating an **ESP32-S3**, an **ams OSRAM TMF8829** multi-zone Time-of-Flight (ToF) sensor (`8x8` mode), and a **Bosch BMI323** 6-axis IMU over a shared `100 kHz` I2C bus, streaming time-stamped binary UDP packets over Wi-Fi.

---

## 1. System Architecture & Hardware Overview

The module reads multi-zone optical distance frames from the TMF8829 and 6-axis inertial data (accelerometer + gyroscope) from the BMI323, packages both into a packed `36-byte` binary struct, and transmits them over Wi-Fi UDP at `20 Hz` (plus interactive serial diagnostics for bring-up and validation).

### Bill of Materials (BOM)

| Component | Part / Module | Interface | I2C Address | Notes |
| :--- | :--- | :--- | :---: | :--- |
| **MCU** | ESP32-S3 Development Board | USB-UART (`115200` baud), Wi-Fi (`2.4 GHz`), I2C Master | — | Dual-core Xtensa LX7 |
| **ToF Sensor** | TMF8829 Breakout | I2C (`100 kHz`) | `0x41` | `CSN` tied to `3.3V` to force I2C mode; `8x8` zone mode |
| **6-Axis IMU** | BMI323 Breakout | I2C (`100 kHz`) | `0x68` | `SDO` tied to `GND` to select `0x68` (`chip_id = 0x1143`) |
| **Prototyping Base** | Perfboard + Hookup Wire | Point-to-point soldered interconnects | — | Keep `3.3V`, `GND`, `SDA`, `SCL` leads short and mechanically strain-relieved |
| **Power Supply** | `5V` USB (regulated to `3.3V` on-board) | USB cable | — | Li-Po / 5V boost battery stage pending replacement module |

---

## 2. Wiring & Pinout Connections

> **Note:** Verify your local schematic and hardware photos in `docs/` (`docs/schematic.*` and `docs/hardware_*.jpg`) alongside the pin mapping below before powering the board.

### Shared I2C Bus & Power Distribution

| ESP32-S3 Pin | TMF8829 Pin | BMI323 Pin | Function / Tie-Off |
| :--- | :--- | :--- | :--- |
| `3V3` | `3V3` / `VCC`, `CSN` | `3V3` / `VDD` | `3.3V` logic & sensor power; `CSN` high forces TMF8829 I2C mode |
| `GND` | `GND` (all ground pins) | `GND`, `SDO` | Common ground; `SDO` low selects BMI323 I2C address `0x68` |
| `GPIO 8` | `SDA` | `SDA` | Shared I2C Data (`100 kHz`, external/breakout pull-ups to `3.3V`) |
| `GPIO 9` | `SCL` | `SCL` | Shared I2C Clock (`100 kHz`, external/breakout pull-ups to `3.3V`) |

### Hardware Assembly & Bring-Up Checklist
1. **Force Bus Modes via Hardware Strapping:** Tie TMF8829 `CSN` directly to `3.3V` (disabling SPI) and tie BMI323 `SDO` directly to `GND` (locking address `0x68`).
2. **Ground Continuity:** Connect **all** `GND` pins on both breakouts to a solid common ground return on the perfboard to prevent intermittent I2C bus flaps during TMF8829 firmware upload.
3. **Bus Verification:** Confirm `SDA` and `SCL` both idle high (`1`) at `3.3V` before initializing sensors, and verify I2C scan detects `0x41` (TMF8829) and `0x68` (BMI323).

---

## 3. Firmware Setup & Build Instructions

### Prerequisites & Libraries
- **Arduino IDE** (or PlatformIO) with **ESP32 Arduino Core** installed (select your ESP32-S3 board variant, USB CDC On Boot enabled if using native USB serial).
- **Required Sensor Libraries:**
  - `Protocentral_TMF8829` (TMF8829 firmware download, `8x8` configuration, and frame readout)
  - Bosch `BMI323` Arduino/C sensor library (configured for I2C `0x68`, `100 Hz` ODR normal mode)
  - Standard ESP32 `Wire.h` and `WiFi.h` / `WiFiUdp.h`

### Configuration (`secrets.h`)
Create a `secrets.h` file in the firmware sketch directory (excluded from version control) with your network and host receiver parameters:

```cpp
#pragma once

const char* WIFI_SSID     = "YOUR_WIFI_OR_HOTSPOT_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// IPv4 address of the laptop/host running the UDP receiver on the same subnet
const char* UDP_HOST      = "192.168.1.100";
const uint16_t UDP_PORT   = 5005;
