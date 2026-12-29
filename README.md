<div align="center">

# QuadX_FC — ESP32-S3 Custom Flight Controller

**A Bare-Metal Dual-Core FreeRTOS Quadcopter Flight Controller Built from Scratch**

**Language:** 🇺🇸 **English** · [🇻🇳 Tiếng Việt](README.vi.md)

[![MCU](https://img.shields.io/badge/MCU-ESP32--S3--DevKitC--1--N8-0284c7?style=for-the-badge&logo=espressif&logoColor=white)](QuadX_FC/config.h)
[![Loop](https://img.shields.io/badge/Control%20Loop-400%20Hz%20Dual--Core-16a34a?style=for-the-badge)](#2-dual-core-architecture--control-pipeline)
[![Zero Libs](https://img.shields.io/badge/Dependencies-Zero%20External%20Libs-d97706?style=for-the-badge)](#6-building--flashing)
[![Ground Station](https://img.shields.io/badge/Web%20GCS-EN%20%2F%20VI%20%2B%20Live%20GPS%20Map-7c3aed?style=for-the-badge)](#4-bilingual-web-gcs-gps-map--blackbox)

[Hardware Showcase](#-hardware--flight-test-showcase) · [Wiring Diagrams](#-hardware-wiring-diagrams) · [Pinout](#-1-gpio-pinout--hardware-bom) · [Architecture](#-2-dual-core-architecture--control-pipeline) · [Web GCS & Blackbox](#-4-bilingual-web-gcs-gps-map--blackbox) · [Build Guide](#-6-building--flashing)

</div>

---

## Overview

**QuadX_FC** is a complete custom flight controller firmware engineered from scratch for the **ESP32-S3** using only the built-in ESP32 Arduino Core — **no third-party sensor, PID, OLED, or web libraries**. It combines a deterministic **400 Hz Core 1 real-time flight loop** (cascade PID, Biquad filtering, TPA, Quad-X anti-saturation mixer, GPS Position Hold & RTH) with **Core 0 non-blocking I/O** (compass, barometer, GPS parser, standalone OLED 3-button calibration menu, Flash NVS persistence, PSRAM/LittleFS Blackbox logging, external Nav LEDs, USB Serial CLI, and a dual-language `EN / VI` Web Ground Control Station).

<table>
  <tr>
    <td align="center" width="25%"><b>400 Hz Core 1</b><br><sub>2500 µs real-time loop<br>Cascade Angle/Rate PID + TPA</sub></td>
    <td align="center" width="25%"><b>GPS PosHold &amp; RTH</b><br><sub>Position/Velocity 2D loop<br>1024-pt Wi-Fi track sync</sub></td>
    <td align="center" width="25%"><b>Flash NVS + OLED UI</b><br><sub>Gyro / Level / 3D Compass<br>3-button field calibration</sub></td>
    <td align="center" width="25%"><b>QBX3 Blackbox &amp; GCS</b><br><sub>10–400 Hz PSRAM/LittleFS<br>PC USB &amp; Mobile Wi-Fi EN/VI</sub></td>
  </tr>
</table>

---

## 📸 Hardware & Flight Test Showcase

<table align="center">
  <tr>
    <td align="center" width="33.3%">
      <img src="docs/photos/drone_hardware_closeup.jpg" alt="ESP32-S3 Custom FC Stack" width="100%"/><br>
      <sub><b>Custom FC Perfboard Stack</b><br>ESP32-S3, MPU6050, QMC5883P, BMP280 (foam-shielded), NEO-6M mast &amp; OLED 0.96"</sub>
    </td>
    <td align="center" width="33.3%">
      <img src="docs/photos/drone_tx_setup.jpg" alt="F450 QuadX + Microzone 6C TX" width="100%"/><br>
      <sub><b>Complete Airframe &amp; Radio Link</b><br>450mm Quad-X frame + Microzone 6C TX / MC7RE SBUS (UART2 HW-Inverted)</sub>
    </td>
    <td align="center" width="33.3%">
      <img src="docs/photos/drone_flight_hover.jpg" alt="Outdoor Hover Test" width="100%"/><br>
      <sub><b>Outdoor Hover Flight Test</b><br>Live stabilization, GPS Position Hold &amp; Return-to-Home field validation</sub>
    </td>
  </tr>
</table>

---

## 🔌 Hardware Wiring Diagrams

### Component-Level Wiring Diagram (Real Hardware)

![ESP32-S3 QuadX Realistic Component Wiring Diagram](docs/wiring_diagram_realistic.png)

<details open>
<summary><b>View Logical Signal-Bus Schematic (Vector Edition)</b></summary>
<br>

![ESP32-S3 QuadX Logical Block Schematic](docs/wiring_diagram.png)

> Standalone vector SVGs are also available at [`docs/wiring_diagram_realistic.svg`](docs/wiring_diagram_realistic.svg) and [`docs/wiring_diagram.svg`](docs/wiring_diagram.svg).

</details>

---

## 📋 1. GPIO Pinout & Hardware BOM

All pin definitions live in [`QuadX_FC/config.h`](QuadX_FC/config.h):

| Subsystem | Module / Spec | Bus / Protocol | ESP32-S3 GPIO | Critical Electrical Notes |
|---|---|---|---|---|
| **6-Axis IMU** | `MPU6050` (GY-521) | `I2C0` (`Wire @ 400 kHz`, Mutex) | `GPIO1` (`SDA`), `GPIO2` (`SCL`) | `3.3V` · `AD0 -> GND` (`0x68`, fallback `0x69`) |
| **3-Axis Magnetometer** | `QMC5883P` (GY-271) | `I2C0` (Shared Mutex) | `GPIO1` (`SDA`), `GPIO2` (`SCL`) | `3.3V` · Addr `0x2C` · Default orient `8` (Flip Y) |
| **Barometer** | `BMP280` (HW-611) | `I2C0` (Shared Mutex) | `GPIO1` (`SDA`), `GPIO2` (`SCL`) | `3.3V` · `SDO -> GND` (`0x76`), `CSB -> 3V3` · Acoustic foam shield |
| **GPS Receiver** | `u-blox NEO-6M` | `UART1` (`9600 baud`) | `GPIO16` (`RX1`), `GPIO15` (`TX1`) | Cross-wired: `GPS TX -> GPIO16` · `GPS RX <- GPIO15` |
| **RC Receiver** | `MC7RE V2` / `MC7RB` | `UART2 RX` (`SBUS 100k 8E2`) | `GPIO17` | Internal UART2 hardware inversion (`RX_SBUS_INVERT = 1`) |
| **4× Brushless Propulsion** | `30A ESC` + `2212` + `1045` | `PWM 400 Hz`, `14-bit` (`1000–2000 µs`) | `GPIO7` (`FL`), `GPIO12` (`FR`), `GPIO6` (`BL`), `GPIO13` (`BR`) | `FL/BR` **`CW`** · `FR/BL` **`CCW`** · Idle `1050 µs` · **1× BEC 5V -> VIN** |
| **Status OLED Display** | `0.96" 128×64` (`SSD1306`) | Dedicated `Wire1` (`400 kHz`) | `GPIO9` (`SDA`), `GPIO8` (`SCL`) | **`3.3V ONLY`** *(Never power with 5V!)* · Addr `0x3C` |
| **Menu Controls** | `3× 6×6mm Tactile` | `INPUT_PULLUP` (Active LOW) | `GPIO4` (`UP`), `GPIO5` (`DOWN`), `GPIO21` (`OK`) | Common ground (`GND`) |
| **Onboard RGB Status** | `WS2812` | RMT / Onboard | `GPIO48` | Brightness-limited (`45/255`) for ARM, Error & Calib feedback |
| **External Nav LEDs** | Front / Rear / Strobe | Digital GPIO (`Active HIGH`) | `GPIO10` (`Front`), `GPIO11` (`Rear`), `GPIO14` (`Strobe`) | Series resistor `< 15 mA/pin`, common cathode to `GND` |

---

## 🧠 2. Dual-Core Architecture & Control Pipeline

```mermaid
flowchart LR
    subgraph CORE1["Core 1 — Real-Time Flight Loop (400 Hz / 2500 us)"]
        IMU["MPU6050 Raw + Bias/Trim"] --> LPF["Biquad Gyro & D-Term LPF"]
        LPF --> ATT["Attitude & Yaw Estimation"]
        NAV["GPS PosHold / RTH Outer-Inner Loop"] --> PID
        ATT --> PID["Cascade Angle + Rate PID + TPA"]
        SBUS["SBUS CH1-CH6"] --> PID
        PID --> MIX["Quad-X Anti-Saturation Mixer"]
        MIX --> PWM["4x ESC PWM (400 Hz)"]
        PID --> BBRAM["PSRAM / RAM Blackbox Ring"]
    end

    subgraph CORE0["Core 0 — Non-Blocking I/O, UI & Storage"]
        SENS["QMC5883P + BMP280 + NEO-6M GPS"] -->|"FreeRTOS Mutex"| ATT
        SENS -->|"GPS Fix & Heading"| NAV
        OLED["OLED 0.96 + 3-Button Menu"] --> NVS["Flash NVS (quadx_pd)"]
        BBRAM -->|"Save on DISARM"| LFS["LittleFS Flash (/bb_XXXX.bin)"]
        LED["External Nav LEDs + RGB"]
        HTTP["Wi-Fi AP QuadX-FC-S3 (192.168.4.1)"]
        CLI["USB UART0 CLI (115200)"]
    end

    HTTP <-->|"JSON Telemetry /api/t + /api/track"| GCS["PC & Mobile Web Monitors (EN / VI)"]
    CLI <-->|"Web Serial / Python CRC32"| GCS
```

### Key Flight Control Capabilities
- **Cascade PID + Airmode Anti-Saturation:** Outer **Angle PID** (`Roll`, `Pitch`, `Yaw Heading Hold`) drives inner **Rate PID** (`P`, `I`, derivative-on-measurement `D` with Biquad LPF + anti-windup) and **Quad-X Mixer**.
- **Throttle PID Attenuation (TPA):** Linearly attenuates Roll/Pitch `P` & `D` above `tpaBreakUs` (default `1350 µs`, up to `40%` reduction at `2000 µs`) to prevent high-throttle oscillations.
- **Channel Mapping (`CH5` & `CH6`):**
  - **`CH6 > 1700 µs`:** ARM / DISARM with strict safety interlocks (RX active, IMU healthy, throttle ≤ `1050 µs`, tilt `< 25°`, idle cal).
  - **`CH5 < 1250 µs`:** **Angle Mode** (self-leveling, direct FPV throttle).
  - **`CH5 1250–1749 µs`:** **GPS Position Hold** (North/East Position P -> Velocity PID -> Tilt command; stick input overrides cleanly and re-locks on center).
  - **`CH5 >= 1750 µs`:** **Return-to-Home (RTH)** back to locked Home coordinates at configurable `rth_sp` ground speed.

---

## 🧭 3. Standalone OLED Menu & Flash NVS Calibration

Without needing a laptop in the field, press **`OK` (`GPIO21`)** while **Disarmed** to enter the built-in OLED calibration suite (results persist in Flash NVS namespace `quadx_pd`):

| Menu Action | Description |
|---|---|
| `1. Calib Gyro (NVS)` | 400-sample static gyro bias calibration with motion rejection |
| `2. Calib Mat Phang` | 250-sample level-horizon trim calibration |
| `3. Calib La Ban 30s` | 30s multi-axis 3D rotation solver (hard-iron offset & soft-iron scale) |
| `4. Calib Tat Ca (All)` | Automated guided combo: `Gyro -> 30s Compass -> Level -> Save NVS` |
| `5. Chinh Huong La Ban` | Live PCB orientation selector (`0..11`, default `8`) with real-time compass needle |
| `6. Zero Yaw & Baro` | Resets relative yaw heading and barometric altitude origin to `0` |
| `7. Xem NVS & PID/TPA` | Inspects saved offsets and active PID/TPA gains directly on OLED |
| `8. Reset NVS Mac Dinh` | Confirmed factory reset of Flash NVS parameters |

---

## 🌐 4. Bilingual Web GCS, GPS Map & Blackbox

Every web interface ships with a live **English / Tiếng Việt** language switcher (`localStorage` persisted) so you can seamlessly switch languages mid-session without resetting sliders or losing telemetry:

| Tool | Transport | Key Capabilities |
|---|---|---|
| **PC Web Monitor** ([`web_monitor/index.html`](web_monitor/index.html)) | **USB UART** (Web Serial `115200`) & **Wi-Fi HTTP** | 7 tabs: Live HUD & RC Deadband helper, NVS Calib & I2C Scan, PID/TPA/GPS Tuning, Bench Motor Test & 3-Way ESC Calib, Nav LED test, Blackbox Chart & CSV export, UART CLI, and **Live GPS Map & RTH** |
| **Mobile Web Monitor** ([`web_monitor/quadx_mobile.html`](web_monitor/quadx_mobile.html)) | **Wi-Fi AP** (`QuadX-FC-S3` / `12345678`) | Touch-friendly 6-tab dark UI for field tuning, Deadband helper, calibration, motor/ESC setup, Blackbox chart, and **GPS Map** |
| **Embedded AP UI** ([`QuadX_FC/web_ui.h`](QuadX_FC/web_ui.h)) | **ESP32-S3 Flash** (`http://192.168.4.1/`) | Zero-setup web dashboard served directly from the drone AP |
| **USB Log Extractor** ([`get_log_usb.py`](get_log_usb.py) / [`.bat`](get_log_usb.bat)) | **USB UART0** | High-speed binary download with **CRC32 check**, auto-saved as `.csv` inside `flight_logs/` |

### Highlights of GPS Map & `QBX3` Blackbox
- **1024-Point Track Ring Buffer (`/api/track`):** Automatically catches up missed GPS coordinates after temporary Wi-Fi dropouts.
- **Dual Map Engines:** Works completely **offline** (metric radar grid, `2m / 10m / 25m` rings, Home/Hold markers, color-coded paths: Green=Angle, Blue=PosHold, Amber=RTH) and supports **online** Esri Satellite / OSM layers + `.csv` timeline replay.
- **Zero-Drop `QBX3` Flight Logger:** Captures attitude, 6-axis IMU, PID, TPA, QMC5883P, BMP280, GPS, 6× SBUS & 4× ESCs at selectable `10–400 Hz` into RAM/PSRAM while **ARMED**, and flushes cleanly to **LittleFS** on **DISARM**.

---

## ⚠️ 5. Hardware Safety Notes

1. **Remove all 4 propellers** before bench testing motors (`max 1550 µs`, 3s auto-cutoff, DISARMED-only) or calibrating ESC throttle range (`1000–2000 µs`).
2. **Power Rails:** Keep OLED SSD1306 and all `I2C0` sensors strictly on **`3.3V`**. Feed ESP32-S3 `5V/VIN` from **only one ESC's 5V BEC** (or one external 5V BEC) with a common `GND` star point.
3. **Barometer Isolation:** Shield `BMP280` with open-cell acoustic foam (`docs/photos/drone_hardware_closeup.jpg`) to block propwash pressure spikes while allowing barometric equilibration.

---

## 🛠️ 6. Building & Flashing

Compiles out-of-the-box on **ESP32 Arduino Core** with **zero third-party library installs**.

### Option A: PlatformIO (Recommended)
```powershell
pio run
pio run -t upload
```

### Option B: Arduino IDE
1. Open [`QuadX_FC/QuadX_FC.ino`](QuadX_FC/QuadX_FC.ino).
2. In **Tools**:
   - **Board:** `ESP32S3 Dev Module`
   - **USB CDC On Boot:** `Disabled` *(hardware UART0 via CH340/CP2102)*
   - **Upload Speed:** `460800`
3. Click **Verify / Upload**.

---

## 📁 7. Repository Structure

```text
├── QuadX_FC/                 # ESP32-S3 Dual-Core Firmware (C++/Arduino)
│   ├── QuadX_FC.ino          # FreeRTOS task bootstrap (Core 0 & Core 1)
│   ├── config.h              # GPIO pinout, bus rates, safety thresholds
│   ├── fc_control.cpp/h      # 400 Hz IMU, Cascade PID, TPA, PosHold & RTH
│   ├── fc_system.cpp/h       # Wi-Fi AP WebServer, OLED UI, Nav LEDs, Serial CLI
│   ├── fc_storage.cpp/h      # Persistent Flash NVS configuration & calib store
│   ├── blackbox.cpp/h        # QBX3 PSRAM/RAM buffer & LittleFS logger
│   ├── sensor_*.cpp/h        # Bare-metal I2C0/UART1 sensor drivers
│   ├── oled_ssd1306.cpp/h    # Dedicated Wire1 SSD1306 OLED driver
│   └── web_ui.h              # Embedded Web UI HTML/JS (EN/VI)
├── web_monitor/              # Standalone PC & Mobile Web GCS (EN/VI + GPS Map)
├── docs/                     # Wiring diagrams (PNG/SVG), component cutouts & flight photos
├── get_log_usb.py / .bat     # CRC32-verified USB UART Blackbox CSV exporter
├── platformio.ini            # PlatformIO build configuration
├── README.md                 # English Documentation
└── README.vi.md              # Tài liệu Tiếng Việt
```
