# AI-Ready CanSat — Dual Ground Station Communication & Telemetry Relay System

[![Platform](https://img.shields.io/badge/CanSat%20MCU-Raspberry%20Pi%20Pico%20(RP2040)-C51A4A?style=flat-square&logo=raspberrypi&logoColor=white)](https://www.raspberrypi.com/products/raspberry-pi-pico/)
[![Ground MCU](https://img.shields.io/badge/Ground%20MCU-ESP32%20DevKit%20V1-E7352C?style=flat-square&logo=espressif&logoColor=white)](https://www.espressif.com/)
[![RF Link](https://img.shields.io/badge/RF%20Link-LoRa%20433%20MHz%20(SX1278%20%E2%87%84%20SX1268)-008184?style=flat-square)](#rf--protocol-specification)
[![PCB](https://img.shields.io/badge/PCB-KiCad%2010%20(2--Layer)-314CB0?style=flat-square&logo=kicad&logoColor=white)](CIR_DIA_%26_PCB/)
[![GUI](https://img.shields.io/badge/Ground%20GUI-Python%203%20%7C%20Tkinter%20%7C%20Matplotlib-3776AB?style=flat-square&logo=python&logoColor=white)](Ground%20Station%20GUI/ground_station_dashboard.py)

An end-to-end **airborne LoRa communication relay and barometric telemetry system** developed by **Team QuanSat (Quantron)** — Department of Electronics and Communications Engineering, **Madina Higher Institute for Engineering and Technology** (Cairo, Egypt).

---

## Table of Contents

- [Overview](#overview)
- [Hardware Gallery](#hardware-gallery)
- [System Architecture](#system-architecture)
- [Key Features](#key-features)
- [Repository Structure](#repository-structure)
- [Hardware Design & Pin Mappings](#hardware-design--pin-mappings)
- [RF & Protocol Specification](#rf--protocol-specification)
- [Getting Started](#getting-started)
- [Documentation & Engineering Reports](#documentation--engineering-reports)
- [Engineering Notes & Roadmap](#engineering-notes--roadmap)
- [Project Team](#project-team)

---

## Overview

Conventional CanSat payloads transmit sensor telemetry over a single downlink to one ground station. **AI-Ready CanSat** extends this model by turning the airborne payload into a **central wireless communication relay** connecting two independent ground stations (**GS1** and **GS2**) that have **no direct RF link between them**.

1. **Airborne Relay (`CanSat`)**: Uses a **Raspberry Pi Pico (RP2040)**, **two dedicated SX1278 (Ra-01) LoRa modules** (one fixed to uplink RX at `433.3 MHz`, one fixed to downlink TX at `433.9 MHz`), and a **GY-68 BMP180** barometric pressure/temperature sensor mounted on a custom 2-layer PCB (`CanSat_MainBoard_V1.0`).
2. **Dual Ground Stations (`GS1` & `GS2`)**: Two identical hardware/software nodes built around an **ESP32 DevKit V1** and an **SX1268 (Ra-01S)** LoRa transceiver operating in **coordinated half-duplex** (`433.9 MHz` RX by default, switching to `433.3 MHz` only during TX), connected via USB serial to laptops running a **Python/Tkinter Ground Station Dashboard**.
3. **Why "AI-Ready"?**: There is currently no onboard AI inference hardware or model deployed on the RP2040; rather, the system is architected to continuously stream and archive clean, time-aligned flight telemetry (`SEQ`, `UPTIME`, `TEMP_C`, `PRESSURE_PA`, `ALT_M`) alongside per-station link metrics (`RSSI`, `SNR`) into structured CSV datasets for downstream AI/ML flight-phase analysis, anomaly detection, and predictive modeling.

---

## Hardware Gallery

Final assembled hardware for the **CanSat airborne unit** and the **two Ground Stations (GS1 & GS2)**:

| Assembled CanSat Enclosure | CanSat Top Lid (`BMP180` & Power Switch) |
| :---: | :---: |
| ![Assembled CanSat cylindrical unit](assets/S1.jpeg) | ![Close-up of CanSat top lid with GY-68 BMP180 and power switch](assets/S3.jpeg) |
| *Cylindrical CanSat enclosure with top rocker switch, BMP180 sensor mount, and side RF connectors* | *Close-up of the top lid showing the exposed GY-68 BMP180 barometric sensor and main power switch* |

| Complete System Setup (`CanSat` + `GS1` & `GS2`) | Wide View of CanSat & Dual Ground Stations |
| :---: | :---: |
| ![Complete hardware setup showing CanSat, Ground Station 1, Ground Station 2, and laptop](assets/S2.jpeg) | ![Wide view of the assembled CanSat and both Ground Station enclosures](assets/S4.jpeg) |
| *Assembled CanSat alongside both enclosed ESP32 + SX1268 Ground Stations and host laptop* | *Full hardware bench setup with 433 MHz antenna, USB serial interfaces, and Ground Station enclosures* |

---

## System Architecture

```mermaid
flowchart LR
    subgraph GS1["Ground Station 1 (GS1)"]
        L1["Laptop 1<br/>Python Tkinter GUI"] <-->|"USB Serial<br/>115200 baud"| E1["ESP32 DevKit V1<br/>STATION_ID = GS1"]
        E1 <-->|"SPI + RF Switch"| R1["SX1268 Ra-01S<br/>Half-Duplex"]
    end

    subgraph CANSAT["CanSat Airborne Relay (Custom PCB V1.0)"]
        direction TB
        S_RX["SX1278 Ra-01 #1 (U2)<br/>Dedicated Uplink RX · 433.3 MHz"] -->|"SPI0 + DIO0 (GP2)"| PICO["Raspberry Pi Pico (RP2040)<br/>Relay Routing · Altitude · Telemetry"]
        BMP["GY-68 BMP180<br/>Addr 0x77"] -->|"I2C0 (GP4/GP5)"| PICO
        PICO -->|"SPI0 + DIO0 (GP3)"| S_TX["SX1278 Ra-01 #2 (U1)<br/>Dedicated Downlink TX · 433.9 MHz"]
    end

    subgraph GS2["Ground Station 2 (GS2)"]
        R2["SX1268 Ra-01S<br/>Half-Duplex"] <-->|"SPI + RF Switch"| E2["ESP32 DevKit V1<br/>STATION_ID = GS2"]
        E2 <-->|"USB Serial<br/>115200 baud"| L2["Laptop 2<br/>Python Tkinter GUI"]
    end

    R1 -. "Uplink f_UL = 433.3 MHz (APP frames)" .-> S_RX
    R2 -. "Uplink f_UL = 433.3 MHz (APP frames)" .-> S_RX
    S_TX -. "Downlink f_DL = 433.9 MHz (TEL + APP)" .-> R1
    S_TX -. "Downlink f_DL = 433.9 MHz (TEL + APP)" .-> R2
```

### Communication Paths

| Path | Direction | Payload | Notes |
| :--- | :--- | :--- | :--- |
| **P1** | `GS1 → CanSat → GS2` | <code>APP&#124;</code> (Chat, Image chunks, ACK/NAK) | Relayed via Pico; GS1 ignores its own forwarded echo |
| **P2** | `GS2 → CanSat → GS1` | <code>APP&#124;</code> (Chat, Image chunks, ACK/NAK) | Relayed via Pico; GS2 ignores its own forwarded echo |
| **P3** | `CanSat → GS1 & GS2` | <code>TEL&#124;</code> (Barometric telemetry every `5 s`) | Broadcast independently; each GS logs its own RSSI & SNR |

> **Coordinated Half-Duplex Operation:** There is no direct GS1–GS2 radio link. Ground stations listen on `433.9 MHz` and retune to `433.3 MHz` only while transmitting. Simultaneous uplink transmission from both ground stations can collide at the CanSat uplink receiver, so uplink transmissions are paced by the GUI queue. On the CanSat, receiving an `APP|` packet enables **Transfer Mode**, pausing periodic telemetry for `15 s` (`TRANSFER_HOLD_MS`) after the last application packet so relay traffic is uninterrupted.

---

## Key Features

### CanSat Airborne Firmware (Raspberry Pi Pico)
- **Dual-Radio SPI Bus Sharing**: Forces both `UP_CS` (`GP17`) and `DOWN_CS` (`GP20`) `HIGH` before SPI initialization and verifies SX127x silicon (`0x42 == 0x12`) on both radios.
- **Interrupt-Driven Uplink Reception**: Uses hardware interrupt on `DIO0` (`GP2`) with `startReceive()` instead of blocking polling; puts the uplink radio into `standby()` during downlink transmission and immediately re-arms reception.
- **Barometric Altitude with Launch Calibration**: `CanSat_SFE_new.ino` performs a 20-sample sensor warm-up and 100-sample pressure calibration (`calibrateLaunchPressure()`) relative to the configured launch-site altitude (`ALTITUDE = 23.0` m by default), computing altitude using the SparkFun `SFE_BMP180` library.
- **Transfer Mode & Diagnostics**: Pauses telemetry during active chat/photo relay (`15 s` holdoff), displays a 1 Hz PWM heartbeat LED fade, and prints packet/error counters over USB serial every `30 s`.

### Ground Station Firmware (ESP32 DevKit V1)
- **Identical Codebase**: `Ground_Station_1.ino` and `Ground_Station_2.ino` share the exact same logic, differing only in `STATION_ID` / `PEER_ID` (`GS1`⇄`GS2`).
- **SX1268 Ra-01S Driver Configuration**: Explicitly configures external RF switch pins (`RXEN`, `TXEN`, `setDio2AsRfSwitch(false)`), standard crystal clock (`tcxoVoltage = 0.0`), 2-byte hardware CRC, and `DIO1` RX-done ISR.
- **Automatic Frequency Switching & Filtering**: Defaults to listening on `433.9 MHz`, switches to `433.3 MHz` for `CHAT` / `RAW` uplinks, returns to `433.9 MHz`, filters out self-originated echoes and peer-only packets, and emits `RX|<rssi>|<snr>|<payload>` lines to the host PC.

### Ground Station Desktop GUI (Python / Tkinter)
- **Live Telemetry Dashboard**: 12 live KPI cards (`Temperature`, `Pressure`, `Altitude`, `Vertical Speed`, `Apogee`, `Flight Phase`, `RSSI`, `SNR`, `Packet Loss %`, `Packets Received`, `CanSat Uptime`, `Link Status`), 4 real-time Matplotlib charts, min/max/avg sensor analysis table, and automatic CSV logging to `logs/`.
- **Flight Phase Classifier**: Automatically identifies `On ground`, `Ascending`, `Coasting / hovering`, `Descending`, `Free fall`, and `Landed` from barometric altitude and vertical speed.
- **Bidirectional Chat & Image Transfer over LoRa**:
  - Text messaging up to `140` UTF-8 bytes per packet via `CHAT`.
  - Compressed JPEG photo transfer with 4 size presets (`Tiny 64 px ≤ 1 KB` to `Large 192 px ≤ 6 KB`) and optional grayscale mode.
  - Base64 fragmentation (`120` chars / `90 B` JPEG per packet), LoRa time-on-air paced priority `TxWorker` queue, and automatic selective-repeat `IMGACK` / `IMGNAK` retransmission for missing chunks.
- **Serial Console & Hardware-Free Demo Mode**: Built-in `Serial log` tab with manual command input (`STATUS`, `CHAT`, `RAW`) and a `--demo` simulation flag for full UI testing without connected radios.

---

## Repository Structure

```text
.
├── assets/
│   ├── S1.jpeg                        # Assembled CanSat cylindrical enclosure
│   ├── S2.jpeg                        # Complete setup: CanSat + GS1 & GS2 + laptop
│   ├── S3.jpeg                        # CanSat top lid close-up (BMP180 & power switch)
│   └── S4.jpeg                        # Wide view of CanSat and both Ground Stations
├── Block Diagram/
│   └── AI-Ready CanSat System Architecture Block Diagram.pdf
├── CanSat Flowchart/
│   └── cansat_flow_charts.pdf
├── CIR_DIA_&_PCB/
│   ├── CIR_DIA.kicad_pro              # KiCad 10 project file
│   ├── CIR_DIA.kicad_sch              # CanSat MainBoard schematic
│   ├── CIR_DIA.kicad_pcb              # CanSat_MainBoard_V1.0 2-layer PCB layout
│   ├── CIR_DIA.step                   # 3D STEP model of assembled PCB
│   ├── pico-2-r4-pinout.svg           # Raspberry Pi Pico pinout reference
│   ├── Gerber/                        # Fabrication Gerbers & CIR_DIA-job.gbrjob
│   ├── PDF/                           # Printable PCB copper & silkscreen PDFs
│   └── CIR_DIA-backups/               # KiCad automated design backup archives
├── Controller codes/
│   ├── CanSat/
│   │   ├── CanSat_SFE_new/
│   │   │   └── CanSat_SFE_new.ino     # Latest CanSat firmware (with launch calibration)
│   │   └── CanSat_SFE_last/
│   │       └── CanSat_SFE_last.ino    # Previous CanSat firmware (single-sample P0 init)
│   └── Ground Station/
│       ├── Ground_Station_1/
│       │   └── Ground_Station_1.ino   # ESP32 firmware configured for GS1 -> GS2
│       └── Ground_Station_2/
│           └── Ground_Station_2.ino   # ESP32 firmware configured for GS2 -> GS1
├── Ground Station GUI/
│   └── ground_station_dashboard.py    # Python Tkinter dashboard, chat, image RX/TX & CSV logger
├── Presentation/
│   └── AI-Ready CanSat - Presentation.pdf
└── Project Documentation/
    ├── Main/
    │   ├── AI-Ready_CanSat_Engineering_Report.pdf
    │   └── AI-Ready_CanSat_Technical_Review.pdf
    └── Report/
        └── AI-Ready_CanSat_Detailed_Report.pdf
```

> **Note on runtime directories:** Launching `ground_station_dashboard.py` automatically creates `logs/`, `received_images/`, and `sent_images/` inside `Ground Station GUI/`. You may want to exclude those folders (and `CIR_DIA-backups/`) via `.gitignore` if keeping the repo minimal.

---

## Hardware Design & Pin Mappings

### Component Summary

| Subsystem | Component | Role | Interface |
| :--- | :--- | :--- | :--- |
| **CanSat** | Raspberry Pi Pico (RP2040) | Main controller, telemetry framing, packet relay | SPI0, I2C0, USB |
| **CanSat** | 2 × SX1278 (`Ra-01`) | Dedicated Uplink RX (`433.3 MHz`) & Downlink TX (`433.9 MHz`) | Shared SPI0 + individual CS/RST/DIO0 |
| **CanSat** | `GY-68` BMP180 | Barometric pressure & temperature (`0x77`) | I2C0 (`3.3 V`) |
| **CanSat** | `CanSat_MainBoard_V1.0` | Custom 2-layer FR4 PCB (`45.05 × 87.55 mm`, `1.6 mm` thick) | Power input `X1` → `VSYS` |
| **Ground (×2)** | ESP32 DevKit V1 (`ESP32-WROOM-32`) | Serial-to-LoRa bridge, frequency agility, ID filtering | USB Serial (`115200`), SPI |
| **Ground (×2)** | SX1268 (`Ra-01S`) | Half-duplex 433 MHz LoRa transceiver (`RXEN`/`TXEN`) | SPI + control GPIOs |

### CanSat Wiring — Raspberry Pi Pico (`CIR_DIA.kicad_sch`)

| Peripheral | Signal | Pico GPIO | Pico Physical Pin | Schematic Ref |
| :--- | :--- | :--- | :--- | :--- |
| **Shared SPI0 Bus** | `MISO` (`RX`) | `GP16` | Pin 21 | `U1` & `U2` |
| **Shared SPI0 Bus** | `SCK` | `GP18` | Pin 24 | `U1` & `U2` |
| **Shared SPI0 Bus** | `MOSI` (`TX`) | `GP19` | Pin 25 | `U1` & `U2` |
| **SX1278 Uplink (`433.3 MHz`)** | `NSS` (`UP_CS`) | `GP17` | Pin 22 | `U2` (`UPLINK`) |
| **SX1278 Uplink (`433.3 MHz`)** | `RST` (`UP_RST`) | `GP14` | Pin 19 | `U2` (`UPLINK`) |
| **SX1278 Uplink (`433.3 MHz`)** | `DIO0` (`UP_DIO0`) | `GP2` | Pin 4 | `U2` (`UPLINK`) |
| **SX1278 Downlink (`433.9 MHz`)** | `NSS` (`DOWN_CS`) | `GP20` | Pin 26 | `U1` (`DOWNLINK`) |
| **SX1278 Downlink (`433.9 MHz`)** | `RST` (`DOWN_RST`) | `GP15` | Pin 20 | `U1` (`DOWNLINK`) |
| **SX1278 Downlink (`433.9 MHz`)** | `DIO0` (`DOWN_DIO0`) | `GP3` | Pin 5 | `U1` (`DOWNLINK`) |
| **GY-68 BMP180 (`0x77`)** | `SDA` | `GP4` | Pin 6 | `U3` |
| **GY-68 BMP180 (`0x77`)** | `SCL` | `GP5` | Pin 7 | `U3` |
| **Power Supply** | `VIN` / `3V3` | `VSYS` / `3V3(OUT)` | Pin 39 / Pin 36 | `X1` (`1.8–5.5 V` in → `+3V3` rail) |

> **Assembly Note:** The block diagram numbers the radios `#1 = Uplink`, `#2 = Downlink`, whereas the KiCad schematic designators are `U2 = UPLINK` and `U1 = DOWNLINK` (with `U1` and `U2` footprints rotated `180°` relative to each other on the PCB). Always verify pin 1 (`GND`/`VCC`) and match net names (`GP17/14/2` for Uplink, `GP20/15/3` for Downlink) before soldering or plugging in modules.

### Ground Station Wiring — ESP32 DevKit V1 ↔ SX1268 Ra-01S

| SX1268 Ra-01S Pin | ESP32 GPIO | Function |
| :--- | :--- | :--- |
| `SCK` | `GPIO 18` | VSPI Clock |
| `MISO` | `GPIO 19` | VSPI MISO |
| `MOSI` | `GPIO 23` | VSPI MOSI |
| `NSS` | `GPIO 27` | SPI Chip Select |
| `RESET` | `GPIO 14` | Module Reset |
| `BUSY` | `GPIO 26` | SX1268 Busy Status |
| `DIO1` | `GPIO 25` | RX Done Interrupt |
| `RXEN` | `GPIO 32` | External RF Switch RX Enable |
| `TXEN` | `GPIO 33` | External RF Switch TX Enable |
| `VCC` / `GND` | `3.3 V` / `GND` | Supply (`≥ 200 mA` peak capability) |

---

## RF & Protocol Specification

### LoRa Physical Layer Parameters

All four transceivers (`2 × SX1278` on CanSat, `2 × SX1268` on Ground Stations) must share identical air-interface parameters:

| Parameter | Configured Value | Firmware Constant |
| :--- | :--- | :--- |
| **Uplink Frequency** (`GS → CanSat`) | `433.3 MHz` | `UPLINK_FREQ_MHZ` / `UPLINK_FREQ` |
| **Downlink Frequency** (`CanSat → GS`) | `433.9 MHz` | `DOWNLINK_FREQ_MHZ` / `DOWNLINK_FREQ` |
| **Bandwidth** | `125.0 kHz` | `LORA_BANDWIDTH` / `LORA_BW` |
| **Spreading Factor** | `SF9` | `LORA_SPREADING` / `LORA_SF` |
| **Coding Rate** | `4/7` (`7`) | `LORA_CODING_RATE` / `LORA_CR` |
| **Sync Word** | `0x12` (RadioLib private) | `LORA_SYNC_WORD` / `LORA_SYNC` |
| **TX Output Power** | `10 dBm` | `LORA_POWER` |
| **Preamble Length** | `8` symbols | `LORA_PREAMBLE` |
| **CRC** | Enabled (`2-byte` on SX1268) | `setCRC(true)` / `setCRC(2)` |
| **Max Packet Length** | `200` bytes | `MAX_PACKET_LENGTH` / `MAX_PACKET_SIZE` |
| **Telemetry Interval** | `5000 ms` (`0.2 Hz`) | `TELEMETRY_INTERVAL` |

### Over-the-Air & USB Serial Protocol

All frames are printable ASCII, pipe-delimited (`|`), max `200` bytes:

- **Telemetry Broadcast (`CanSat → All GS`):**
  ```text
  TEL|ID=CANSAT|SEQ=<seq>|UPTIME=<ms>|TEMP_C=<degC>|PRESSURE_PA=<Pa>|ALT_M=<m>
  ```
- **Chat Message (`GS → CanSat → Peer GS`):**
  ```text
  APP|SRC=<STATION_ID>|DST=<PEER_ID>|TYPE=CHAT|SEQ=<seq>|DATA=<message>
  ```
- **Chunked Image Transfer (`GS ↔ CanSat ↔ Peer GS`):**
  ```text
  APP|SRC=<id>|DST=<peer>|TYPE=IMG|SEQ=<img_id>:<chunk_idx>:<total>|DATA=<base64_120B>
  APP|SRC=<id>|DST=<peer>|TYPE=IMGACK|SEQ=<img_id>|DATA=OK
  APP|SRC=<id>|DST=<peer>|TYPE=IMGNAK|SEQ=<img_id>|DATA=<idx1,idx2,...>
  ```
- **USB Serial Interface (`Laptop ↔ ESP32` at `115200` baud):**
  - Laptop → ESP32 commands: `CHAT <text>`, `CHAT:<text>`, `RAW APP|...`, `STATUS`
  - ESP32 → Laptop packets: `RX|<rssi_dbm>|<snr_db>|<TEL|... or APP|...>`

---

## Getting Started

### Prerequisites

- **Arduino IDE** (1.8+ or 2.x) with:
  - Board support: [**arduino-pico** (Earle Philhower)](https://github.com/earlephilhower/arduino-pico) for Raspberry Pi Pico, and **ESP32** (`esp32` by Espressif) for ESP32 DevKit V1.
  - Libraries: [**RadioLib**](https://github.com/jgromes/RadioLib) and [**SparkFun BMP180 (`SFE_BMP180`)**](https://github.com/sparkfun/BMP180_Breakout_Arduino_Library).
- **Python 3.8+** (with `tkinter` installed) for the Ground Station GUI.
- **KiCad 10.0+** (optional) to view or edit `CIR_DIA_&_PCB/CIR_DIA.kicad_pro`.

### 1. Flash the CanSat Firmware (Raspberry Pi Pico)

1. Open `Controller codes/CanSat/CanSat_SFE_new/CanSat_SFE_new.ino` in Arduino IDE.
2. Adjust `ALTITUDE` (line 74, default `23.0` m) to match your launch-site elevation above sea level, and `PRESSURE_OFFSET_PA` if calibrated against a reference barometer.
3. Select **Raspberry Pi Pico** and upload over USB.
4. On boot, keep the CanSat still for a few seconds while it runs the 20-sample warm-up and 100-sample launch-pressure calibration. Verify `UPLINK` and `DOWNLINK` version registers report `0x12` on the Serial Monitor (`115200` baud).

### 2. Flash the Ground Station Firmware (ESP32 #1 & #2)

1. Flash `Controller codes/Ground Station/Ground_Station_1/Ground_Station_1.ino` (`STATION_ID "GS1"`, `PEER_ID "GS2"`) onto Ground Station 1's ESP32 DevKit V1.
2. Flash `Controller codes/Ground Station/Ground_Station_2/Ground_Station_2.ino` (`STATION_ID "GS2"`, `PEER_ID "GS1"`) onto Ground Station 2's ESP32 DevKit V1.

### 3. Run the Ground Station GUI

Install Python dependencies:

```bash
pip install pyserial pillow matplotlib
```

Run with hardware connected over USB:

```bash
python "Ground Station GUI/ground_station_dashboard.py"
```

Select the ESP32 COM/tty port in the top bar and click **Connect**. The GUI automatically queries `STATUS` to identify whether it is connected to `GS1` or `GS2`.

To preview the dashboard without hardware connected, run in **Demo Mode** (simulates launch, apogee at ~420 m, descent, RSSI/SNR variation, and packet loss):

```bash
python "Ground Station GUI/ground_station_dashboard.py" --demo
```

---

## Documentation & Engineering Reports

| Document | Description |
| :--- | :--- |
| [System Architecture Block Diagram](Block%20Diagram/AI-Ready%20CanSat%20System%20Architecture%20Block%20Diagram.pdf) | Full hardware architecture, P1–P3 data flows, and RF channel plan |
| [Software Flowcharts](CanSat%20Flowchart/cansat_flow_charts.pdf) | Control-flow diagrams for CanSat Pico, Ground Station ESP32, and Python GUI |
| [Project Presentation](Presentation/AI-Ready%20CanSat%20-%20Presentation.pdf) | 25-slide engineering design review deck |
| [Engineering Design Report](Project%20Documentation/Main/AI-Ready_CanSat_Engineering_Report.pdf) | Full 82-page analysis: RF link budget, ToA/duty cycle, NTRA guidelines, 5-stage test plan, and appendices |
| [Technical Review](Project%20Documentation/Main/AI-Ready_CanSat_Technical_Review.pdf) | Design inconsistencies, hardware/software findings, and V1.1 PCB recommendations |
| [Detailed Project Report](Project%20Documentation/Report/AI-Ready_CanSat_Detailed_Report.pdf) | Department report covering hardware, schematic, PCB, enclosure, and design status |

> *Historical Note:* The PDF reports in `Project Documentation/` were authored during the pre-code design-review phase (before `Controller codes/` and `Ground Station GUI/` were finalized) and therefore list LoRa parameters, ESP32 pinouts, and serial/image formats as open items — all of which are now explicitly defined and implemented in the repository's `.ino` and `.py` source files.

---

## Engineering Notes & Roadmap

### Important Hardware & Regulatory Notes
- **Always connect a 433 MHz antenna or 50 Ω dummy load** before transmitting on any SX1278 or SX1268 module to prevent power amplifier damage.
- **PCB V1.0 Revisions for V1.1**: Before commercial PCB manufacturing, add local decoupling capacitors (`100 nF` + `10 µF`) at each radio and `X1`, reverse-polarity protection, wider physical separation / orthogonal orientation between the two `433 MHz` antennas, unified `U1`/`U2` header orientation, and align the `U3` BMP180 schematic symbol (5-pin) with its 4-pin PCB footprint.
- **RF Regulation (Egypt NTRA)**: Verify compliance with NTRA Short-Range Device (SRD) limits (`433.05–434.79 MHz`, `≤ 10 mW e.r.p.`, `≤ 10%` duty cycle, dedicated antennas, and airborne authorization) prior to outdoor or elevated flight testing.

### Future Work
- Onboard SD/Flash high-rate flight logging (`> 0.2 Hz`) and GPS integration (coordinates + UTC time sync).
- Beacon-synchronized TDMA uplink slots using the `5 s` telemetry frame to eliminate GS1/GS2 collisions.
- V1.1 PCB revision with improved RF isolation (optional SAW filter on uplink RX) and dedicated low-noise 3.3 V power rail.
- AI/ML post-flight telemetry classification, sensor anomaly detection, and landing trajectory prediction trained on logged CSV flight datasets.

---

## Project Team

**Team QuanSat / Quantron** — Department of Electronics and Communications Engineering, Madina Higher Institute for Engineering and Technology, Cairo, Egypt:

- AlHussein Ehab Mohammed
- Hossam Mohammed AbdAlNaby
- Mohammed Salah Sayed
- Youssef Ismail Salama
- Omar Ashraf Fawzi
- Shams Zakaryea Galal
- Ahmed Khaled Sobhi
- Ahmed Hani Hafez
- Mohammed Ebrahim Zakaryea
- Mohammed ElSaeed Omar
