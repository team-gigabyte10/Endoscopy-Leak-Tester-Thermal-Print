# Minimal Circuit & Backside PCB Plan (Zero Extra Parts)
**Project:** Endoscopy Leak Tester (`Endoscopy-Leak-Tester-Thermal-Print.ino`)  
**Rule:** Only core modules and direct pin-to-pin connections — **all extra capacitors, diodes, fuses, and pull-down resistors removed.**

---

## 1. Parts List (Minimal — Only Required Modules)

| Ref | Module / Part | Role |
| :--- | :--- | :--- |
| **J1** | 2-Pin `12V DC` Power Input | Main `12V` adapter (`+12V`, `GND`) |
| **U4** | `LM2596` Buck Module (set to **`5.0V`**, single buck) | Powers ESP32 `VIN`, L293D Logic (`Pins 1, 9, 16`), GZP191 `VCC`, T7-US Printer `J6 VIN` |
| **U1** | `ESP32` 30-Pin DOIT DevKit (`25.4 mm` rows) | Main controller |
| **U2** | `L293D` 16-Pin DIP (in socket) | Drives 12V Pump, 12V Solenoid, Speaker |
| **J2** | 2-Pin Connector — **12V Air Pump** | `< 600 mA` |
| **J3** | 2-Pin Connector — **12V Solenoid Valve** | `< 600 mA` |
| **BZ1** | 2-Pin Connector — **Speaker / Buzzer** | Audible Pass/Fail alerts |
| **J4** | 2-Pin Connector — **Start Button** | Normally Open push button |
| **TFT1** | `2.4" SPI TFT` (`ILI9341`, No Touch, 9-pin) | Live pressure & test status display |
| **U5** | `DS3231` RTC Module (6-pin: `32K, SQW, SCL, SDA, VCC, GND`) | Real-time clock (`32K` & `SQW` NC) |
| **U3** | `GZP191` Analog Pressure Sensor (4-pin: `VCC, GND, VOUT, NC`) | Air pressure measurement (`0.5–4.5V`) |
| **R1, R2** | `10 kΩ` + `20 kΩ` *(ONLY kept for 5V sensor safety)* | Scales GZP191 `4.5V` down to `3.0V` for ESP32 `D34` *(skip if 3.3V sensor)* |
| **J5 / J6** | `T7-US` Wired POS Printer (4-pin UART + 2-pin PWR) | Thermal receipt printing |

> **Removed as requested:** Fuse (`F1`), diodes (`D1–D4`), all capacitors (`C1–C11`), speaker resistor (`R3`), TFT LED resistor (`R4`), and boot pull-downs (`R7`, `R8`).
>
> **One voltage warning:** L293D `VCC2` (Pin 8) is `12V`, so `2Y` (Pin 6) outputs `~11V`. Use a **12V speaker/buzzer** on `2Y`, **or** connect a **5V buzzer directly to ESP32 `D32` & `GND`** instead of L293D.

---

## 2. Power Connections (Every Wire)

```text
J1 (+12V) ──┬──► U2 (L293D) Pin 8 (VCC2)
            └──► U4 (LM2596 5V) IN+

U4 (OUT+ = 5.0V) ──┬──► U1 (ESP32) VIN
                   ├──► U2 (L293D) Pin 1 (1,2EN), Pin 9 (3,4EN), Pin 16 (VCC1)
                   ├──► U3 (GZP191) VCC
                   └──► J6 (T7-US Printer) VIN (Red wire)

U1 (ESP32 3V3) ────┬──► TFT1 VCC & TFT1 LED
                   └──► U5 (DS3231 RTC) VCC

COMMON GND (Star at J1 GND):
  J1 GND ──► U4 (IN−, OUT−), U1 (GND), U2 (Pins 4, 5, 12, 13, 15),
             J2 (−), J3 (−), BZ1 (−), J4 (Pin 2), J5 (GND), J6 (GND),
             TFT1 (GND), U5 (GND), U3 (GND), R2 (bottom)
```

---

## 3. Exact ESP32 ↔ L293D & Peripheral Connections

### A. ESP32 (`U1`) ↔ L293D (`U2`) ↔ Actuators
| ESP32 Pin | Direct Wire To L293D | L293D Output Pin | Connects To |
| :--- | :--- | :--- | :--- |
| **`D26`** (Left #9) | **Pin 2 (`1A`)** | **Pin 3 (`1Y`)** | **`J2 (+)` 12V Air Pump** (`J2 −` &rarr; `GND`) |
| **`D25`** (Left #8) | **Pin 10 (`3A`)** | **Pin 11 (`3Y`)** | **`J3 (+)` 12V Solenoid** (`J3 −` &rarr; `GND`) |
| **`D32`** (Left #6) | **Pin 7 (`2A`)** | **Pin 6 (`2Y`)** | **`BZ1 (+)` Speaker** (`BZ1 −` &rarr; `GND`) |
| *(Power)* | **Pins 1, 9, 16** &rarr; `+5V` | **Pin 8 (`VCC2`)** &rarr; `+12V` | **Pins 4, 5, 12, 13, 15** &rarr; `GND` |

### B. ESP32 (`U1`) ↔ Display, Sensor, RTC, Button & Printer
| ESP32 Pin | Connects To |
| :--- | :--- |
| **`D34`** (Left #4) | `GZP191 VOUT` (via `R1 10 kΩ` / `R2 20 kΩ` divider to `GND`) |
| **`D27`** (Left #10) | `J4` Start Button (`Pin 1`; `Pin 2` &rarr; `GND`) |
| **`D13`** (Left #13) | `J5` T7-US Printer `RX` (Yellow wire; Black `GND` &rarr; `GND`; `DTR` & `TX` NC) |
| **`D23`** (Right #1) | `TFT1 MOSI` |
| **`D22`** (Right #2) | `U5 DS3231 SCL` |
| **`D21`** (Right #5) | `U5 DS3231 SDA` |
| **`D18`** (Right #7) | `TFT1 SCK` |
| **`D5`** (Right #8) | `TFT1 CS` |
| **`RX2 / D16`** (Right #10) | `TFT1 RST` |
| **`D4`** (Right #11) | `TFT1 DC` |

---

## 4. Plan for Generating the Real Diagram (No AI Fakes)

Instead of an AI-generated image (which draws fake decorative lines), once you confirm this minimal plan I will generate a **100% programmatic, exact pin-to-pin PCB connection diagram (`PNG` + `SVG`)** using Python:
- **Every single trace is drawn mathematically from the exact ESP32 pin to the exact L293D / TFT / RTC / GZP191 / Printer pin** (verified by automated short & connectivity check).
- **Zero extra components** — clean, uncluttered, easy for your PCB designer to read and copy into KiCad / EasyEDA / Proteus in minutes.
