# KiCad-Ready Netlist & Schematic Reference

This netlist maps every electrical connection for the **Endoscopy Leak Tester PCB**, matching [Endoscopy-Leak-Tester-Thermal-Print.ino](../Endoscopy-Leak-Tester-Thermal-Print.ino) and [pcb/BOM.csv](BOM.csv).

---

## 1. Power Rails & Star Grounding

| Net Name | Connected Pins | Trace Width | Notes |
| :--- | :--- | :--- | :--- |
| `+12V_IN` | `J1.1 (+)` &rarr; `D1 (Anode)` | 1.5–2.0 mm | Raw 12V input before reverse-polarity diode |
| `+12V` | `D1 (Cathode)` &rarr; `C1 (+)`, `U4 (VIN+)`, `U2.8 (VCC2)`, `TP1` | 1.5–2.0 mm | Protected +12V motor/buck rail |
| `+5V` | `U4 (VOUT+)` &rarr; `C2 (+)`, `C7.1`, `U1 (VIN/5V)`, `U2.1 (1,2EN)`, `U2.9 (3,4EN)`, `U2.16 (VCC1)`, `U3.2 (VS)`, `C5.1`, `C8.1`, `LCD1.2 (VDD)`, `R4.1`, `RV1.1`, `K1 (Coil+)`, `D3 (Cathode)`, `TP2` | 0.8–1.0 mm | Regulated +5V (>= 2A) logic & sensor rail |
| `+3V3` | `U1 (3V3)` &rarr; `U5 (VCC)`, `R6.1`, `R7.1`, `TP3` | 0.4–0.5 mm | ESP32 onboard 3.3V output |
| `GND_PWR` | `J1.2 (-)` &rarr; `C1 (-)`, `U4 (GND)`, `U2.4`, `U2.5`, `U2.12`, `U2.13`, `U2.7 (2A)`, `U2.15 (4A)`, `J2.2 (Pump -)`, `D2 (Anode)`, `C4.2`, `J3.2 (Valve -)`, `Q1 (Emitter)` | 1.5–2.0 mm | High-current return; ties to `GND` at `J1.2` Star Point |
| `GND` | `J1.2 (-)` &rarr; `C2 (-)`, `C3 (-)`, `C7.2`, `U1 (GND)`, `U3.3 (GND)`, `C5.2`, `C8.2`, `D4 (Anode)`, `LCD1.1 (VSS)`, `LCD1.5 (RW)`, `LCD1.16 (K)`, `RV1.3`, `U5 (GND)`, `J4.2`, `C6.2`, `BZ1.2`, `TP4` | 0.4 mm / Pour | Clean logic & analog ground plane |

---

## 2. ESP32 (`U1`) GPIO Netlist

| ESP32 Pin | Net Name | Destination Pin(s) | Protection / Conditioning |
| :--- | :--- | :--- | :--- |
| `EN` | `ESP_EN` | `C3 (+)` | `10uF` cap to `GND` for reliable auto-reset / flashing |
| `GPIO 34` | `PRESSURE_ADC` | `R2.2`, `D4 (Cathode)`, `TP5` | `R2` (1k&Omega;) from `U3.1 (VOUT)`; `D4` (3.3V Zener) to `GND` |
| `GPIO 26` | `PUMP_PWM` | `U2.2 (1A)` | 12V Air Pump control |
| `GPIO 25` | `VALVE_PWM` | `U2.10 (3A)` | STSY033 Release Valve control |
| `GPIO 23` | `RELAY_CTRL` | `R3.1` | `R3` (1k&Omega;) to `Q1 (Base)` |
| `GPIO 32` | `BUZZER_SIG` | `R5.1` | `R5` (100&Omega;) to `BZ1.1 (+)` |
| `GPIO 27` | `START_BTN` | `J4.1`, `C6.1` | `C6` (100nF) to `GND` for hardware debounce |
| `GPIO 21` | `I2C_SDA` | `U5 (SDA)`, `R6.2` | 4.7k&Omega; pull-up to `+3V3` (optional) |
| `GPIO 22` | `I2C_SCL` | `U5 (SCL)`, `R7.2` | 4.7k&Omega; pull-up to `+3V3` (optional) |
| `GPIO 4` | `LCD_RS` | `LCD1.4 (RS)` | 16x2 LCD Register Select |
| `GPIO 15` | `LCD_EN` | `LCD1.6 (EN)` | *Note:* Strapping pin; optional jumper to `GPIO 13` |
| `GPIO 16` | `LCD_D4` | `LCD1.11 (D4)` | 4-bit data bus |
| `GPIO 17` | `LCD_D5` | `LCD1.12 (D5)` | 4-bit data bus |
| `GPIO 18` | `LCD_D6` | `LCD1.13 (D6)` | 4-bit data bus |
| `GPIO 19` | `LCD_D7` | `LCD1.14 (D7)` | 4-bit data bus |

---

## 3. Actuator & Analog Sub-Nets

| Net Name | Connected Pins | Notes |
| :--- | :--- | :--- |
| `PUMP_DRIVE` | `U2.3 (1Y)` &rarr; `J2.1 (Pump +)`, `D2 (Cathode)`, `C4.1` | 1.5 mm trace; flyback diode `D2` & `100nF` cap `C4` across `J2` |
| `VALVE_RAW` | `U2.11 (3Y)` &rarr; `R1.1` | 1.0 mm trace to 2W resistor `R1` (27&Omega;–33&Omega;) |
| `VALVE_DRIVE` | `R1.2` &rarr; `J3.1 (Valve +)` | Drops ~11V down to ~3.7V for STSY033 coil |
| `RELAY_COIL_SW` | `K1 (Coil-)` &rarr; `D3 (Anode)`, `Q1 (Collector)` | Low-side NPN switch |
| `SENSOR_VOUT` | `U3.1 (VOUT)` &rarr; `R2.1` | Keep away from `PUMP_DRIVE` and `+12V` |
| `LCD_VO` | `RV1.2 (Wiper)` &rarr; `LCD1.3 (VO)` | Contrast adjustment |
| `LCD_LED_A` | `R4.2` &rarr; `LCD1.15 (A)` | 220&Omega; backlight current limiter |
| `RELAY_COM/NO/NC` | `K1 (COM/NO/NC)` &rarr; `J5.1`, `J5.2`, `J5.3` | Keep high-clearance isolation from low-voltage logic |
