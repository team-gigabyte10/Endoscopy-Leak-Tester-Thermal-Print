# Verified v3 Netlist & Single-Sided PCB Reference (L293D Edition)

This netlist matches the **automated DRC-verified single-sided PCB** (`0` shorts, `0` open nets, minimum clearance `0.74 mm >= 0.60 mm` — see [DRC_REPORT.txt](DRC_REPORT.txt)), [BOM.csv](BOM.csv), and [Endoscopy-Leak-Tester-Thermal-Print.ino](../Endoscopy-Leak-Tester-Thermal-Print.ino).

---

## 1. Power Rails & Star Grounding (Single-Sided Bottom Layer)

| Net Name | Connected Pins | Trace Width | Notes |
| :--- | :--- | :--- | :--- |
| `+12V_IN` | `J1.1 (+)` &rarr; `F1.1` | 2.5 mm | Raw 12V (3A–5A) adapter input |
| `+12V_FUSED` | `F1.2` &rarr; `D1.A` | 2.5 mm | Protected by 5A fuse `F1` |
| `+12V` | `D1.K` &rarr; `C1 (+)`, `U4 (IN+)`, `U6 (IN+)`, `C10.1`, `U2.8 (VCC2)` | 2.5 mm | Protected +12V rail (necks to 0.9 mm at `U2.8`) |
| `+9V_PRT` | `U6 (OUT+)` &rarr; `C9 (+)`, `J6.2 (Printer VIN)` | 2.0 mm | Dedicated +9.0V rail for T7-US printer |
| `+5V` | `U4 (OUT+)` &rarr; `C11.1`, `U2.16 (VCC1)`, `U2.1 (1,2EN)`, `U2.9 (3,4EN)`, `C2 (+)`, `U1.L15 (VIN)`, `U3.1 (GZP191 VCC)` | 1.5 mm | Regulated +5.0V rail |
| `+3V3` | `U1.R15 (3V3)` &rarr; `TFT1.1 (VCC)`, `R4.1`, `U5.1 (RTC VCC)` | 1.0 mm | ESP32 onboard 3.3V output (~100 mA total) |
| `GND` (Star) | Star Point at `J1.2`: **Power (2.5 mm)** `C1-`, `U4 IN-`, `J2-`, `C5.2`, `BZ1-`, `U6 IN-`, `C10.2`, `U2 (4,5,12,13,15)`; **Reg (2.0 mm)** `U6 OUT-`, `C9-`, `J6.1`, `U4 OUT-`, `C11.2`, `C6.2`, `J3-`; **Logic (1.2 mm)** `C2-`, `C3-`, `U1 (L14/R14)`, `R7.2`, `R8.2`, `J4.2`, `J5.4`, `R2.2`, `U3.2`, `U5.2`, `TFT1.2` | 1.2–2.5 mm | Three separate Star Ground branches from `J1.2` |

---

## 2. Corrected 30-Pin DOIT ESP32 (`U1`, `25.4 mm` Row Spacing)

| Left Pin | Net | Connects To | Right Pin | Net | Connects To |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `L1 (EN)` | `ESP_EN` | `C3 (+)` &rarr; `GND` | `R1 (D23)` | `IO23_MOSI` | `TFT1.6 (MOSI)` |
| `L4 (D34)` | `IO34_ADC` | `R1.2 / R2.1` (GZP191 divider) | `R2 (D22)` | `IO22_SCL` | `U5.4 (RTC SCL)` |
| `L6 (D32)` | `IO32_SPK` | `U2.7 (L293D 2A)` | `R5 (D21)` | `IO21_SDA` | `U5.3 (RTC SDA)` |
| `L8 (D25)` | `IO25_SOL` | `R8.1` (10k PD) &rarr; `U2.10 (3A)` | `R7 (D18)` | `IO18_SCK` | `TFT1.7 (SCK)` |
| `L9 (D26)` | `IO26_PUMP` | `R7.1` (10k PD) &rarr; `U2.2 (1A)` | `R8 (D5)` | `IO5_CS` | `TFT1.3 (CS)` |
| `L10 (D27)` | `IO27_BTN` | `J4.1` (Start Button) | `R10 (RX2/16)` | `IO16_RST` | `TFT1.4 (RST)` |
| `L13 (D13)` | `IO13_PRT` | `J5.3` (T7-US Printer `RX`) | `R11 (D4)` | `IO4_DC` | `TFT1.5 (DC)` |
| `L14 (GND)` | `GND` | Logic GND | `R14 (GND)` | `GND` | Logic GND |
| `L15 (VIN)` | `+5V` | `C2 (+)` / `U4 OUT+` | `R15 (3V3)` | `+3V3` | `TFT1.1`, `R4.1`, `U5.1` |

*(Unused strapping/USB pins `D12`, `D14`, `D15`, `D2`, `TX0`, `RX0`, `VP`, `VN`, `D35`, `D33`, `D19`, `TX2` are left unconnected.)*

---

## 3. L293D (`U2`) & Peripheral Sub-Nets

| Net Name | Connected Pins | Width | Notes |
| :--- | :--- | :--- | :--- |
| `PUMP_OUT` | `U2.3 (1Y)` &rarr; `C5.1`, `J2.1 (Pump +)` | 1.5 mm | 12V Air Pump (`< 600 mA`), built-in L293D clamp diodes |
| `SOL_OUT` | `U2.11 (3Y)` &rarr; `C6.1`, `J3.1 (Solenoid +)` | 1.5 mm | 12V Solenoid Valve (`< 600 mA`), built-in L293D clamp diodes |
| `SPK_RAW` | `U2.6 (2Y)` &rarr; `R3.1` | 1.0 mm | `100 Ohm 1W` series limiter |
| `SPK_CAP` | `R3.2` &rarr; `C4 (+)` | 1.0 mm | `100 uF 16V` DC-blocking cap |
| `SPK_OUT` | `C4 (-)` &rarr; `BZ1 (+)` | 1.0 mm | 5V Passive Buzzer / Small Speaker |
| `GZP_RAW` | `U3.3 (VOUT)` &rarr; `R1.1` | 0.6 mm | `10k / 20k` divider scales `0.5–4.5V` to `0.33–3.0V` |
| `TFT_LED` | `R4.2` &rarr; `TFT1.8 (LED)` | 0.8 mm | `15 Ohm` backlight limiter from `+3.3V` |
