# PCB Backside (Bottom Layer) Connection & Routing Plan

This plan defines the **Bottom Copper Layer** layout, Star Ground pour, and trace routing for the **Endoscopy Leak Tester PCB** (Relay Removed, L293D Driving Pump + 12V Solenoid + 5V Speaker, GZP191 Analog Sensor, 2.4" SPI TFT ILI9341, Wired T7-US POS Printer).

---

## 1. Bottom Layer Copper Strategy

1. **Primary Purpose of the Backside:**
   - Carry **high-current power & actuator traces** (`+12V`, `GND_PWR`, `PUMP_DRIVE`, `VALVE_DRIVE`, and `+5V` to `J6` Printer Power) with wide copper tracks (`1.0 mm – 2.0 mm`).
   - Provide a **split Ground Plane** (`GND` vs `GND_PWR`) that joins at **one single Star Ground point** at `J1.2 (-12V input)`.
   - Route horizontal/crossing signal lines orthogonal to top-layer vertical traces to minimize crosstalk.

2. **Keep-Out Zones (No Copper on Bottom Layer):**
   - **ESP32 Antenna Zone (Top Edge):** Leave a `15 mm × 25 mm` copper-free cutout directly beneath the ESP32 PCB antenna (no ground pour, no traces).

---

## 2. Backside Trace Widths & Routing Map

| Trace / Net | From &rarr; To (Bottom Layer Pads) | Width | Routing Rule |
| :--- | :--- | :--- | :--- |
| **`+12V`** | `J1.1` &rarr; `D1` &rarr; `C1 (+)` &rarr; `U4 (VIN+)` &rarr; `U2.8` | **2.0 mm** | Short, direct path along left/power edge; keep away from `U3` sensor |
| **`GND_PWR`** | `J1.2` &rarr; `C1 (-)` &rarr; `U4 (GND)` &rarr; `U2 (4,5,12,13)` &rarr; `J2.2` &rarr; `J3.2` &rarr; `BZ1.2` &rarr; `J6.1` | **2.0 mm / Pour** | Heavy bottom pour under `U2` (L293D) acts as a heatsink |
| **`+5V_PRINTER`** | `U4 (VOUT+)` &rarr; `C9 (+)` &rarr; `J6.2 (Printer VIN)` | **1.5 mm** | Dedicated wide branch so thermal printhead surges do not dip ESP32 `VIN` |
| **`+5V_LOGIC`** | `U4 (VOUT+)` &rarr; `C2 (+)` &rarr; `U1 (VIN)` &rarr; `U3 (VCC)` | **0.8 mm** | Separate branch from `U4` output cap `C2` |
| **`PUMP_DRIVE`** | `U2.3 (1Y)` &rarr; `D2 (K)` &rarr; `C5.1` &rarr; `J2.1 (Pump +)` | **1.5 mm** | Keep `D2` and `C5` pads right next to `J2` |
| **`VALVE_DRIVE`** | `U2.11 (3Y)` &rarr; `D3 (K)` &rarr; `C6.1` &rarr; `J3.1 (Valve +)` | **1.2 mm** | Direct 12V drive; keep `D3` and `C6` pads right next to `J3` |
| **`SPK_DRIVE`** | `U2.6 (2Y)` &rarr; `R3 (100R 1W)` &rarr; `C4 (100uF)` &rarr; `BZ1.1 (Spk +)` | **0.6 mm** | Safe current-limited AC-coupled drive for 5V speaker |
| **`TFT_SPI`** | `U1 (GPIO 4,5,16,18,23)` &rarr; `TFT1` | **0.25–0.3 mm** | Keep short and clean along center/top digital zone |
| **`PRINTER_TX / RX`** | `U1 (GPIO 13/14)` &rarr; `J5.3 / J5.2` | **0.3 mm** | Parallel bottom traces away from `J2` pump wire |
| **`PRESSURE_ADC`** | `U3 (VOUT)` &rarr; `R1/R2` &rarr; `D4 (K)` &rarr; `U1 (GPIO 34)` | **0.3 mm** | Guarded by clean `GND` pour; never cross `12V` or `PUMP_DRIVE` |
| **`I2C_SDA / SCL`** | `U1 (GPIO 21/22)` &rarr; `U5 (SDA/SCL)` | **0.25 mm** | Short, matched-length bottom traces on the sensor/RTC side |

---

## 3. Backside Assembly & Soldering Checklist

1. **Solder Mask & Silkscreen:**
   - Add bottom silkscreen labels next to every connector (`+12V`, `GND`, `PUMP +/-`, `VALVE +/-`, `SPK +/-`, `PRT_PWR`, `PRT_UART: DTR TX RX GND`, `TFT SPI`, `GZP191`) so probing from the back during bring-up is effortless.
   - Expose **Test Points (`TP1–TP5`)** on the bottom side for multimeter checks.
2. **Optional Heavy-Current Reinforcement (DIY / 1 oz Copper):**
   - Leave the solder mask **opened (tinned strips)** over the `+12V`, `GND_PWR`, `PUMP_DRIVE`, and `VALVE_DRIVE` bottom traces so you can flow extra solder or solder a `20 AWG` copper jumper wire if needed.
3. **Thermal Reliefs:**
   - Use **thermal relief spokes** on all through-hole `GND` pads (especially `U1`, `TFT1`, `U3`, `U5`) for easy hand soldering, while keeping `U2` (L293D) Pins `4, 5, 12, 13` directly connected to the copper pour for heat sinking.
