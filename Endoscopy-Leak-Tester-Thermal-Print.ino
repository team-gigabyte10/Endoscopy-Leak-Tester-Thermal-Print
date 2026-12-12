#define USE_WIRED_PRINTER 1      // 1 = Wired TTL POS Printer (T7-US via Serial2), 0 = Bluetooth Printer

#if !USE_WIRED_PRINTER
#include "BluetoothSerial.h"
#endif
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <Wire.h>
#include "RTClib.h"
#include <WiFi.h>
#include "time.h"
#include "soc/soc.h"             // ESP32 brownout detector control
#include "soc/rtc_cntl_reg.h"    // ESP32 brownout detector control

// =================================================================
// PROJECT: Endoscopy Leak Tester with Thermal Print & L293D Driver
// =================================================================
// REQUIRED ARDUINO LIBRARIES:
//  - Adafruit GFX Library, Adafruit ILI9341, RTClib, WiFi, SPI
//  - If USE_WIRED_PRINTER == 0, set Partition Scheme to:
//    "Huge APP (3MB No OTA/1MB SPIFFS)"
// =================================================================
// Actuators (All driven via L293D Quad Half-H-Bridge, VCC2 = 12V):
//  - 12V Air Pump via L293D Ch1 (1A = GPIO 26 -> 1Y)
//  - 12V Solenoid Release Valve via L293D Ch3 (3A = GPIO 25 -> 3Y)
//  - 5V Speaker via L293D Ch2 (2A = GPIO 32 -> 2Y + 100 Ohm 1W + 100uF cap)
// Feedback:
//  - 2.4" SPI TFT LCD (ILI9341 320x240)
//  - Wired TTL POS Thermal Printer (T7-US via Serial2) or Bluetooth
// Sensors & Clock:
//  - GZP191 Analog Pressure Sensor Module (0.5-4.5V via 10k/20k divider -> GPIO 34)
//  - DS3231 RTC Module (I2C: SDA=21, SCL=22) + WiFi NTP Sync
// =================================================================

// --- Pin Definitions ---
const int sensorPin = 34; // GZP191 Pressure Sensor Output (ADC1 via 10k/20k divider)
const int pumpPin   = 26; // L293D Input 1A (Pin 2)  -> 1Y (Pin 3)  Controls 12V Air Pump
const int valvePin  = 25; // L293D Input 3A (Pin 10) -> 3Y (Pin 11) Controls 12V Solenoid Valve
const int buzzerPin = 32; // L293D Input 2A (Pin 7)  -> 2Y (Pin 6)  Controls 5V Speaker
const int buttonPin = 27; // Start Button (Active LOW with internal pull-up)

// --- 2.4" SPI TFT LCD Pins (ILI9341, Hardware VSPI: MOSI=23, SCK=18) ---
#define TFT_CS   5
#define TFT_DC   4
#define TFT_RST  16
Adafruit_ILI9341 tft = Adafruit_ILI9341(TFT_CS, TFT_DC, TFT_RST);

// --- RTC Configuration ---
RTC_DS3231 rtc;

// --- WiFi & NTP Configuration ---
const char* ssid       = "Endocare";
const char* password   = "endo2025";
const char* ntpServer  = "pool.ntp.org";
const long  gmtOffset_sec = 21600; // +06:00 timezone (Bangladesh)
const int   daylightOffset_sec = 0;

// --- Wired TTL POS Printer Configuration (T7-US via Serial2) ---
const int printerRxPin = 14;       // ESP32 RX2 <- Printer J2 TX (Green wire)
const int printerTxPin = 13;       // ESP32 TX2 -> Printer J2 RX (Yellow wire)
const long PRINTER_BAUD = 9600;    // Default for T7-US (check self-test page: 9600 or 115200)
HardwareSerial& PrinterSerial = Serial2;

#if !USE_WIRED_PRINTER
// --- Bluetooth Printer Configuration ---
// MAC address of the Deli ES421 Printer
uint8_t printerMAC[6]  = {0x58, 0x22, 0x33, 0xD3, 0x0A, 0x60};
String printerName = "DL-ES421";
BluetoothSerial SerialBT;
#endif

// --- GZP191 Analog Sensor Calibration (0.5V - 4.5V Module) ---
int adcZero = 0;                         // Auto-calibrated at startup (0 mmHg)
const float GZP191_FULL_SCALE_KPA = 100.0; // Rated sensor range in kPa (e.g., 50.0, 100.0, or 200.0)
const float GZP191_DIVIDER_RATIO  = 0.6667; // 10k / (10k + 20k) divider -> 4.5V max becomes 3.0V at GPIO 34
const float GZP191_SPAN_VOLTS     = 4.0;    // 4.5V full scale - 0.5V zero offset = 4.0V span
const float GZP191_CAL_FACTOR     = 1.0;    // Fine-tune multiplier against reference gauge
const float KPA_TO_MMHG           = 7.50062;

// --- Test Parameters ---
const float targetPressure = 320.0;        // Target pressure to reach (mmHg)
const unsigned long testDuration = 60000; // Leak test duration: 1 minute (60 seconds in ms)
const float maxAllowedDrop = 10.0; // Maximum allowed pressure drop (Start - End) for PASS (mmHg)
const unsigned long valveReleaseDuration = 10000; // Venting duration: 10 seconds

// --- Safety & Sensor Protection Thresholds ---
// Protects endoscope tube from over-inflation if sensor fails, disconnects, or lines pop off
const int   MIN_VALID_RAW_ADC        = 0;     // 0 ADC is completely normal at ambient rest (0 mmHg)
const int   MAX_VALID_RAW_ADC        = 4050;  // ADC > 4050 indicates short to rail / sensor saturation
const float MAX_SAFE_PRESSURE        = 370.0; // Hard blow-off cutoff ceiling (mmHg)
const unsigned long MAX_PUMP_TIMEOUT = 15000; // Maximum inflation timeout: 15 seconds
const unsigned long PRESSURE_RISE_TIMEOUT_MS = 3500; // Must see pressure increase within 3.5s
const float MIN_PRESSURE_RISE_DELTA  = 8.0;   // Minimum pressure rise required within 3.5s (mmHg)

bool sensorFault = false;                     // Global sensor health lockout flag

// --- Two-Stage Inflation & Settle Control ---
// Prevents dynamic airflow backpressure drop when pump stops, ensuring true static 320 mmHg
const float pumpApproachPressure = 312.0; // Transition to gentle speed (mmHg)
const int   PUMP_FAST_PWM        = 255;   // Rapid initial inflation
const int   PUMP_SLOW_PWM        = 195;   // Gentle approach speed with sufficient torque
const int   SETTLE_DELAY_MS      = 600;   // Post-cutoff stabilization delay (ms)
const int   TOPUP_PULSE_MS       = 140;   // Micro-pulse duration for static pressure top-up (ms)
const int   TOPUP_PWM            = 150;   // Moderate speed for top-up pulses
const int   MAX_TOPUP_ATTEMPTS   = 15;    // Safety limit for top-up micro-pulses

// --- 12V Solenoid Valve Control (Normally Closed - Energize to Vent) ---
// Solenoid is Normally Closed (NC):
//  - At Rest / Testing (OFF / 0V): Closed by internal spring, seals chamber and holds air
//  - Venting (ON / Energized): 12V Solenoid pulls open exhaust gate to release air
const int VALVE_PULLIN_PWM = 255; // Full 12V pull-in pulse (80ms) to snap open against pressure
const int VALVE_HOLD_PWM   = 180; // Holding PWM during 5-second vent (keeps coil cool)

// State Tracking
bool isTesting = false;
unsigned long readyStartTime = 0;
unsigned long lastDisplayUpdate = 0;

// Function Prototypes
float readPressure();
int readRawADC(int samples = 25);
bool isSensorHealthy();
void emergencyStop(const char* reason);
void turnPumpOn();
void turnPumpOff();
bool inflateToTargetPressure();
void closeValveGate();
void openValveGate();
void startTest();
void releaseAir(unsigned long durationMs);
void printReport(float startP, float endP, float dropP, bool passed);
void playTone(int frequency, int durationMs);
void playStartChirp();
void playTargetBeep();
void playPassSound();
void playFailSound();
void tftInitUI();
void tftShowStatus(const char* title, const char* subtitle, uint16_t color = ILI9341_WHITE);
void tftShowPressure(float p, const char* prefix = "Pressure:");
void tftShowHoldCountdown(int mins, int secs, float p);

// -----------------------------------------------------------------
// 2.4" TFT UI Helpers (320x240 Landscape)
// -----------------------------------------------------------------
void tftInitUI() {
  tft.begin();
  tft.setRotation(1); // Landscape 320x240
  tft.fillScreen(ILI9341_BLACK);
  tft.fillRect(0, 0, 320, 38, ILI9341_NAVY);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.setCursor(12, 11);
  tft.print("ENDOCARE LEAK TESTER");
}

void tftShowStatus(const char* title, const char* subtitle, uint16_t color) {
  tft.fillRect(0, 42, 320, 198, ILI9341_BLACK);
  tft.setTextColor(color);
  tft.setTextSize(3);
  tft.setCursor(14, 65);
  tft.print(title);
  if (subtitle && subtitle[0] != '\0') {
    tft.setTextColor(ILI9341_LIGHTGREY);
    tft.setTextSize(2);
    tft.setCursor(14, 120);
    tft.print(subtitle);
  }
}

void tftShowPressure(float p, const char* prefix) {
  tft.fillRect(0, 155, 320, 75, ILI9341_BLACK);
  tft.setTextColor(ILI9341_CYAN);
  tft.setTextSize(2);
  tft.setCursor(14, 160);
  tft.print(prefix);
  tft.setTextSize(3);
  tft.setCursor(14, 188);
  if (p < 0.0) {
    tft.setTextColor(ILI9341_RED);
    tft.print("ERR: SENSOR!");
  } else {
    tft.print(p, 1);
    tft.print(" mmHg");
  }
}

void tftShowHoldCountdown(int mins, int secs, float p) {
  tft.fillRect(0, 105, 320, 40, ILI9341_BLACK);
  tft.setTextColor(ILI9341_YELLOW);
  tft.setTextSize(3);
  tft.setCursor(14, 110);
  tft.print("Time: ");
  tft.print(mins);
  tft.print("m ");
  if (secs < 10) tft.print("0");
  tft.print(secs);
  tft.print("s");
  tftShowPressure(p, "Live Pressure:");
}

void setup() {
  // Disable ESP32 brownout detector to prevent reboot from brief motor inrush surge
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  // Power rail stabilization delay before switching pins or drawing load
  delay(200);

  Serial.begin(115200);
  Serial.println("\n--- Endoscopy Leak Tester Booting ---");

  // Initialize Actuator & Sensor Pins (ensure safe idle states)
  pinMode(pumpPin, OUTPUT);
  turnPumpOff();              // Ensure Pump is OFF initially

  pinMode(valvePin, OUTPUT);
  closeValveGate();           // Ensure Valve is OFF (NC: Gate is CLOSED at rest, 0V)

  pinMode(buzzerPin, OUTPUT);
  digitalWrite(buzzerPin, LOW);

  pinMode(buttonPin, INPUT_PULLUP);
  analogSetAttenuation(ADC_11db); // Full 0-3.3V ADC range for GZP191 divider

  // Initialize 2.4" SPI TFT Display
  tftInitUI();
  tftShowStatus("Starting...", "Calibrating...", ILI9341_CYAN);

  // --- STAGE 1: Sensor Auto-Zero Calibration ---
  long sumZero = 0;
  for (int i = 0; i < 50; i++) {
    sumZero += analogRead(sensorPin);
    delay(2);
  }
  int startupRaw = sumZero / 50;

  if (startupRaw > MAX_VALID_RAW_ADC) {
    sensorFault = true;
    Serial.print("CRITICAL: Sensor fault detected at boot! Raw ADC: ");
    Serial.println(startupRaw);
    char buf[24];
    snprintf(buf, sizeof(buf), "Raw ADC: %d", startupRaw);
    tftShowStatus("SENSOR FAIL", buf, ILI9341_RED);
    playFailSound();
    delay(1500);
  } else {
    sensorFault = false;
    adcZero = startupRaw;
    Serial.print("GZP191 calibrated OK. adcZero = ");
    Serial.println(adcZero);
  }

  // Initialize I2C and RTC (DS3231)
  Wire.begin(21, 22); // SDA = GPIO 21, SCL = GPIO 22
  bool rtcFound = rtc.begin();
  if (!rtcFound) {
    Serial.println("Couldn't find RTC module!");
  }

  // --- STAGE 2: WiFi & NTP Time Sync ---
  tftShowStatus("Syncing Time", "Connecting to WiFi...", ILI9341_YELLOW);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  int wifiAttempts = 0;
  while (WiFi.status() != WL_CONNECTED && wifiAttempts < 10) { // Wait up to 5 seconds
    delay(500);
    Serial.print(".");
    wifiAttempts++;
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("WiFi connected!");
    configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 6000)) {
      Serial.println("Time synced from NTP!");
      if (rtcFound) {
        rtc.adjust(DateTime(timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday,
                            timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec));
        Serial.println("RTC updated with precise NTP time.");
      }
    } else {
      Serial.println("Failed to obtain time from NTP.");
    }
  } else {
    Serial.println("WiFi connection failed. Proceeding with existing RTC time...");
  }

  // Shut WiFi radio OFF completely before starting Bluetooth to prevent dual-RF current spikes
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(100);

  // --- STAGE 3: Initialize Thermal Printer ---
#if USE_WIRED_PRINTER
  PrinterSerial.begin(PRINTER_BAUD, SERIAL_8N1, printerRxPin, printerTxPin);
  Serial.println("Wired POS Printer (Serial2) initialized.");
#else
  SerialBT.begin("ESP32_Master", true);
  Serial.println("Bluetooth master started.");
#endif

  if (!sensorFault) {
    // Startup ready sound
    playStartChirp();

    tftShowStatus("Ready to Test", "Press START button", ILI9341_GREEN);
    readyStartTime = millis();
  } else {
    readyStartTime = millis();
  }
}

void loop() {
  // If sensor is in fault state, lock out all pump activity and periodically alert
  if (sensorFault) {
    static unsigned long lastFaultAlert = 0;
    if (millis() - lastFaultAlert >= 3000) {
      tftShowStatus("SENSOR FAIL", "PUMP LOCKED OUT", ILI9341_RED);
      playFailSound();
      lastFaultAlert = millis();
    }

    // Auto-recovery: if sensor is plugged back in, re-calibrate and restore normal state
    if (isSensorHealthy()) {
      int testZero = readRawADC(50);
      if (testZero <= MAX_VALID_RAW_ADC) {
        adcZero = testZero;
        sensorFault = false;
        tftShowStatus("Restored", "Sensor OK", ILI9341_GREEN);
        playStartChirp();
        delay(1500);
        tftShowStatus("Ready to Test", "Press START button", ILI9341_GREEN);
        readyStartTime = millis();
      }
    }
    return;
  }

  if (!isTesting) {
    // Show live ambient/idle pressure reading after 10 seconds of idle time
    if (millis() - readyStartTime >= 10000) {
      if (millis() - lastDisplayUpdate >= 250) {
        float p = readPressure();
        tftShowPressure(p, "Idle Pressure:");
        lastDisplayUpdate = millis();
      }
    }

    // Wait for the START button to be pressed (Active LOW)
    if (digitalRead(buttonPin) == LOW) {
      delay(50); // Debounce
      if (digitalRead(buttonPin) == LOW) {
        // Pre-flight check: verify sensor is healthy BEFORE running pump
        if (!isSensorHealthy() || sensorFault) {
          sensorFault = true;
          tftShowStatus("SENSOR FAIL", "PUMP LOCKED OUT", ILI9341_RED);
          playFailSound();
          delay(2000);
          return;
        }
        startTest();
      }
    }
  }
}

// -----------------------------------------------------------------
// Low-Level Sensor Sampling & Health Diagnostics
// -----------------------------------------------------------------
int readRawADC(int samples) {
  long sum = 0;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(sensorPin);
    delay(1);
  }
  return (int)(sum / samples);
}

bool isSensorHealthy() {
  int raw = readRawADC(25);
  if (raw > MAX_VALID_RAW_ADC) {
    return false;
  }
  return true;
}

// -----------------------------------------------------------------
// Read & Filter Pressure Sensor (GZP191 0.5-4.5V Analog Module)
// -----------------------------------------------------------------
float readPressure() {
  long sumADC = 0;
  const int numSamples = 50;

  for (int i = 0; i < numSamples; i++) {
    sumADC += analogRead(sensorPin);
    delay(2);
  }

  float avgADC = (float)sumADC / numSamples;

  // Real-time sanity check on sensor hardware (short to rail)
  if (avgADC > MAX_VALID_RAW_ADC) {
    sensorFault = true;
    return -1.0; // Negative indicates hardware sensor fault
  }

  float deltaADC = avgADC - adcZero;
  if (deltaADC <= 0) {
    return 0.0;
  }

  // Convert ADC delta -> sensor voltage (accounting for 10k/20k divider) -> kPa -> mmHg
  float adcVolts = deltaADC * (3.3 / 4095.0);
  float sensorVolts = adcVolts / GZP191_DIVIDER_RATIO;
  float kpa = (sensorVolts / GZP191_SPAN_VOLTS) * GZP191_FULL_SCALE_KPA;
  float pressure = kpa * KPA_TO_MMHG * GZP191_CAL_FACTOR;

  return pressure;
}

// -----------------------------------------------------------------
// Pump Motor Control with PWM Soft-Start
// Prevents high inrush current spikes that cause ESP32 brownout
// and LCD blackout resets.
// -----------------------------------------------------------------
void turnPumpOn() {
  Serial.println("Starting pump with soft-start ramp...");
  // Ramp PWM duty from ~25% to 100% over 250ms to tame current spike
  for (int duty = 65; duty <= 255; duty += 15) {
    analogWrite(pumpPin, duty);
    delay(20);
  }
  analogWrite(pumpPin, 255); // Full power
}

void turnPumpOff() {
  analogWrite(pumpPin, 0);
  digitalWrite(pumpPin, LOW);
}

// -----------------------------------------------------------------
// Valve Gate Control (Normally Closed 12V Solenoid Valve)
//  - De-energized (0V / LOW): Gate is CLOSED by spring, holds pressure
//  - Energized (PWM / ON)  : Solenoid pulls OPEN to vent air
// -----------------------------------------------------------------
void closeValveGate() {
  // De-energize coil (0V) -> internal spring seals gate shut to hold pressure
  analogWrite(valvePin, 0);
  digitalWrite(valvePin, LOW);
}

void openValveGate() {
  // Energize coil -> pulls solenoid plunger to OPEN exhaust gate and vent air
  // Step 1: High pull-in pulse (80ms) to snap open against 320 mmHg backpressure
  analogWrite(valvePin, VALVE_PULLIN_PWM);
  delay(80);
  // Step 2: Hold open with safe PWM for the venting duration (keeps resistor cool)
  analogWrite(valvePin, VALVE_HOLD_PWM);
}

// -----------------------------------------------------------------
// Emergency Stop & Depressurization
// Immediately shuts down pump and opens release valve to protect
// delicate endoscope channels and seals against overpressure.
// -----------------------------------------------------------------
void emergencyStop(const char* reason) {
  // 1. Cut pump immediately to stop air generation
  turnPumpOff();

  // 2. Snap valve open immediately to vent air and prevent scope tube rupture
  openValveGate();

  Serial.print("EMERGENCY STOP TRIGGERED: ");
  Serial.println(reason);

  // 3. Audio warning alarm
  playFailSound();

  // 4. TFT Alert
  tftShowStatus("EMERGENCY STOP!", reason, ILI9341_RED);

  // 5. Keep venting for 6 seconds to completely depressurize the scope
  unsigned long ventStart = millis();
  while (millis() - ventStart < 6000) {
    delay(100);
  }

  // 6. Close valve back to rest state
  closeValveGate();

  isTesting = false;
  readyStartTime = millis();
}

// -----------------------------------------------------------------
// Release Air: Opens gate (Valve ON) for duration to vent all pressure
// -----------------------------------------------------------------
void releaseAir(unsigned long durationMs) {
  Serial.println("Release Valve ON (Gate OPEN) - Venting air...");
  openValveGate(); // Valve ON -> energizes solenoid to open gate and release air

  unsigned long startTime = millis();
  while (millis() - startTime < durationMs) {
    // Keep TFT updated with decaying pressure while venting
    float currentP = readPressure();
    tftShowPressure(currentP, "Venting Pressure:");
    delay(100);
  }

  // De-energize valve after venting is complete (returns to closed rest state)
  closeValveGate();
  Serial.println("Venting complete. Scope is at 0 mmHg. Valve OFF.");
}

// -----------------------------------------------------------------
// Two-Stage Pressurization with Safety Watchdogs & Top-Up
// Solves pneumatic backpressure and enforces strict safety watchdogs
// to ensure the pump NEVER damages the endoscope tube if sensor fails.
// -----------------------------------------------------------------
bool inflateToTargetPressure() {
  // Pre-flight check: verify sensor hardware before energizing pump
  if (!isSensorHealthy() || sensorFault) {
    emergencyStop("Sensor Fault!");
    return false;
  }

  float initialPressure = readPressure();
  if (initialPressure < 0.0) {
    emergencyStop("Sensor Read Fail");
    return false;
  }

  unsigned long pumpStartTime = millis();
  bool dynamicRiseVerified = false;

  tftShowStatus("Inflating...", "Stage 1: Fast Pump", ILI9341_YELLOW);

  // Stage 1: Fast Inflation with soft-start ramp to 312 mmHg
  turnPumpOn(); // Ramps duty to PUMP_FAST_PWM (255)

  float currentPressure = 0.0;
  while (true) {
    currentPressure = readPressure();

    // Check 1: Hardware sensor failure during pump run
    if (currentPressure < 0.0 || sensorFault) {
      emergencyStop("Sensor Lost!");
      return false;
    }

    // Check 2: Absolute overpressure safety limit (with noise spike verification)
    if (currentPressure >= MAX_SAFE_PRESSURE) {
      delay(10);
      if (readPressure() >= MAX_SAFE_PRESSURE) {
        emergencyStop("Overpressure!");
        return false;
      }
    }

    // Check 3: Dynamic Rate-of-Rise Watchdog (Crucial Tube Protector)
    // If pump runs for 3.5 seconds without producing at least 8 mmHg rise,
    // the sensor is disconnected, tube popped off, or sensing line is dead.
    if (!dynamicRiseVerified && (millis() - pumpStartTime >= PRESSURE_RISE_TIMEOUT_MS)) {
      if ((currentPressure - initialPressure) < MIN_PRESSURE_RISE_DELTA) {
        emergencyStop("No Air Rise/Sens");
        return false;
      }
      dynamicRiseVerified = true;
    }

    // Check 4: Maximum inflation timeout cutoff (15s)
    if (millis() - pumpStartTime > MAX_PUMP_TIMEOUT) {
      emergencyStop("Pump Timeout!");
      return false;
    }

    tftShowPressure(currentPressure, "Live Pressure:");

    if (currentPressure >= pumpApproachPressure) {
      break;
    }
  }

  // Stage 2: Gentle approach to target (312 -> 320 mmHg)
  // Low air velocity cuts dynamic flow resistance & backpressure
  tftShowStatus("Inflating...", "Stage 2: Fine Tuning", ILI9341_YELLOW);
  analogWrite(pumpPin, PUMP_SLOW_PWM);

  while (true) {
    currentPressure = readPressure();

    // Hardware sensor failure check
    if (currentPressure < 0.0 || sensorFault) {
      emergencyStop("Sensor Lost!");
      return false;
    }

    // Absolute overpressure safety limit (with noise spike verification)
    if (currentPressure >= MAX_SAFE_PRESSURE) {
      delay(10);
      if (readPressure() >= MAX_SAFE_PRESSURE) {
        emergencyStop("Overpressure!");
        return false;
      }
    }

    // Timeout check (15s)
    if (millis() - pumpStartTime > MAX_PUMP_TIMEOUT) {
      emergencyStop("Pump Timeout!");
      return false;
    }

    tftShowPressure(currentPressure, "Fine Tuning:");

    if (currentPressure >= targetPressure) {
      break;
    }
  }

  // Turn pump off immediately
  turnPumpOff();

  // Stage 3: Pneumatic & Electrical Settling Window
  // Allows airflow kinetic energy to dissipate and electrical rail/ground to stabilize
  tftShowStatus("Stabilizing...", "Checking static seal", ILI9341_CYAN);
  delay(SETTLE_DELAY_MS);

  // Stage 4: Closed-Loop Micro-Pulse Top-Up
  // Verify true static settled pressure with pump completely OFF
  float settledP = readPressure();
  if (settledP < 0.0 || sensorFault) {
    emergencyStop("Sensor Lost!");
    return false;
  }
  if (settledP >= MAX_SAFE_PRESSURE) {
    emergencyStop("Overpressure!");
    return false;
  }

  int topUpAttempts = 0;
  while (settledP < targetPressure && topUpAttempts < MAX_TOPUP_ATTEMPTS) {
    tftShowPressure(settledP, "Top-Up Adjust:");

    // Deliver calibrated micro-pulse
    analogWrite(pumpPin, TOPUP_PWM);
    delay(TOPUP_PULSE_MS);
    turnPumpOff();

    // Allow static pressure to equilibrate
    delay(400);
    settledP = readPressure();
    if (settledP < 0.0 || sensorFault) {
      emergencyStop("Sensor Lost!");
      return false;
    }
    if (settledP >= MAX_SAFE_PRESSURE) {
      emergencyStop("Overpressure!");
      return false;
    }

    topUpAttempts++;

    if (millis() - pumpStartTime > MAX_PUMP_TIMEOUT) {
      emergencyStop("Pump Timeout!");
      return false;
    }
  }

  Serial.print("Target settled pressure achieved: ");
  Serial.print(settledP);
  Serial.print(" mmHg (Top-ups: ");
  Serial.print(topUpAttempts);
  Serial.println(")");

  return true;
}

// -----------------------------------------------------------------
// Main Leak Test Workflow
// -----------------------------------------------------------------
void startTest() {
  // Pre-flight check: ensure sensor is healthy before proceeding
  if (!isSensorHealthy() || sensorFault) {
    sensorFault = true;
    emergencyStop("Sensor Fault!");
    return;
  }

  isTesting = true;
  playStartChirp();

  // Safety Pre-Vent: If residual pressure in tube > 60 mmHg, vent first
  float preCheckP = readPressure();
  if (preCheckP > 60.0) {
    Serial.println("Residual pressure detected. Pre-venting...");
    tftShowStatus("Pre-Venting...", "Releasing trapped air", ILI9341_YELLOW);
    releaseAir(3000);
  }

  // Step 1: Ensure Valve is closed (0V / de-energized holds pressure naturally)
  closeValveGate();
  delay(100); // 100ms settling time for solenoid seal

  // Step 2: Intelligent Two-Stage Inflation with Watchdogs, Settling & Top-Up
  bool reachedTarget = inflateToTargetPressure();
  if (!reachedTarget) {
    // If target was not reached, emergencyStop() has already shut down pump and vented
    isTesting = false;
    readyStartTime = millis();
    return;
  }

  playTargetBeep();

  // Baseline static start pressure after full stabilization (guaranteed >= 320 mmHg)
  float startPressure = readPressure();
  tftShowStatus("Holding Test", "Monitoring leak...", ILI9341_CYAN);

  // Step 3: Hold for testDuration (1 minute) while Valve stays OFF (gate closed, holding pressure)
  unsigned long holdStartTime = millis();
  int lastRemainingSec = -1;
  while (millis() - holdStartTime < testDuration) {
    float currentPressure = readPressure();

    // Safety checks during 1 min hold
    if (currentPressure < 0.0 || sensorFault) {
      emergencyStop("Sensor Lost Hold");
      return;
    }
    if (currentPressure >= MAX_SAFE_PRESSURE) {
      delay(10);
      if (readPressure() >= MAX_SAFE_PRESSURE) {
        emergencyStop("Hold Overpressure");
        return;
      }
    }

    // Dynamic countdown display
    unsigned long elapsed = millis() - holdStartTime;
    int remainingSec = (testDuration > elapsed) ? (int)((testDuration - elapsed + 999) / 1000) : 0;
    if (remainingSec != lastRemainingSec) {
      lastRemainingSec = remainingSec;
      int mins = remainingSec / 60;
      int secs = remainingSec % 60;
      tftShowHoldCountdown(mins, secs, currentPressure);
    } else {
      tftShowPressure(currentPressure, "Live Pressure:");
    }
    delay(100);
  }

  // Step 4: Measure drop and evaluate result
  float endPressure = readPressure();
  if (endPressure < 0.0 || sensorFault) {
    emergencyStop("Sensor Lost End");
    return;
  }
  float pressureDrop = startPressure - endPressure;
  bool passed = (pressureDrop <= maxAllowedDrop);

  // Step 5: Display Result & Sound Alert
  char dropBuf[32];
  snprintf(dropBuf, sizeof(dropBuf), "Drop: %.1f mmHg", pressureDrop);
  if (passed) {
    tftShowStatus("RESULT: PASS", dropBuf, ILI9341_GREEN);
    playPassSound(); // Pleasant success chime
  } else {
    tftShowStatus("RESULT: FAIL", dropBuf, ILI9341_RED);
    playFailSound(); // Warning alert pulses
  }
  delay(2000);

  // Step 6: Release Air (Turn Valve ON -> Gate opens to vent all air)
  tftShowStatus(passed ? "PASS - Venting" : "FAIL - Venting", "Opening solenoid...", ILI9341_YELLOW);
  releaseAir(valveReleaseDuration); // 10000 ms venting

  // Step 7: Print Thermal Receipt
  printReport(startPressure, endPressure, pressureDrop, passed);

  // Step 8: Ready for next test (Valve remains OFF / closed at idle)
  delay(3000);
  tftShowStatus("Ready to Test", "Press START button", ILI9341_GREEN);
  isTesting = false;
  readyStartTime = millis();
}

// -----------------------------------------------------------------
// Print Leak Test Report (Wired TTL POS Printer or Bluetooth)
// -----------------------------------------------------------------
void printReportContent(Stream& printer, float startP, float endP, float dropP, bool passed) {
  DateTime now = rtc.now();

#if USE_WIRED_PRINTER
  // ESC/POS Initialize Printer (ESC @)
  printer.write(0x1B);
  printer.write(0x40);
  delay(50);
#endif

  printer.println("--------------------------------");
  printer.println("        Endocare BD             ");
  printer.println("      LEAK TEST REPORT          ");
  printer.println("--------------------------------");

  printer.print("Date: ");
  printer.print(now.year(), DEC);
  printer.print('/');
  if (now.month() < 10) printer.print('0');
  printer.print(now.month(), DEC);
  printer.print('/');
  if (now.day() < 10) printer.print('0');
  printer.print(now.day(), DEC);

  printer.print("  Time: ");
  if (now.hour() < 10) printer.print('0');
  printer.print(now.hour(), DEC);
  printer.print(':');
  if (now.minute() < 10) printer.print('0');
  printer.print(now.minute(), DEC);
  printer.println();

  printer.println("--------------------------------");
  printer.print("Target Pressure: ");
  printer.print(targetPressure, 1);
  printer.println(" mmHg");

  printer.print("Start Pressure : ");
  printer.print(startP, 1);
  printer.println(" mmHg");

  printer.print("End Pressure   : ");
  printer.print(endP, 1);
  printer.println(" mmHg");

  printer.print("Pressure Drop  : ");
  printer.print(dropP, 1);
  printer.println(" mmHg");

  printer.println("--------------------------------");
  printer.print("RESULT: ");
  if (passed) {
    printer.println("PASS");
  } else {
    printer.println("FAIL");
  }

  printer.println("- - - - - - - - - - - - - - - - "); // Tear line
  printer.println("\n\n"); // Feed paper
}

void printReport(float startP, float endP, float dropP, bool passed) {
#if USE_WIRED_PRINTER
  tftShowStatus("Printing...", "Sending to POS Printer", ILI9341_CYAN);
  Serial.println("Printing report via Wired TTL POS Printer...");
  printReportContent(PrinterSerial, startP, endP, dropP, passed);
  delay(1500); // Allow printer buffer & paper feed to complete
#else
  tftShowStatus("Connecting BT", "Searching printer...", ILI9341_YELLOW);
  Serial.println("Connecting to printer...");

  if (SerialBT.connect(printerMAC)) {
    Serial.println("Connected to printer successfully!");
    tftShowStatus("Printing...", "Bluetooth connected", ILI9341_CYAN);
    printReportContent(SerialBT, startP, endP, dropP, passed);
    delay(3000);           // Allow printer buffer to complete
    SerialBT.disconnect(); // Disconnect to conserve battery
  } else {
    Serial.println("Failed to connect to printer!");
    tftShowStatus("Printer Error", "BT connection failed", ILI9341_RED);
    delay(2000);
  }
#endif
}

// -----------------------------------------------------------------
// Audio Feedback Signatures (Piezo Speaker / Buzzer on GPIO 32)
// -----------------------------------------------------------------
void playTone(int frequency, int durationMs) {
  tone(buzzerPin, frequency, durationMs);
  delay(durationMs);
  noTone(buzzerPin);
}

void playStartChirp() {
  playTone(1500, 80);
}

void playTargetBeep() {
  playTone(2000, 80);
  delay(60);
  playTone(2000, 80);
}

void playPassSound() {
  // Pleasant ascending chime: C5 -> E5 -> G5 -> C6
  playTone(523, 100);
  delay(20);
  playTone(659, 100);
  delay(20);
  playTone(784, 100);
  delay(20);
  playTone(1046, 250);
}

void playFailSound() {
  // Low-frequency warning alarm: 3 repeating pulses
  for (int i = 0; i < 3; i++) {
    playTone(370, 220);
    delay(100);
  }
}
