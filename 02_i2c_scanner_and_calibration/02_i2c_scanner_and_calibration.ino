/*
 * 02_i2c_scanner_and_calibration.ino
 * ---------------------------------------------------------------------------
 * An interactive Serial tool (115200 baud, line ending "Newline") that:
 *
 *   1. Scans the I2C bus at boot and prints your LCD's exact address
 *      (usually 0x27 or 0x3F), then writes test text on the LCD:
 *        row 1: "LCD OK at 0x27"
 *        row 2: live pH voltage and temperature, e.g. "A0 2.512V T23.4"
 *   2. Every 2 s prints the median-of-30 voltage on A0 (pH) and A1 (TDS),
 *      plus the DS18B20 water temperature on D2.
 *   3. Records calibration points when you type a key, then prints the exact
 *      lines to paste into 03_hydroponics_main/calibration.h.
 *
 * Keys (type the letter, then Enter):
 *   6  probe is in pH 6.86 buffer, reading is steady -> record V_686
 *   4  probe is in pH 4.01 buffer, reading is steady -> record V_401
 *   e  TDS probe + temperature probe in 1413 uS/cm solution -> record EC K
 *   g  toggle TDS power gating on D9 (interference test, see README)
 *   s  scan the I2C bus again
 *   w  check whether the LCD's SDA/SCL wires reach A4/A5
 *   p  pause / resume the live readout
 *   h  help
 *
 * It reads the sensors EXACTLY like the main firmware does (TDS board OFF
 * while pH is read, same 30-sample median, same timing), so the voltages you
 * record here are the voltages the main firmware will see.
 *
 * Safety: buzzer kept silent, D4-D7 relay inputs held HIGH (= pumps OFF).
 * ---------------------------------------------------------------------------
 */

#include <Arduino.h>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <LiquidCrystal_I2C.h>
#include "sensor_math.h"
#include "median_sampler.h"

// ---- Pins (same as the main firmware) --------------------------------------
const uint8_t PIN_PH_ANALOG  = A0;
const uint8_t PIN_TDS_ANALOG = A1;
const uint8_t PIN_TDS_POWER  = 9;
const uint8_t PIN_ONE_WIRE   = 2;
const uint8_t PIN_BUZZER     = 8;
const uint8_t RELAY_PINS[]   = {4, 5, 6, 7};

// ---- Must match 03_hydroponics_main/calibration.h ---------------------------
const float ADC_VREF_V         = 5.00f;
const float ADC_MAX_COUNT      = 1023.0f;
const float PH_BUFFER_686      = 6.86f;
const float PH_BUFFER_401      = 4.01f;
const float EC_CAL_SOLUTION_MS = 1.413f;  // 1413 uS/cm calibration solution
const float EC_TEMP_COEFF      = 0.02f;   // 2 % per degree C

// ---- Timing (same as the main firmware's config.h) --------------------------
const uint32_t CYCLE_PERIOD_MS   = 2000UL;
const uint8_t  MEDIAN_SAMPLES    = 30;
const uint16_t SAMPLE_SPACING_MS = 5;
const uint32_t PH_SETTLE_MS      = 500UL;
const uint32_t TDS_SETTLE_MS     = 1000UL;
const uint8_t  TEMP_BITS         = 12;     // 0.0625 C steps, 750 ms per conversion
const float    TEMP_MIN_VALID_C  = 0.0f;
const float    TEMP_MAX_VALID_C  = 50.0f;

// ---- Calibration capture ----------------------------------------------------
const uint8_t HISTORY_LEN     = 5;        // average the last 5 readings (~10 s)
const float   STABLE_SPREAD_V = 0.010f;   // > 10 mV wander = not settled yet
const float   MIN_PH_SWING_V  = 0.10f;    // 6.86 vs 4.01 must differ by >= 100 mV

// ---- Types (declared before any function, for the Arduino preprocessor) ----
enum class Phase : uint8_t { Idle, PhSettle, PhSampling, TdsSettle, TdsSampling };
// Why the last temperature reading failed (printed after "TEMP ERR").
enum class TempErr : uint8_t { None, NotFound, NotReady, NoReply, PowerOn85, OutOfRange };

struct Sample {
  float    phRaw;
  float    phVolts;
  uint16_t phSpread;
  float    tdsRaw;
  float    tdsVolts;
  uint16_t tdsSpread;
  float    tempC;
  bool     tempValid;
};

// ---- Hardware objects -------------------------------------------------------
OneWire           oneWire(PIN_ONE_WIRE);
DallasTemperature tempBus(&oneWire);
DeviceAddress     tempAddr;
MedianSampler<MEDIAN_SAMPLES> sampler;
LiquidCrystal_I2C* lcd = nullptr;          // set once an LCD is found

// ---- State ------------------------------------------------------------------
Phase    phase           = Phase::Idle;
uint32_t phaseSinceMs    = 0;
uint32_t cycleStartMs    = 0;
uint32_t tdsOffSinceMs   = 0;
bool     tdsGating       = true;   // true = TDS board OFF while pH is read
bool     paused          = false;

bool     tempFound       = false;
bool     tempPending     = false;
uint32_t tempRequestedMs = 0;
float    lastTempC       = 25.0f;
bool     lastTempValid   = false;
TempErr  tempErr         = TempErr::NotFound;
float    lastRawTempC    = 0.0f;

Sample   current;
Sample   history[HISTORY_LEN];
uint8_t  historyCount    = 0;
uint8_t  historyNext     = 0;

bool     haveV686 = false;
bool     haveV401 = false;
float    v686     = 0.0f;
float    v401     = 0.0f;
float    ecK      = 1.0f;
bool     haveEcK  = false;

// =============================================================================
//  Small print helpers
// =============================================================================
static void printFixed(float value, int8_t width, uint8_t decimals) {
  char buf[16];
  dtostrf(value, width, decimals, buf);
  Serial.print(buf);
}

static void printHex2(uint8_t value) {
  Serial.print(F("0x"));
  if (value < 0x10) Serial.print('0');
  Serial.print(value, HEX);
}

static void printHelp() {
  Serial.println(F("#"));
  Serial.println(F("# Keys (type the letter, then Enter):"));
  Serial.println(F("#   6  record pH 6.86 buffer voltage (wait until the reading is steady)"));
  Serial.println(F("#   4  record pH 4.01 buffer voltage"));
  Serial.println(F("#   e  record EC factor K in 1413 uS/cm solution (temp probe in same cup)"));
  Serial.println(F("#   g  toggle TDS power gating on D9 (interference test)"));
  Serial.println(F("#   s  scan the I2C bus again"));
  Serial.println(F("#   w  check the LCD data wires (SDA on A4, SCL on A5)"));
  Serial.println(F("#   p  pause / resume the live readout"));
  Serial.println(F("#   h  this help"));
  Serial.println(F("#"));
}

// =============================================================================
//  I2C scan
// =============================================================================
static void describeI2cAddress(uint8_t addr) {
  if (addr >= 0x20 && addr <= 0x27) {
    Serial.print(F("PCF8574 I/O expander -> almost certainly your LCD backpack"));
  } else if (addr >= 0x38 && addr <= 0x3F) {
    Serial.print(F("PCF8574A I/O expander -> almost certainly your LCD backpack"));
  } else if (addr == 0x68) {
    Serial.print(F("DS3231 / DS1307 real-time clock"));
  } else if (addr == 0x57) {
    Serial.print(F("AT24C32 EEPROM (sits on most DS3231 clock modules)"));
  } else {
    Serial.print(F("unknown device"));
  }
}

// Scans every I2C address and returns the LCD's address (0 = no LCD found).
static uint8_t scanI2c() {
  Serial.println(F("# ---- I2C scan (0x01-0x7E) ----"));
  uint8_t found = 0;
  uint8_t lcdAddr = 0;
  uint8_t busErrors = 0;

  for (uint8_t addr = 1; addr < 0x7F; ++addr) {
    Wire.beginTransmission(addr);
    const uint8_t result = Wire.endTransmission();
    if (result == 0) {
      ++found;
      Serial.print(F("#   found "));
      printHex2(addr);
      Serial.print(F("  "));
      describeI2cAddress(addr);
      Serial.println();
      const bool isLcd = (addr >= 0x20 && addr <= 0x27) || (addr >= 0x38 && addr <= 0x3F);
      if (isLcd && lcdAddr == 0) lcdAddr = addr;
    } else if (result == 4 || result == 5) {  // 4 = bus error, 5 = timeout
      Wire.clearWireTimeoutFlag();
      if (++busErrors >= 3) {
        Serial.println(F("#   I2C bus is stuck. Check SDA->A4, SCL->A5, and that GND is shared."));
        break;
      }
    }
  }

  if (found == 0) {
    Serial.println(F("#   nothing found. Check the 4 LCD wires: GND, VCC(5V), SDA->A4, SCL->A5."));
  } else if (lcdAddr != 0) {
    Serial.print(F("#   LCD address = "));
    printHex2(lcdAddr);
    Serial.println();
    Serial.println(F("#   Optional: put this in 03_hydroponics_main/config.h"));
    Serial.print(F("#     constexpr uint8_t LCD_I2C_ADDRESS = "));
    printHex2(lcdAddr);
    Serial.println(F(";"));
    Serial.println(F("#   (left at 0x00 the main firmware finds it automatically)"));
  }
  Serial.println(F("# ------------------------------"));
  if (found == 0) Serial.println(F("#   Tip: press w to check whether the SDA/SCL wires reach the LCD."));
  return lcdAddr;
}

// Wire check for one I2C line. The LCD backpack has resistors that hold SDA
// and SCL at 5 V. So:
//   1. drain the pin to 0 V, let go of it (no pull-up), read it:
//      back near 5 V      -> something pulls it up = wire reaches the backpack
//   2. otherwise turn on the chip's own weak pull-up and read again:
//      near 5 V           -> nothing attached (wire missing / wrong socket)
//      still near 0 V     -> pin is tied to GND (wire in a GND socket?)
// Returns 0 = connected, 1 = not connected, 2 = shorted to GND.
static uint8_t checkOneI2cWire(uint8_t pin, const __FlashStringHelper* name) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  delayMicroseconds(1000);
  pinMode(pin, INPUT);
  delayMicroseconds(1000);
  const int released = analogRead(pin);
  pinMode(pin, INPUT_PULLUP);
  delayMicroseconds(1000);
  const int pulled = analogRead(pin);
  pinMode(pin, INPUT);

  uint8_t verdict = 1;
  if (released > 900)    verdict = 0;
  else if (pulled < 300) verdict = 2;

  Serial.print(F("#   "));
  Serial.print(name);
  Serial.print(F(": "));
  if (verdict == 0)      Serial.print(F("CONNECTED (held at 5 V by the LCD backpack)"));
  else if (verdict == 1) Serial.print(F("NOT CONNECTED (nothing on the other end)"));
  else                   Serial.print(F("SHORTED TO GND (wire in a GND socket?)"));
  Serial.print(F("   [readings "));
  Serial.print(released);
  Serial.print('/');
  Serial.print(pulled);
  Serial.println(F(" of 1023]"));
  return verdict;
}

static void checkI2cWires() {
  Serial.println(F("# ---- I2C wire check (A4 = SDA, A5 = SCL) ----"));
  Wire.end();  // release A4/A5 from the I2C hardware for a moment
  const uint8_t sda = checkOneI2cWire(A4, F("A4 (SDA)"));
  const uint8_t scl = checkOneI2cWire(A5, F("A5 (SCL)"));
  Wire.begin();
  Wire.setWireTimeout(25000UL, true);

  if (sda == 0 && scl == 0) {
    Serial.println(F("#   Both data wires reach the backpack. If the scan (s) still finds"));
    Serial.println(F("#   nothing, SDA and SCL are probably swapped: exchange the two wires."));
  } else {
    Serial.println(F("#   Fix the line(s) above: LCD SDA must go to A4, LCD SCL to A5"));
    Serial.println(F("#   (ANALOG IN row: A0 A1 A2 A3 A4 A5). Then press s to scan again."));
  }
  Serial.println(F("# ------------------------------"));
}

// =============================================================================
//  LCD test text
// =============================================================================
// The LCD object is built once, at the address the scan found (no heap use).
static LiquidCrystal_I2C& lcdAt(uint8_t addr) {
  static LiquidCrystal_I2C instance(addr, 16, 2);
  return instance;
}

// Writes `text` on one row, padded with spaces to all 16 characters.
static void lcdWriteRow(uint8_t row, const char* text) {
  char line[17];
  uint8_t i = 0;
  for (; i < 16 && text[i] != '\0'; ++i) line[i] = text[i];
  for (; i < 16; ++i) line[i] = ' ';
  line[16] = '\0';
  lcd->setCursor(0, row);
  lcd->print(line);
}

static void startLcd(uint8_t addr) {
  if (addr == 0) {
    Serial.println(F("# LCD test: skipped (no LCD found). Wire it, then press s to scan again."));
    return;
  }
  lcd = &lcdAt(addr);
  lcd->init();                         // init() restarts Wire...
  Wire.setWireTimeout(25000UL, true);  // ...so re-apply the timeout
  lcd->backlight();
  char text[17];
  snprintf(text, sizeof(text), "LCD OK at 0x%02X", addr);
  lcdWriteRow(0, text);
  lcdWriteRow(1, "Sketch 02 ready");
  Serial.print(F("# LCD test: wrote \""));
  Serial.print(text);
  Serial.println(F("\" on the screen."));
  Serial.println(F("#   Backlight on but no text? Turn the small contrast screw on the back."));
}

// Bottom row, every 2 s: pH voltage and temperature, e.g. "A0 2.512V T23.4".
static void lcdShowLive(const Sample& s) {
  if (lcd == nullptr) return;
  char volts[8];
  char temp[8];
  char text[17];
  dtostrf(s.phVolts, 5, 3, volts);
  if (s.tempValid) dtostrf(s.tempC, 4, 1, temp);
  else snprintf(temp, sizeof(temp), " ERR");
  snprintf(text, sizeof(text), "A0 %sV T%s", volts, temp);
  lcdWriteRow(1, text);
}

// =============================================================================
//  DS18B20 temperature (non-blocking)
// =============================================================================
static uint32_t tempConversionMs() { return 750UL >> (12 - TEMP_BITS); }

// Direct 1-Wire search (~13 ms). DallasTemperature::begin() is only called
// once in setup() because it contains delay(50) x 3 retries.
static void findTempSensor() {
  DeviceAddress addr;
  tempFound = false;
  oneWire.reset_search();
  while (oneWire.search(addr)) {
    if (OneWire::crc8(addr, 7) == addr[7] && addr[0] == 0x28) {  // valid DS18B20
      memcpy(tempAddr, addr, sizeof(DeviceAddress));
      tempFound = true;
      break;
    }
  }
  if (tempFound) tempBus.setResolution(tempAddr, TEMP_BITS);
}

static void printTempSensorInfo() {
  Serial.print(F("# DS18B20 on D2: "));
  if (!tempFound) {
    Serial.println(F("NOT FOUND (check the 4.7 kOhm pull-up from D2 to 5 V, and the yellow wire)"));
    return;
  }
  Serial.print(F("found, ROM address "));
  for (uint8_t i = 0; i < 8; ++i) {
    if (tempAddr[i] < 0x10) Serial.print('0');
    Serial.print(tempAddr[i], HEX);
  }
  Serial.print(F(", "));
  Serial.print(tempBus.getDeviceCount());
  Serial.println(F(" device(s) on the bus"));
}

static void requestTemperature(uint32_t now) {
  if (!tempFound) return;
  tempPending     = tempBus.requestTemperaturesByAddress(tempAddr).result;
  tempRequestedMs = now;
}

// Reads the conversion requested at the start of the previous cycle
// (2 s ago, well over the 750 ms the probe needs).
static void collectTemperature(uint32_t now) {
  current.tempValid = false;
  if (!tempFound) {
    findTempSensor();  // the probe may have been plugged in after boot
    tempErr = TempErr::NotFound;
  } else if (!tempPending || (now - tempRequestedMs) < tempConversionMs()) {
    tempErr = TempErr::NotReady;
  } else {
    const float c = tempBus.getTempC(tempAddr);
    lastRawTempC = c;
    switch (hydro::classifyTemp(c, TEMP_MIN_VALID_C, TEMP_MAX_VALID_C)) {
      case hydro::TempStatus::Ok:
        lastTempC = c;
        current.tempValid = true;
        tempErr = TempErr::None;
        break;
      case hydro::TempStatus::Disconnected:
        tempErr = TempErr::NoReply;
        findTempSensor();  // search the bus again
        break;
      case hydro::TempStatus::PowerOnValue:
        tempErr = TempErr::PowerOn85;
        break;
      case hydro::TempStatus::OutOfRange:
        tempErr = TempErr::OutOfRange;
        break;
    }
  }
  tempPending   = false;
  lastTempValid = current.tempValid;
  current.tempC = lastTempC;
}

// =============================================================================
//  Measurement cycle - identical sequence to the main firmware
// =============================================================================
static void setTdsPower(bool on, uint32_t now) {
  if (!tdsGating) on = true;  // gating off: TDS board always powered
  const bool wasOn = digitalRead(PIN_TDS_POWER) == HIGH;
  digitalWrite(PIN_TDS_POWER, on ? HIGH : LOW);
  if (wasOn && !on) tdsOffSinceMs = now;
}

static void enterPhase(Phase p, uint32_t now) {
  phase = p;
  phaseSinceMs = now;
}

static void addToHistory(const Sample& s) {
  history[historyNext] = s;
  historyNext = static_cast<uint8_t>((historyNext + 1) % HISTORY_LEN);
  if (historyCount < HISTORY_LEN) ++historyCount;
}

static void printLiveLine(const Sample& s, uint32_t now) {
  Serial.print('[');
  printFixed(static_cast<float>(now) / 1000.0f, 7, 1);
  Serial.print(F(" s] A0 "));
  printFixed(s.phVolts, 6, 4);
  Serial.print(F(" V (raw "));
  printFixed(s.phRaw, 6, 1);
  Serial.print(F(", noise "));
  Serial.print(s.phSpread);
  Serial.print(F(") | A1 "));
  printFixed(s.tdsVolts, 6, 4);
  Serial.print(F(" V (raw "));
  printFixed(s.tdsRaw, 6, 1);
  Serial.print(F(", noise "));
  Serial.print(s.tdsSpread);
  Serial.print(F(") | "));
  if (s.tempValid) {
    printFixed(s.tempC, 6, 2);
    Serial.print(F(" C"));
  } else {
    Serial.print(F("TEMP ERR ("));
    switch (tempErr) {
      case TempErr::NotFound:   Serial.print(F("probe not found"));     break;
      case TempErr::NotReady:   Serial.print(F("not ready"));           break;
      case TempErr::NoReply:    Serial.print(F("no reply, -127"));      break;
      case TempErr::PowerOn85:  Serial.print(F("85 C power-on value")); break;
      case TempErr::OutOfRange:
        printFixed(lastRawTempC, 1, 2);
        Serial.print(F(" C out of range"));
        break;
      case TempErr::None: break;
    }
    Serial.print(')');
  }
  Serial.print(F(" | pH "));
  if (haveV686 && haveV401) {
    const float slope  = hydro::phSlope(PH_BUFFER_686, v686, PH_BUFFER_401, v401);
    const float offset = hydro::phOffset(PH_BUFFER_686, v686, slope);
    printFixed(hydro::phFromVolts(s.phVolts, slope, offset), 5, 2);
  } else {
    Serial.print(F(" --.-"));
  }
  Serial.print(F(" | EC "));
  const float ecRaw = hydro::ecFromVolts_mS(s.tdsVolts, ecK);
  printFixed(hydro::ecCompensateTo25C(ecRaw, s.tempC, EC_TEMP_COEFF), 5, 3);
  Serial.print(haveEcK ? F(" mS/cm") : F(" mS/cm (K=1, uncal)"));
  Serial.println(tdsGating ? F(" | gate ON") : F(" | gate OFF"));
}

static void runCycle(uint32_t now) {
  switch (phase) {
    case Phase::Idle:
      if (now - cycleStartMs >= CYCLE_PERIOD_MS) {
        cycleStartMs = now;
        collectTemperature(now);  // reading requested one full cycle ago
        requestTemperature(now);  // start the next one: 2 s to finish (needs 750 ms)
        setTdsPower(false, now);  // 1) TDS board OFF before reading pH
        enterPhase(Phase::PhSettle, now);
      }
      break;

    case Phase::PhSettle:  // 2) let the EC probe's AC signal die away
      if (!tdsGating || (now - tdsOffSinceMs) >= PH_SETTLE_MS) {
        sampler.start(PIN_PH_ANALOG, SAMPLE_SPACING_MS, now);
        enterPhase(Phase::PhSampling, now);
      }
      break;

    case Phase::PhSampling:  // 3) median of 30 on A0
      if (sampler.update(now)) {
        current.phRaw    = sampler.median();
        current.phSpread = sampler.spread();
        current.phVolts  = hydro::adcToVolts(current.phRaw, ADC_VREF_V, ADC_MAX_COUNT);
        setTdsPower(true, now);  // 4) TDS board ON
        enterPhase(Phase::TdsSettle, now);
      }
      break;

    case Phase::TdsSettle:  // 5) let the TDS board's output settle
      if (!tdsGating || (now - phaseSinceMs) >= TDS_SETTLE_MS) {
        sampler.start(PIN_TDS_ANALOG, SAMPLE_SPACING_MS, now);
        enterPhase(Phase::TdsSampling, now);
      }
      break;

    case Phase::TdsSampling:  // 6) median of 30 on A1, then TDS OFF again
      if (sampler.update(now)) {
        current.tdsRaw    = sampler.median();
        current.tdsSpread = sampler.spread();
        current.tdsVolts  = hydro::adcToVolts(current.tdsRaw, ADC_VREF_V, ADC_MAX_COUNT);
        setTdsPower(false, now);
        addToHistory(current);
        if (!paused) printLiveLine(current, now);
        lcdShowLive(current);
        enterPhase(Phase::Idle, now);
      }
      break;
  }
}

// =============================================================================
//  Calibration capture
// =============================================================================
// Mean and (max - min) of one field over the history buffer.
static void historyStats(uint8_t field, float* mean, float* spread) {
  float sum = 0.0f;
  float lo = 1.0e9f;
  float hi = -1.0e9f;
  for (uint8_t i = 0; i < historyCount; ++i) {
    float v = 0.0f;
    if (field == 0)      v = history[i].phVolts;
    else if (field == 1) v = history[i].tdsVolts;
    else                 v = history[i].tempC;
    sum += v;
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  *mean   = sum / static_cast<float>(historyCount);
  *spread = hi - lo;
}

static bool enoughHistory() {
  if (historyCount >= HISTORY_LEN) return true;
  Serial.print(F("# Need "));
  Serial.print(HISTORY_LEN);
  Serial.println(F(" readings first (about 10 s). Try again in a moment."));
  return false;
}

static void printPhResult() {
  const float swing = hydro::absf(v686 - v401);
  const float slope  = hydro::phSlope(PH_BUFFER_686, v686, PH_BUFFER_401, v401);
  const float offset = hydro::phOffset(PH_BUFFER_686, v686, slope);

  Serial.println(F("#"));
  Serial.println(F("# ===== pH calibration result ====="));
  Serial.print(F("#   V_686 = "));   printFixed(v686, 1, 4);   Serial.println(F(" V"));
  Serial.print(F("#   V_401 = "));   printFixed(v401, 1, 4);   Serial.println(F(" V"));
  Serial.print(F("#   slope m  = ")); printFixed(slope, 1, 4);  Serial.println(F(" pH per volt"));
  Serial.print(F("#   offset b = ")); printFixed(offset, 1, 4); Serial.println();
  Serial.print(F("#   probe sensitivity = "));
  printFixed(swing / (PH_BUFFER_686 - PH_BUFFER_401) * 1000.0f, 1, 1);
  Serial.println(F(" mV per pH unit"));
  if (swing < MIN_PH_SWING_V) {
    Serial.println(F("#   WARNING: the two buffers read almost the same voltage."));
    Serial.println(F("#   The probe may be dry, damaged, or not connected to the BNC socket."));
  }
  Serial.println(F("#"));
  Serial.println(F("# Paste these 3 lines into 03_hydroponics_main/calibration.h:"));
  Serial.print(F("constexpr float PH_V_686 = "));  printFixed(v686, 1, 4); Serial.println(F("f;"));
  Serial.print(F("constexpr float PH_V_401 = "));  printFixed(v401, 1, 4); Serial.println(F("f;"));
  Serial.println(F("constexpr bool  PH_CALIBRATED = true;"));
  Serial.println(F("# =================================="));
  Serial.println(F("#"));
}

static void capturePh(bool is686) {
  if (!enoughHistory()) return;
  if (!tdsGating) {
    Serial.println(F("# NOTE: gating is OFF. The main firmware reads pH with the TDS board OFF."));
    Serial.println(F("#       Press g to turn gating back ON, wait 10 s, then record again."));
  }
  float mean = 0.0f;
  float spread = 0.0f;
  historyStats(0, &mean, &spread);

  Serial.print(is686 ? F("# Recorded V_686 = ") : F("# Recorded V_401 = "));
  printFixed(mean, 1, 4);
  Serial.print(F(" V  (wander over last 5 readings: "));
  printFixed(spread * 1000.0f, 1, 1);
  Serial.println(F(" mV)"));
  if (spread > STABLE_SPREAD_V) {
    Serial.println(F("# WARNING: still drifting by more than 10 mV. Wait 1-2 minutes and press the key again."));
  }

  if (is686) {
    v686 = mean;
    haveV686 = true;
    if (!haveV401) Serial.println(F("# Next: rinse the probe, put it in pH 4.01 buffer, wait, press 4."));
  } else {
    v401 = mean;
    haveV401 = true;
    if (!haveV686) Serial.println(F("# Next: rinse the probe, put it in pH 6.86 buffer, wait, press 6."));
  }
  if (haveV686 && haveV401) printPhResult();
}

static void captureEc() {
  if (!enoughHistory()) return;
  float meanV = 0.0f;
  float spreadV = 0.0f;
  float meanT = 0.0f;
  float spreadT = 0.0f;
  historyStats(1, &meanV, &spreadV);
  historyStats(2, &meanT, &spreadT);

  if (!lastTempValid) {
    Serial.println(F("# WARNING: no valid water temperature; using 25.0 C. Put the DS18B20 in the cup."));
    meanT = 25.0f;
  }
  const float ecUncal = hydro::ecCompensateTo25C(hydro::ecFromVolts_mS(meanV, 1.0f), meanT, EC_TEMP_COEFF);
  if (ecUncal < 0.05f) {
    Serial.println(F("# EC reads ~0. Is the TDS probe in the solution, and its VCC wire on D9?"));
    return;
  }
  ecK = EC_CAL_SOLUTION_MS / ecUncal;
  haveEcK = true;

  Serial.println(F("#"));
  Serial.println(F("# ===== EC calibration result ====="));
  Serial.print(F("#   TDS voltage = "));  printFixed(meanV, 1, 4);   Serial.println(F(" V"));
  Serial.print(F("#   temperature = "));  printFixed(meanT, 1, 2);   Serial.println(F(" C"));
  Serial.print(F("#   uncalibrated EC (25 C) = ")); printFixed(ecUncal, 1, 3); Serial.println(F(" mS/cm"));
  Serial.print(F("#   K = 1.413 / "));    printFixed(ecUncal, 1, 3);
  Serial.print(F(" = "));                 printFixed(ecK, 1, 4);     Serial.println();
  if (ecK < 0.5f || ecK > 2.0f) {
    Serial.println(F("#   WARNING: K is far from 1.0. Check the solution is 1413 uS/cm and the probe is clean."));
  }
  Serial.println(F("#"));
  Serial.println(F("# Paste these 2 lines into 03_hydroponics_main/calibration.h:"));
  Serial.print(F("constexpr float EC_CAL_K = ")); printFixed(ecK, 1, 4); Serial.println(F("f;"));
  Serial.println(F("constexpr bool  EC_CALIBRATED = true;"));
  Serial.println(F("# =================================="));
  Serial.println(F("#"));
}

static void handleKey(char c, uint32_t now) {
  switch (c) {
    case '6': capturePh(true);  break;
    case '4': capturePh(false); break;
    case 'e': case 'E': captureEc(); break;
    case 'g': case 'G':
      tdsGating = !tdsGating;
      historyCount = 0;  // never mix readings taken under different conditions
      historyNext  = 0;
      setTdsPower(!tdsGating, now);
      enterPhase(Phase::Idle, now);  // restart the cycle so no half-measured sample is kept
      cycleStartMs = now;
      Serial.println(tdsGating ? F("# TDS gating ON: TDS board is OFF while pH is read (normal mode).")
                               : F("# TDS gating OFF: TDS board powered all the time (interference test)."));
      Serial.println(F("# Compare the A0 'noise' and pH value between the two modes."));
      break;
    case 'w': case 'W': checkI2cWires(); break;
    case 's': case 'S': {
      const uint8_t addr = scanI2c();
      if (lcd == nullptr) startLcd(addr);  // LCD plugged in after boot
      break;
    }
    case 'p': case 'P':
      paused = !paused;
      Serial.println(paused ? F("# paused (press p to resume)") : F("# resumed"));
      break;
    case 'h': case 'H': case '?': printHelp(); break;
    default: break;  // ignore Enter, spaces and unknown keys
  }
}

// =============================================================================
void setup() {
  for (uint8_t pin : RELAY_PINS) {  // pumps OFF before anything else
    digitalWrite(pin, HIGH);
    pinMode(pin, OUTPUT);
  }
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_TDS_POWER, OUTPUT);
  digitalWrite(PIN_TDS_POWER, LOW);

  Serial.begin(115200);
  Serial.println();
  Serial.println(F("# ======================================================="));
  Serial.println(F("# 02_i2c_scanner_and_calibration"));
  Serial.println(F("# Serial Monitor: 115200 baud, line ending = Newline"));
  Serial.println(F("# ======================================================="));

  Wire.begin();
  Wire.setWireTimeout(25000UL, true);  // a bad I2C wire can never freeze the sketch
  startLcd(scanI2c());

  tempBus.begin();
  tempBus.setAutoSaveScratchPad(false);  // no 20 ms EEPROM write on the probe
  tempBus.setWaitForConversion(false);   // never block on the 750 ms conversion
  findTempSensor();
  printTempSensorInfo();
  requestTemperature(millis());

  printHelp();
  Serial.println(F("# First reading in ~2 s. Columns: A0 = pH voltage, A1 = TDS voltage,"));
  Serial.println(F("# noise = max-min of the 30 raw samples (lower is better)."));

  const uint32_t now = millis();
  cycleStartMs  = now;
  tdsOffSinceMs = now;
}

void loop() {
  const uint32_t now = millis();
  while (Serial.available() > 0) handleKey(static_cast<char>(Serial.read()), now);
  runCycle(now);
}
