// =============================================================================
//  display.cpp - LCD layout (16 characters x 2 rows):
//
//    pH 6.12 EC 1.45      <- row 0: pH, EC (mS/cm, compensated to 25 C)
//     23.4°C OK           <- row 1: water temp, status
//
//  When temperature is a fallback value the degree sign becomes '?'.
//  When several statuses are active, row 1 shows the next one every 2 s.
//  Each row is rewritten in full (16 characters) - no clear(), so no flicker.
// =============================================================================
#include "display.h"

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

#include "config.h"

namespace {

LiquidCrystal_I2C* lcd        = nullptr;
uint8_t            lcdAddress = 0;
uint8_t            nextStatus = 0;  // where the status rotation continues

const char DEGREE_CHAR = static_cast<char>(0xDF);  // HD44780 degree sign

bool i2cDevicePresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  const bool present = (Wire.endTransmission() == 0);
  Wire.clearWireTimeoutFlag();
  return present;
}

uint8_t findLcdAddress() {
  if (cfg::LCD_I2C_ADDRESS != 0) {
    return i2cDevicePresent(cfg::LCD_I2C_ADDRESS) ? cfg::LCD_I2C_ADDRESS : 0;
  }
  // Most common first, then the rest of the PCF8574 / PCF8574A ranges.
  const uint8_t candidates[] = {0x27, 0x3F, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26,
                                0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E};
  for (uint8_t addr : candidates) {
    if (i2cDevicePresent(addr)) return addr;
  }
  return 0;
}

// The LCD object is built once, at the address found at boot. A function-
// local static avoids heap allocation.
LiquidCrystal_I2C& lcdAt(uint8_t addr) {
  static LiquidCrystal_I2C instance(addr, cfg::LCD_COLS, cfg::LCD_ROWS);
  return instance;
}

// Writes `text` into row[col..col+width), left-aligned, without the '\0'.
void putText(char* row, uint8_t col, const char* text, uint8_t width) {
  for (uint8_t i = 0; i < width && text[i] != '\0' && col + i < cfg::LCD_COLS; ++i) {
    row[col + i] = text[i];
  }
}

// Number right-aligned in `width` characters, clamped so it can never
// spill into the next field.
void putNumber(char* row, uint8_t col, float value, uint8_t width, uint8_t decimals,
               float minShown, float maxShown) {
  char buf[12];
  if (value < minShown) value = minShown;
  if (value > maxShown) value = maxShown;
  dtostrf(value, width, decimals, buf);
  putText(row, col, buf, width);
}

void writeRow(uint8_t rowIndex, const char* row) {
  lcd->setCursor(0, rowIndex);
  lcd->print(row);
}

// Picks the next active status flag after the one shown last time.
StatusBit nextStatusToShow(uint32_t status) {
  for (uint8_t i = 0; i < SB_COUNT; ++i) {
    const uint8_t bit = static_cast<uint8_t>((nextStatus + i) % SB_COUNT);
    if (status & (1UL << bit)) {
      nextStatus = static_cast<uint8_t>((bit + 1) % SB_COUNT);
      return static_cast<StatusBit>(bit);
    }
  }
  return SB_COUNT;  // nothing active
}

}  // namespace

bool displayBegin() {
  Wire.begin();
  Wire.setWireTimeout(cfg::I2C_TIMEOUT_US, true);
  lcdAddress = findLcdAddress();
  if (lcdAddress == 0) return false;

  lcd = &lcdAt(lcdAddress);
  lcd->init();                                     // calls Wire.begin() again...
  Wire.setWireTimeout(cfg::I2C_TIMEOUT_US, true);  // ...so re-apply the timeout
  lcd->backlight();
  lcd->setCursor(0, 0);
  lcd->print(F("Hydro  v" FIRMWARE_VERSION));
  lcd->setCursor(0, 1);
  lcd->print(F("first read in 2s"));
  return true;
}

uint8_t displayAddress() { return lcdAddress; }

void displayShow(const Reading& r, uint32_t status) {
  if (lcd == nullptr) return;

  char row[cfg::LCD_COLS + 1];

  // Row 0: "pH 6.12 EC 1.45 "
  memset(row, ' ', cfg::LCD_COLS);
  row[cfg::LCD_COLS] = '\0';
  putText(row, 0, "pH", 2);
  if (r.phValid) putNumber(row, 2, r.ph, 5, 2, 0.0f, 14.0f);
  else           putText(row, 2, "  ERR", 5);
  putText(row, 8, "EC", 2);
  if (r.ecValid) putNumber(row, 10, r.ecCompMs, 5, 2, 0.0f, 99.99f);
  else           putText(row, 10, "  ERR", 5);
  writeRow(0, row);

  // Row 1: " 23.4°C OK      "
  memset(row, ' ', cfg::LCD_COLS);
  putNumber(row, 0, r.tempC, 5, 1, -9.9f, 99.9f);
  row[5] = r.tempValid ? DEGREE_CHAR : '?';
  row[6] = 'C';
  const StatusBit bit = nextStatusToShow(status);
  char text[9];
  if (bit == SB_COUNT) {
    strcpy(text, "OK");
  } else {
    strncpy_P(text, reinterpret_cast<const char*>(statusText(bit, true)), sizeof(text) - 1);
    text[sizeof(text) - 1] = '\0';
  }
  putText(row, 8, text, 8);
  writeRow(1, row);
}
