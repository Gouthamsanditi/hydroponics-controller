// =============================================================================
//  console.cpp - Serial telemetry and commands (115200 baud, any line ending).
//
//  Keys:  h = help   s = status   m = mute buzzer 30 min (again = unmute)
//         b = 200 ms test beep    r = reset a latched dosing FAULT
// =============================================================================
#include "console.h"

#include <Arduino.h>

#include "config.h"
#include "calibration.h"
#include "alerts.h"
#include "display.h"
#include "sensors.h"
#include "dosing.h"

extern char  __heap_start;  // avr-libc heap markers, used to measure free RAM
extern char* __brkval;

namespace {

int16_t freeRamBytes() {
  char stackTop;
  const char* heapEnd = (__brkval == nullptr) ? &__heap_start : __brkval;
  return static_cast<int16_t>(&stackTop - heapEnd);
}

void printHex2(uint8_t value) {
  Serial.print(F("0x"));
  if (value < 0x10) Serial.print('0');
  Serial.print(value, HEX);
}

void printHelp() {
  Serial.println(F("# keys: h=help  s=status  m=mute/unmute buzzer (30 min)  b=test beep  r=reset dosing fault"));
}

void printStatus(uint32_t nowMs) {
  Serial.print(F("# " FIRMWARE_NAME " v" FIRMWARE_VERSION "  uptime "));
  Serial.print(nowMs / 1000UL);
  Serial.print(F(" s  free RAM "));
  Serial.print(freeRamBytes());
  Serial.println(F(" bytes"));

  Serial.print(F("# LCD: "));
  if (displayAddress() != 0) printHex2(displayAddress());
  else Serial.print(F("not found (Serial only)"));
  Serial.print(F("   DS18B20: "));
  sensorsPrintTempProbe();
  Serial.println();

  Serial.print(F("# pH cal: V_686="));
  Serial.print(cal::PH_V_686, 4);
  Serial.print(F(" V_401="));
  Serial.print(cal::PH_V_401, 4);
  Serial.print(F(" -> pH = "));
  Serial.print(cal::PH_SLOPE, 4);
  Serial.print(F(" * V + "));
  Serial.print(cal::PH_OFFSET, 4);
  Serial.println(cal::PH_CALIBRATED ? F("") : F("   (PLACEHOLDER - run sketch 02)"));

  Serial.print(F("# EC cal: K="));
  Serial.print(cal::EC_CAL_K, 4);
  Serial.println(cal::EC_CALIBRATED ? F("") : F("   (PLACEHOLDER - run sketch 02)"));

  Serial.print(F("# alarms: pH "));
  Serial.print(cfg::PH_ALARM_LOW, 2);
  Serial.print('-');
  Serial.print(cfg::PH_ALARM_HIGH, 2);
  Serial.print(F(", EC "));
  Serial.print(cfg::EC_ALARM_LOW_MS, 2);
  Serial.print('-');
  Serial.print(cfg::EC_ALARM_HIGH_MS, 2);
  Serial.print(F(" mS/cm, "));
  Serial.print(cfg::ALARM_CONSECUTIVE_READS);
  Serial.println(F(" reads in a row"));

  Serial.print(F("# TDS power gating on D9: "));
  Serial.println(cfg::TDS_POWER_GATING ? F("ON") : F("OFF (TDS on 5 V rail)"));
  dosingPrintSummary(nowMs);
}

void printStatusTokens(uint32_t status) {
  if (status == 0) {
    Serial.print(F("OK"));
    return;
  }
  bool first = true;
  for (uint8_t b = 0; b < SB_COUNT; ++b) {
    if ((status & (1UL << b)) == 0) continue;
    if (!first) Serial.print('|');
    Serial.print(statusText(static_cast<StatusBit>(b), false));
    first = false;
  }
}

}  // namespace

void consoleBegin() {
  Serial.begin(cfg::SERIAL_BAUD);
  Serial.println();
  Serial.println(F("# ======================================================"));
  Serial.println(F("# " FIRMWARE_NAME " v" FIRMWARE_VERSION " - Arduino UNO R3"));
  Serial.println(F("# ======================================================"));
}

void consolePrintBootInfo() {
  printStatus(millis());
  printHelp();
  Serial.println(F("timestamp_ms,temp_c,ph_volts,ph,ec_ms,status"));
}

// One CSV line per measurement cycle, e.g.
//   124000,23.44,2.512,6.07,1.452,OK
//   126000,25.00,2.513,6.06,1.449,TEMP_ERR|PH_UNCAL
void consolePrintCsv(const Reading& r, uint32_t status) {
  Serial.print(r.timestampMs);
  Serial.print(',');
  Serial.print(r.tempC, 2);
  Serial.print(',');
  Serial.print(r.phVolts, 3);
  Serial.print(',');
  Serial.print(r.ph, 2);
  Serial.print(',');
  Serial.print(r.ecCompMs, 3);
  Serial.print(',');
  printStatusTokens(status);
  Serial.println();
}

void consolePoll(uint32_t nowMs) {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    switch (c) {
      case 'h': case 'H': case '?':
        printHelp();
        break;
      case 's': case 'S':
        printStatus(nowMs);
        break;
      case 'm': case 'M':
        Serial.println(alertsToggleMute(nowMs) ? F("# buzzer MUTED for 30 min (press m to unmute)")
                                               : F("# buzzer unmuted"));
        break;
      case 'b': case 'B':
        alertsTestBeep(nowMs);
        Serial.println(F("# test beep"));
        break;
      case 'r': case 'R':
        Serial.println(dosingResetFault(nowMs) ? F("# dosing fault cleared")
                                               : F("# no dosing fault to clear"));
        break;
      default:
        break;  // ignore Enter and unknown keys
    }
  }
}
