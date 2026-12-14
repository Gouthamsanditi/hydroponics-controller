/*
 * 03_hydroponics_main.ino
 * ---------------------------------------------------------------------------
 * Hydroponics monitor (Phase 1) with Phase 2 auto-dosing ready but OFF.
 *
 * Every 2 seconds, without ever calling delay():
 *   1. read water temperature (DS18B20, D2)
 *   2. switch the TDS board OFF (D9 LOW), wait, take the median of 30 pH
 *      samples on A0
 *   3. switch the TDS board ON (D9 HIGH), wait 1 s, take the median of 30
 *      TDS samples on A1, switch it OFF again
 *   4. convert to pH and temperature-compensated EC
 *   5. update alarms, LCD, buzzer, and print one CSV line on Serial
 *   6. give the (disabled) Phase 2 dosing state machine its turn
 *
 * Files you normally edit:
 *   config.h       pins, timing, alarm limits, DOSING_ENABLED
 *   calibration.h  values printed by sketch 02
 *
 * Everything else:
 *   sensors.*      measurement cycle          alerts.*   alarms + buzzer
 *   display.*      16x2 LCD                   console.*  CSV + serial keys
 *   dosing.*       relays + EEPROM ledger     *_logic.h  pure, laptop-tested logic
 * ---------------------------------------------------------------------------
 */

#include <Arduino.h>
#include <avr/wdt.h>

#include "config.h"
#include "reading.h"
#include "sensors.h"
#include "alerts.h"
#include "display.h"
#include "console.h"
#include "dosing.h"

void setup() {
  // 1. Pump relays OFF before anything else can happen.
  dosingInitPinsSafe();

  // 2. Clear any reset flag and make sure the watchdog is off during setup.
  MCUSR = 0;
  wdt_disable();

  consoleBegin();
  const uint32_t now = millis();
  alertsBegin(now);         // buzzer pin + short boot chirp
  displayBegin();           // LCD optional: runs Serial-only if absent
  sensorsBegin(now);        // D9, DS18B20, first temperature request
  dosingBegin(now);         // no-op while DOSING_ENABLED is false
  consolePrintBootInfo();   // settings summary + CSV header line

  // 3. From here on, a freeze longer than 4 s resets the board
  //    (relay pins then float = relays OFF).
  if (cfg::WATCHDOG_ENABLED) wdt_enable(WDTO_4S);
}

void loop() {
  if (cfg::WATCHDOG_ENABLED) wdt_reset();
  const uint32_t now = millis();

  consolePoll(now);                              // single-key commands

  const Reading* fresh = sensorsUpdate(now);     // nullptr except once per 2 s
  dosingStep(now, fresh);                        // every pass: pump timing

  if (fresh != nullptr) {
    alertsEvaluate(*fresh, now, dosingStatusBits());
    displayShow(*fresh, alertsStatus());
    consolePrintCsv(*fresh, alertsStatus());
  }

  alertsUpdateBuzzer(now);                       // every pass: beep timing
}
