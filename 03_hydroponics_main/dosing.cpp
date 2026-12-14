// =============================================================================
//  dosing.cpp - connects the pure dosing state machine (dosing_logic.h) to
//  the real relays, and adds protection that does not trust that logic:
//
//    1. Relay pins are set to OFF before they become outputs (no boot pulse).
//    2. At most one relay is ever ON; all are switched OFF before another ON.
//    3. Independent time guard: if any relay stays ON longer than
//       PUMP_MAX_ON_MS + PUMP_GUARD_MARGIN_MS, everything goes OFF and the
//       controller is forced into FAULT.
//    4. Daily mL totals are saved to EEPROM BEFORE the pump starts, so a
//       reset cannot erase the daily cap. (Without a real-time clock, a reset
//       restarts the 24 h window but keeps the totals: the safe direction.)
// =============================================================================
#include "dosing.h"

#include <Arduino.h>
#include <EEPROM.h>

#include "config.h"
#include "calibration.h"
#include "dosing_logic.h"

namespace {

const uint8_t PUMP_PINS[hydro::PUMP_COUNT] = {
    cfg::PIN_PUMP_NUTRIENT_A, cfg::PIN_PUMP_NUTRIENT_B,
    cfg::PIN_PUMP_PH_DOWN,    cfg::PIN_PUMP_PH_UP};

const hydro::DosingConfig DOSING_CONFIG = {
    cfg::DOSE_EC_BELOW_MS,
    cfg::DOSE_EC_BLOCK_ABOVE_MS,
    cfg::DOSE_PH_ABOVE,
    cfg::DOSE_PH_BELOW,
    cfg::PH_UP_PUMP_INSTALLED,
    cfg::DOSE_NUTRIENT_ML,
    cfg::DOSE_PH_ML,
    {cal::PUMP_ML_PER_S_NUTRIENT_A, cal::PUMP_ML_PER_S_NUTRIENT_B,
     cal::PUMP_ML_PER_S_PH_DOWN, cal::PUMP_ML_PER_S_PH_UP},
    {cfg::DAILY_MAX_ML_NUTRIENT_A, cfg::DAILY_MAX_ML_NUTRIENT_B,
     cfg::DAILY_MAX_ML_PH_DOWN, cfg::DAILY_MAX_ML_PH_UP},
    cfg::AB_SEPARATION_MS,
    cfg::MIXING_LOCKOUT_MS,
    cfg::PH_REVERSAL_BLOCK_MS,
    cfg::PUMP_MAX_ON_MS,
    cfg::DAILY_WINDOW_MS,
    cfg::DOSE_CONFIRM_READS,
    cfg::DOSE_FAULT_CONFIRM_READS,
    cal::PH_CALIBRATED && cal::EC_CALIBRATED && cal::PUMPS_CALIBRATED,
};

hydro::DosingController controller(DOSING_CONFIG);
uint8_t  appliedPump    = hydro::PUMP_NONE;
uint32_t appliedSinceMs = 0;

// ---- EEPROM ledger: today's mL per pump, in tenths of a mL ----------------------
struct LedgerRecord {
  uint16_t magic;
  uint8_t  version;
  uint16_t tenthsMl[hydro::PUMP_COUNT];
  uint8_t  checksum;  // must stay the LAST field
};
const uint16_t LEDGER_MAGIC   = 0xD05E;
const uint8_t  LEDGER_VERSION = 1;
const int      LEDGER_ADDRESS = 0;

uint8_t ledgerChecksum(const LedgerRecord& rec) {
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&rec);
  uint8_t sum = 0xA5;
  for (uint8_t i = 0; i < sizeof(LedgerRecord) - 1; ++i) {
    sum = static_cast<uint8_t>((sum << 1) | (sum >> 7)) ^ bytes[i];
  }
  return sum;
}

// Returns false (and all zeros) on a blank or corrupt EEPROM.
bool loadLedger(float* mlOut) {
  LedgerRecord rec;
  EEPROM.get(LEDGER_ADDRESS, rec);
  const bool ok = rec.magic == LEDGER_MAGIC && rec.version == LEDGER_VERSION &&
                  rec.checksum == ledgerChecksum(rec);
  for (uint8_t i = 0; i < hydro::PUMP_COUNT; ++i) {
    mlOut[i] = ok ? static_cast<float>(rec.tenthsMl[i]) / 10.0f : 0.0f;
  }
  return ok;
}

void saveLedger() {
  LedgerRecord rec;
  rec.magic   = LEDGER_MAGIC;
  rec.version = LEDGER_VERSION;
  for (uint8_t i = 0; i < hydro::PUMP_COUNT; ++i) {
    float tenths = controller.dosedTodayMl(i) * 10.0f + 0.5f;
    if (tenths > 65535.0f) tenths = 65535.0f;
    rec.tenthsMl[i] = static_cast<uint16_t>(tenths);
  }
  rec.checksum = ledgerChecksum(rec);
  EEPROM.put(LEDGER_ADDRESS, rec);  // put() only rewrites bytes that changed
}

// ---- Relay outputs -------------------------------------------------------------
void allRelaysOff() {
  for (uint8_t pin : PUMP_PINS) digitalWrite(pin, cfg::RELAY_OFF_LEVEL);
}

void applyOutputs(uint32_t nowMs) {
  const uint8_t wanted = controller.activePump();
  if (wanted != appliedPump) {
    allRelaysOff();  // never two pumps at once, not even for a microsecond
    if (wanted < hydro::PUMP_COUNT) digitalWrite(PUMP_PINS[wanted], cfg::RELAY_ON_LEVEL);
    appliedPump    = wanted;
    appliedSinceMs = nowMs;
  }
  // Independent guard: does not rely on the state machine being correct.
  if (appliedPump != hydro::PUMP_NONE &&
      (nowMs - appliedSinceMs) > cfg::PUMP_MAX_ON_MS + cfg::PUMP_GUARD_MARGIN_MS) {
    allRelaysOff();
    appliedPump = hydro::PUMP_NONE;
    controller.forceFault();
  }
}

const __FlashStringHelper* stateName(hydro::DoseState s) {
  switch (s) {
    case hydro::DoseState::Idle:          return F("IDLE");
    case hydro::DoseState::PumpA:         return F("PUMP A (Nutrient A)");
    case hydro::DoseState::ABSeparation:  return F("A/B SEPARATION WAIT");
    case hydro::DoseState::PumpB:         return F("PUMP B (Nutrient B)");
    case hydro::DoseState::PumpPhDown:    return F("PUMP pH DOWN");
    case hydro::DoseState::PumpPhUp:      return F("PUMP pH UP");
    case hydro::DoseState::MixingLockout: return F("MIXING LOCKOUT");
    case hydro::DoseState::Fault:         return F("FAULT (all pumps OFF, press r to reset)");
  }
  return F("?");
}

}  // namespace

// =============================================================================
void dosingInitPinsSafe() {
  for (uint8_t pin : PUMP_PINS) {
    digitalWrite(pin, cfg::RELAY_OFF_LEVEL);  // set the level first...
    pinMode(pin, OUTPUT);                     // ...then drive it: never a LOW glitch
  }
}

void dosingBegin(uint32_t nowMs) {
  if (!cfg::DOSING_ENABLED) return;
  float dosedMl[hydro::PUMP_COUNT];
  loadLedger(dosedMl);
  controller.begin(nowMs, dosedMl);
}

void dosingStep(uint32_t nowMs, const Reading* fresh) {
  if (!cfg::DOSING_ENABLED) return;  // relays stay OFF from dosingInitPinsSafe()

  hydro::DosingReading dr;
  const hydro::DosingReading* input = nullptr;
  if (fresh != nullptr) {
    dr.cycleStartMs = fresh->cycleStartMs;
    dr.valid        = fresh->phValid && fresh->ecValid && fresh->tempValid;
    dr.ph           = fresh->ph;
    dr.ecMs         = fresh->ecCompMs;
    input           = &dr;
  }

  controller.step(nowMs, input);
  if (controller.ledgerDirty()) {  // book the dose before the relay closes
    saveLedger();
    controller.clearLedgerDirty();
  }
  applyOutputs(nowMs);
}

uint32_t dosingStatusBits() {
  if (!cfg::DOSING_ENABLED) return 0;
  uint32_t bits = 0;
  switch (controller.state()) {
    case hydro::DoseState::PumpA:         bits |= statusMask(SB_DOSE_A);       break;
    case hydro::DoseState::ABSeparation:  bits |= statusMask(SB_AB_WAIT);      break;
    case hydro::DoseState::PumpB:         bits |= statusMask(SB_DOSE_B);       break;
    case hydro::DoseState::PumpPhDown:    bits |= statusMask(SB_DOSE_PH_DOWN); break;
    case hydro::DoseState::PumpPhUp:      bits |= statusMask(SB_DOSE_PH_UP);   break;
    case hydro::DoseState::MixingLockout: bits |= statusMask(SB_MIX_LOCK);     break;
    case hydro::DoseState::Fault:         bits |= statusMask(SB_DOSE_FAULT);   break;
    case hydro::DoseState::Idle:                                               break;
  }
  const uint8_t flags = controller.flags();
  if (flags & hydro::DosingController::FLAG_CAP_HIT)        bits |= statusMask(SB_DOSE_CAP);
  if (flags & hydro::DosingController::FLAG_NOT_CALIBRATED) bits |= statusMask(SB_DOSE_NOCAL);
  return bits;
}

bool dosingResetFault(uint32_t nowMs) {
  if (!cfg::DOSING_ENABLED) return false;
  return controller.resetFault(nowMs);
}

void dosingPrintSummary(uint32_t nowMs) {
  Serial.print(F("# dosing: "));
  if (!cfg::DOSING_ENABLED) {
    Serial.println(F("DISABLED (DOSING_ENABLED = false; D4-D7 held HIGH = all relays OFF)"));
    return;
  }
  Serial.println(stateName(controller.state()));
  Serial.print(F("#   today (mL): A="));
  Serial.print(controller.dosedTodayMl(hydro::PUMP_NUTRIENT_A), 1);
  Serial.print(F(" B="));
  Serial.print(controller.dosedTodayMl(hydro::PUMP_NUTRIENT_B), 1);
  Serial.print(F(" pH-="));
  Serial.print(controller.dosedTodayMl(hydro::PUMP_PH_DOWN), 1);
  Serial.print(F(" pH+="));
  Serial.print(controller.dosedTodayMl(hydro::PUMP_PH_UP), 1);
  Serial.print(F("   window "));
  Serial.print(controller.windowElapsedMs(nowMs) / 60000UL);
  Serial.println(F(" of 1440 min"));
}
