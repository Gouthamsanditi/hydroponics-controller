// =============================================================================
//  alerts.cpp - turns readings into status flags and drives the buzzer.
//
//  Buzzer sounds (double chirp every 2 s) when, after 3 reads in a row:
//    - pH is outside 5.5-6.5, or EC is outside 1.0-2.0 mS/cm, or
//    - the pH or EC reading is invalid (wire fault), or
//    - Phase 2 dosing has latched a FAULT.
//  A temperature error alone shows TEMP ERR on the LCD but does not buzz.
// =============================================================================
#include "alerts.h"

#include <Arduino.h>

#include "config.h"
#include "calibration.h"
#include "alarm_logic.h"

namespace {

hydro::BandAlarm phAlarm(cfg::PH_ALARM_LOW, cfg::PH_ALARM_HIGH,
                         cfg::PH_ALARM_HYSTERESIS, cfg::ALARM_CONSECUTIVE_READS);
hydro::BandAlarm ecAlarm(cfg::EC_ALARM_LOW_MS, cfg::EC_ALARM_HIGH_MS,
                         cfg::EC_ALARM_HYSTERESIS_MS, cfg::ALARM_CONSECUTIVE_READS);
hydro::Debouncer phError(cfg::SENSOR_ERROR_CONSECUTIVE_READS);
hydro::Debouncer ecError(cfg::SENSOR_ERROR_CONSECUTIVE_READS);

uint32_t status        = 0;
bool     alarmActive   = false;
uint32_t alarmSinceMs  = 0;
bool     muted         = false;
uint32_t mutedSinceMs  = 0;
bool     chirpActive   = false;  // boot chirp or test beep
uint32_t chirpStartMs  = 0;
uint32_t chirpLengthMs = 0;
bool     buzzerOn      = false;

void startChirp(uint32_t nowMs, uint32_t lengthMs) {
  chirpActive   = true;
  chirpStartMs  = nowMs;
  chirpLengthMs = lengthMs;
}

}  // namespace

// CSV token / 8-character LCD text for each status flag.
const __FlashStringHelper* statusText(StatusBit bit, bool forLcd) {
  switch (bit) {
    case SB_TEMP_ERR:     return forLcd ? F("TEMP ERR") : F("TEMP_ERR");
    case SB_PH_ERR:       return forLcd ? F("PH ERR")   : F("PH_ERR");
    case SB_EC_ERR:       return forLcd ? F("EC ERR")   : F("EC_ERR");
    case SB_PH_LOW:       return forLcd ? F("PH LOW")   : F("PH_LOW");
    case SB_PH_HIGH:      return forLcd ? F("PH HIGH")  : F("PH_HIGH");
    case SB_EC_LOW:       return forLcd ? F("EC LOW")   : F("EC_LOW");
    case SB_EC_HIGH:      return forLcd ? F("EC HIGH")  : F("EC_HIGH");
    case SB_DOSE_FAULT:   return forLcd ? F("DOSE FLT") : F("DOSE_FAULT");
    case SB_DOSE_A:       return forLcd ? F("DOSE A")   : F("DOSE_A");
    case SB_AB_WAIT:      return forLcd ? F("AB WAIT")  : F("AB_WAIT");
    case SB_DOSE_B:       return forLcd ? F("DOSE B")   : F("DOSE_B");
    case SB_DOSE_PH_DOWN: return forLcd ? F("PH DOWN")  : F("DOSE_PH_DOWN");
    case SB_DOSE_PH_UP:   return forLcd ? F("PH UP")    : F("DOSE_PH_UP");
    case SB_MIX_LOCK:     return forLcd ? F("MIXING")   : F("MIX_LOCK");
    case SB_DOSE_CAP:     return forLcd ? F("DAY CAP")  : F("DOSE_CAP");
    case SB_DOSE_NOCAL:   return forLcd ? F("NO DOSE")  : F("DOSE_NOCAL");
    case SB_PH_UNCAL:     return forLcd ? F("PH NOCAL") : F("PH_UNCAL");
    case SB_EC_UNCAL:     return forLcd ? F("EC NOCAL") : F("EC_UNCAL");
    case SB_MUTED:        return forLcd ? F("MUTED")    : F("MUTED");
    case SB_COUNT:        break;
  }
  return F("?");
}

void alertsBegin(uint32_t nowMs) {
  pinMode(cfg::PIN_BUZZER, OUTPUT);
  digitalWrite(cfg::PIN_BUZZER, LOW);
  startChirp(nowMs, cfg::BUZZER_BOOT_CHIRP_MS);  // "I'm alive" chirp, non-blocking
}

void alertsEvaluate(const Reading& r, uint32_t nowMs, uint32_t dosingBits) {
  // A reading that is not valid must not move the alarm: keep the last state.
  if (r.phValid) phAlarm.update(r.ph);
  if (r.ecValid) ecAlarm.update(r.ecCompMs);
  phError.update(!r.phValid);
  ecError.update(!r.ecValid);

  uint32_t s = dosingBits;
  if (!r.tempValid) s |= statusMask(SB_TEMP_ERR);
  if (!r.phValid)   s |= statusMask(SB_PH_ERR);
  if (!r.ecValid)   s |= statusMask(SB_EC_ERR);

  if (phAlarm.level() == hydro::BandAlarm::Level::Low)  s |= statusMask(SB_PH_LOW);
  if (phAlarm.level() == hydro::BandAlarm::Level::High) s |= statusMask(SB_PH_HIGH);
  if (ecAlarm.level() == hydro::BandAlarm::Level::Low)  s |= statusMask(SB_EC_LOW);
  if (ecAlarm.level() == hydro::BandAlarm::Level::High) s |= statusMask(SB_EC_HIGH);

  if (!cal::PH_CALIBRATED) s |= statusMask(SB_PH_UNCAL);
  if (!cal::EC_CALIBRATED) s |= statusMask(SB_EC_UNCAL);
  if (muted)               s |= statusMask(SB_MUTED);
  status = s;

  const bool shouldAlarm = phAlarm.level() != hydro::BandAlarm::Level::InBand ||
                           ecAlarm.level() != hydro::BandAlarm::Level::InBand ||
                           phError.active() || ecError.active() ||
                           (dosingBits & statusMask(SB_DOSE_FAULT)) != 0;
  if (shouldAlarm && !alarmActive) alarmSinceMs = nowMs;  // start the pattern cleanly
  alarmActive = shouldAlarm;
}

void alertsUpdateBuzzer(uint32_t nowMs) {
  if (muted && (nowMs - mutedSinceMs) >= cfg::BUZZER_MUTE_MS) muted = false;

  bool on = false;
  if (chirpActive) {
    if (nowMs - chirpStartMs < chirpLengthMs) on = true;
    else chirpActive = false;
  }
  if (alarmActive && !muted) {
    // Double chirp: ON 0-120 ms, OFF 120-240, ON 240-360, then quiet until 2 s.
    const uint32_t t = (nowMs - alarmSinceMs) % cfg::BUZZER_PATTERN_PERIOD_MS;
    if (t < cfg::BUZZER_BEEP_MS ||
        (t >= 2 * cfg::BUZZER_BEEP_MS && t < 3 * cfg::BUZZER_BEEP_MS)) {
      on = true;
    }
  }
  if (on != buzzerOn) {  // only touch the pin when the state changes
    digitalWrite(cfg::PIN_BUZZER, on ? HIGH : LOW);
    buzzerOn = on;
  }
}

uint32_t alertsStatus() { return status; }

bool alertsToggleMute(uint32_t nowMs) {
  muted = !muted;
  mutedSinceMs = nowMs;
  if (muted) status |= statusMask(SB_MUTED);
  else status &= ~statusMask(SB_MUTED);
  return muted;
}

void alertsTestBeep(uint32_t nowMs) { startChirp(nowMs, cfg::BUZZER_TEST_BEEP_MS); }
