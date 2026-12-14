#pragma once
// =============================================================================
//  dosing_logic.h - Phase 2 auto-dosing decision engine (finite state machine).
//
//  Pure logic: it never touches a pin. It only DECIDES which pump should be
//  on. dosing.cpp turns that decision into relay outputs, adds an independent
//  hardware time guard, and saves the daily totals to EEPROM.
//  Because it is pure, tests/test_logic.cpp drives it on a laptop with a fake
//  clock and checks every safety rule.
//
//  States:
//    MixingLockout --5 min--> Idle                  (also the state after boot)
//    Idle --EC low x3--> PumpA --done--> ABSeparation --60 s--> PumpB --done--> MixingLockout
//    Idle --EC ok, pH high x3--> PumpPhDown --done--> MixingLockout
//    Idle --EC ok, pH low x3, Pump 4 fitted--> PumpPhUp --done--> MixingLockout
//    any --3 invalid readings in a row--> Fault (all pumps OFF until resetFault())
//
//  Safety rules enforced here:
//    - one pump at a time; EC is corrected before pH
//    - A and B never run together; B only after the separation wait
//    - every dose is followed by a mixing lockout before the next decision
//    - only readings that STARTED after the lockout ended are used
//    - the same need must appear on N fresh readings in a row
//    - EC above the block limit: no pumps at all (only fresh water fixes it)
//    - pH Up and pH Down cannot follow each other within the reversal block
//    - per-pump daily cap; the dose is booked BEFORE the pump starts
//    - each pump run is capped at pumpMaxOnMs
//    - nothing runs unless pH, EC and pump flow are all calibrated
// =============================================================================
#include <stdint.h>

namespace hydro {

enum PumpId : uint8_t {
  PUMP_NUTRIENT_A = 0,
  PUMP_NUTRIENT_B = 1,
  PUMP_PH_DOWN    = 2,
  PUMP_PH_UP      = 3,
  PUMP_COUNT      = 4,
  PUMP_NONE       = 0xFF
};

struct DosingConfig {
  float    ecDoseBelowMs;
  float    ecBlockAboveMs;
  float    phDoseAbove;
  float    phDoseBelow;
  bool     phUpInstalled;
  float    nutrientDoseMl;
  float    phDoseMl;
  float    pumpMlPerS[PUMP_COUNT];
  float    dailyMaxMl[PUMP_COUNT];
  uint32_t abSeparationMs;
  uint32_t mixingLockoutMs;
  uint32_t phReversalBlockMs;
  uint32_t pumpMaxOnMs;
  uint32_t dailyWindowMs;
  uint8_t  confirmReads;
  uint8_t  faultConfirmReads;
  bool     calibrated;  // pH, EC and pump flow all calibrated
};

struct DosingReading {
  uint32_t cycleStartMs;
  bool     valid;  // pH, EC and temperature all trustworthy
  float    ph;
  float    ecMs;   // compensated to 25 C
};

enum class DoseState : uint8_t {
  Idle, PumpA, ABSeparation, PumpB, PumpPhDown, PumpPhUp, MixingLockout, Fault
};

class DosingController {
 public:
  static const uint8_t FLAG_CAP_HIT        = 0x01;  // a needed pump hit its daily cap
  static const uint8_t FLAG_EC_HIGH        = 0x02;  // EC too high: dosing blocked
  static const uint8_t FLAG_NOT_CALIBRATED = 0x04;  // calibration missing: dosing blocked

  explicit DosingController(const DosingConfig& cfg) : cfg_(cfg) {}

  // `dosedTodayMl` = totals loaded from EEPROM (nullptr = all zero).
  // Starts in a mixing lockout so the sensors settle after every reset.
  void begin(uint32_t nowMs, const float* dosedTodayMl) {
    for (uint8_t i = 0; i < PUMP_COUNT; ++i) {
      dosedMl_[i] = (dosedTodayMl != nullptr) ? dosedTodayMl[i] : 0.0f;
    }
    windowStartMs_ = nowMs;
    invalidStreak_ = 0;
    lastPhPump_    = PUMP_NONE;
    enter(DoseState::MixingLockout, nowMs);
  }

  // Call on EVERY loop() pass. `fresh` is non-null only right after a new
  // sensor reading completed.
  void step(uint32_t nowMs, const DosingReading* fresh) {
    rollDailyWindow(nowMs);
    if (fresh != nullptr) trackValidity(*fresh);

    switch (state_) {
      case DoseState::Idle:
        if (fresh != nullptr) decide(nowMs, *fresh);
        break;

      case DoseState::PumpA:
        if (pumpFinished(nowMs)) enter(DoseState::ABSeparation, nowMs);
        break;

      case DoseState::ABSeparation:
        if (nowMs - stateSinceMs_ >= cfg_.abSeparationMs) {
          if (startPump(PUMP_NUTRIENT_B, cfg_.nutrientDoseMl, nowMs)) {
            enter(DoseState::PumpB, nowMs);
          } else {
            flags_ |= FLAG_CAP_HIT;
            enter(DoseState::MixingLockout, nowMs);
          }
        }
        break;

      case DoseState::PumpB:
        if (pumpFinished(nowMs)) enter(DoseState::MixingLockout, nowMs);
        break;

      case DoseState::PumpPhDown:
      case DoseState::PumpPhUp:
        if (pumpFinished(nowMs)) {
          lastPhPump_   = (state_ == DoseState::PumpPhDown) ? PUMP_PH_DOWN : PUMP_PH_UP;
          lastPhDoseMs_ = nowMs;
          enter(DoseState::MixingLockout, nowMs);
        }
        break;

      case DoseState::MixingLockout:
        if (nowMs - stateSinceMs_ >= cfg_.mixingLockoutMs) enter(DoseState::Idle, nowMs);
        break;

      case DoseState::Fault:
        activePump_ = PUMP_NONE;
        break;
    }
  }

  // Latches the FAULT state: all pumps OFF until resetFault().
  void forceFault() {
    state_      = DoseState::Fault;
    activePump_ = PUMP_NONE;
    needStreak_ = 0;
  }

  // A person clears the fault (serial command 'r'). Returns false if there was none.
  bool resetFault(uint32_t nowMs) {
    if (state_ != DoseState::Fault) return false;
    invalidStreak_ = 0;
    enter(DoseState::Idle, nowMs);
    return true;
  }

  DoseState state()       const { return state_; }
  uint8_t   activePump()  const { return activePump_; }  // PUMP_NONE when all OFF
  uint8_t   flags()       const { return flags_; }
  float     dosedTodayMl(uint8_t pump) const { return pump < PUMP_COUNT ? dosedMl_[pump] : 0.0f; }
  uint32_t  windowElapsedMs(uint32_t nowMs) const { return nowMs - windowStartMs_; }
  bool      ledgerDirty() const { return ledgerDirty_; }
  void      clearLedgerDirty()  { ledgerDirty_ = false; }

 private:
  enum class Need : uint8_t { None, Nutrients, PhDown, PhUp };

  void enter(DoseState s, uint32_t nowMs) {
    state_        = s;
    stateSinceMs_ = nowMs;
    const bool pumping = (s == DoseState::PumpA || s == DoseState::PumpB ||
                          s == DoseState::PumpPhDown || s == DoseState::PumpPhUp);
    if (!pumping) activePump_ = PUMP_NONE;
    if (s == DoseState::Idle) {
      idleSinceMs_ = nowMs;
      needStreak_  = 0;
      lastNeed_    = Need::None;
    }
  }

  void rollDailyWindow(uint32_t nowMs) {
    if (nowMs - windowStartMs_ < cfg_.dailyWindowMs) return;
    for (uint8_t i = 0; i < PUMP_COUNT; ++i) dosedMl_[i] = 0.0f;
    windowStartMs_ = nowMs;
    ledgerDirty_   = true;
    flags_ &= static_cast<uint8_t>(~FLAG_CAP_HIT);
  }

  void trackValidity(const DosingReading& r) {
    if (r.valid) {
      invalidStreak_ = 0;
      return;
    }
    if (invalidStreak_ < 255) ++invalidStreak_;
    if (invalidStreak_ >= cfg_.faultConfirmReads) forceFault();
  }

  // Pump run time for `ml`, capped at pumpMaxOnMs. 0 = cannot dose.
  uint32_t runTimeMs(uint8_t pump, float ml) const {
    const float rate = cfg_.pumpMlPerS[pump];
    if (rate <= 0.0f || ml <= 0.0f) return 0;
    float ms = ml / rate * 1000.0f;
    if (ms > static_cast<float>(cfg_.pumpMaxOnMs)) ms = static_cast<float>(cfg_.pumpMaxOnMs);
    if (ms < 1.0f) return 0;
    return static_cast<uint32_t>(ms);
  }

  float mlForRunTime(uint8_t pump, uint32_t runMs) const {
    return cfg_.pumpMlPerS[pump] * static_cast<float>(runMs) / 1000.0f;
  }

  bool hasRoomFor(uint8_t pump, float ml) const {
    const uint32_t runMs = runTimeMs(pump, ml);
    if (runMs == 0) return false;
    return dosedMl_[pump] + mlForRunTime(pump, runMs) <= cfg_.dailyMaxMl[pump];
  }

  // Books the dose in the daily ledger FIRST, then marks the pump active.
  bool startPump(uint8_t pump, float ml, uint32_t nowMs) {
    if (!hasRoomFor(pump, ml)) return false;
    const uint32_t runMs = runTimeMs(pump, ml);
    dosedMl_[pump] += mlForRunTime(pump, runMs);
    ledgerDirty_ = true;
    activePump_  = pump;
    pumpStartMs_ = nowMs;
    pumpRunMs_   = runMs;
    return true;
  }

  bool pumpFinished(uint32_t nowMs) {
    if (nowMs - pumpStartMs_ < pumpRunMs_) return false;
    activePump_ = PUMP_NONE;
    return true;
  }

  bool reversalBlocked(uint8_t pump, uint32_t nowMs) const {
    return lastPhPump_ != PUMP_NONE && lastPhPump_ != pump &&
           (nowMs - lastPhDoseMs_) < cfg_.phReversalBlockMs;
  }

  Need choosePh(uint8_t pump, uint32_t nowMs) {
    if (reversalBlocked(pump, nowMs)) return Need::None;
    if (!hasRoomFor(pump, cfg_.phDoseMl)) {
      flags_ |= FLAG_CAP_HIT;
      return Need::None;
    }
    return (pump == PUMP_PH_DOWN) ? Need::PhDown : Need::PhUp;
  }

  void decide(uint32_t nowMs, const DosingReading& r) {
    flags_ = 0;
    if (!cfg_.calibrated) {
      flags_ |= FLAG_NOT_CALIBRATED;
      needStreak_ = 0;
      return;
    }
    if (!r.valid) {
      needStreak_ = 0;
      return;
    }
    // Ignore readings that began before the lockout ended (unmixed tank).
    if (static_cast<int32_t>(r.cycleStartMs - idleSinceMs_) < 0) return;

    Need need = Need::None;
    if (r.ecMs > cfg_.ecBlockAboveMs) {
      flags_ |= FLAG_EC_HIGH;
    } else {
      if (r.ecMs < cfg_.ecDoseBelowMs) {
        if (hasRoomFor(PUMP_NUTRIENT_A, cfg_.nutrientDoseMl) &&
            hasRoomFor(PUMP_NUTRIENT_B, cfg_.nutrientDoseMl)) {
          need = Need::Nutrients;
        } else {
          flags_ |= FLAG_CAP_HIT;  // cannot feed: fall through and check pH instead
        }
      }
      if (need == Need::None) {
        if (r.ph > cfg_.phDoseAbove) {
          need = choosePh(PUMP_PH_DOWN, nowMs);
        } else if (r.ph < cfg_.phDoseBelow && cfg_.phUpInstalled) {
          need = choosePh(PUMP_PH_UP, nowMs);
        }
      }
    }

    if (need == Need::None) {
      needStreak_ = 0;
      lastNeed_   = Need::None;
      return;
    }
    if (need == lastNeed_) {
      ++needStreak_;
    } else {
      lastNeed_   = need;
      needStreak_ = 1;
    }
    if (needStreak_ < cfg_.confirmReads) return;

    needStreak_ = 0;
    lastNeed_   = Need::None;
    switch (need) {
      case Need::Nutrients:
        if (startPump(PUMP_NUTRIENT_A, cfg_.nutrientDoseMl, nowMs)) enter(DoseState::PumpA, nowMs);
        break;
      case Need::PhDown:
        if (startPump(PUMP_PH_DOWN, cfg_.phDoseMl, nowMs)) enter(DoseState::PumpPhDown, nowMs);
        break;
      case Need::PhUp:
        if (startPump(PUMP_PH_UP, cfg_.phDoseMl, nowMs)) enter(DoseState::PumpPhUp, nowMs);
        break;
      case Need::None:
        break;
    }
  }

  const DosingConfig& cfg_;
  DoseState state_         = DoseState::MixingLockout;
  uint32_t  stateSinceMs_  = 0;
  uint32_t  idleSinceMs_   = 0;
  uint8_t   activePump_    = PUMP_NONE;
  uint32_t  pumpStartMs_   = 0;
  uint32_t  pumpRunMs_     = 0;
  uint8_t   invalidStreak_ = 0;
  Need      lastNeed_      = Need::None;
  uint8_t   needStreak_    = 0;
  uint8_t   lastPhPump_    = PUMP_NONE;
  uint32_t  lastPhDoseMs_  = 0;
  uint32_t  windowStartMs_ = 0;
  float     dosedMl_[PUMP_COUNT] = {0.0f, 0.0f, 0.0f, 0.0f};
  bool      ledgerDirty_   = false;
  uint8_t   flags_         = 0;
};

}  // namespace hydro
