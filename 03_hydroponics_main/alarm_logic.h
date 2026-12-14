#pragma once
// =============================================================================
//  alarm_logic.h - debounced alarms. Pure logic, no hardware access, so it is
//  unit-tested on a laptop by tests/test_logic.cpp.
// =============================================================================
#include <stdint.h>

namespace hydro {

// Turns ON after `needed` true inputs in a row; turns OFF after `needed`
// false inputs in a row. Used for "sensor error" flags.
class Debouncer {
 public:
  explicit Debouncer(uint8_t needed) : needed_(needed > 0 ? needed : 1) {}

  bool update(bool condition) {
    if (condition == active_) {
      streak_ = 0;
    } else if (++streak_ >= needed_) {
      active_ = condition;
      streak_ = 0;
    }
    return active_;
  }

  bool active() const { return active_; }

 private:
  uint8_t needed_;
  uint8_t streak_ = 0;
  bool    active_ = false;
};

// Watches a value against a [low, high] band.
//  - Goes LOW / HIGH after `needed` readings in a row outside the band on
//    the same side.
//  - Goes back IN_BAND after `needed` readings in a row that are inside the
//    band by at least `hysteresis` (stops the buzzer chattering on a limit).
//  - A reading inside the limits but within the hysteresis margin changes
//    nothing and breaks any streak.
//
// Example (pH band 5.5-6.5, hysteresis 0.05, needed 3):
//   6.7, 6.7        -> still IN_BAND (only 2 high reads)
//   6.7, 6.7, 6.7   -> HIGH
//   6.48 x 3        -> still HIGH (6.48 is inside 6.5 but not by 0.05)
//   6.40 x 3        -> IN_BAND
class BandAlarm {
 public:
  enum class Level : uint8_t { InBand, Low, High };

  BandAlarm(float low, float high, float hysteresis, uint8_t needed)
      : low_(low), high_(high), hyst_(hysteresis), needed_(needed > 0 ? needed : 1) {}

  Level update(float value) {
    Level candidate;
    if (value < low_) {
      candidate = Level::Low;
    } else if (value > high_) {
      candidate = Level::High;
    } else if (value >= low_ + hyst_ && value <= high_ - hyst_) {
      candidate = Level::InBand;
    } else {
      streak_ = 0;  // in the hysteresis margin: no change, streak broken
      return level_;
    }

    if (candidate == level_) {
      streak_ = 0;
    } else {
      if (candidate == pending_) {
        ++streak_;
      } else {
        pending_ = candidate;
        streak_  = 1;
      }
      if (streak_ >= needed_) {
        level_  = candidate;
        streak_ = 0;
      }
    }
    return level_;
  }

  Level level() const { return level_; }

 private:
  float   low_;
  float   high_;
  float   hyst_;
  uint8_t needed_;
  uint8_t streak_  = 0;
  Level   level_   = Level::InBand;
  Level   pending_ = Level::InBand;
};

}  // namespace hydro
