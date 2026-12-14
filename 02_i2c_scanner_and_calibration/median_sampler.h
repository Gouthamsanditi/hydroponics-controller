#pragma once
// =============================================================================
//  median_sampler.h - non-blocking "take N readings, keep the median" helper.
//
//  Shared by sketch 02 and sketch 03 (identical copies, checked by
//  tools/build_all.sh).
//
//  Instead of reading the ADC 30 times in a tight burst, it takes ONE reading
//  every `spacingMs` milliseconds, each time update() is called from loop().
//  With 30 samples 5 ms apart the batch covers 150 ms, so short spikes
//  (pump switching, mains hum) land in the discarded tails of the sort.
// =============================================================================
#include <Arduino.h>
#include "sensor_math.h"

template <uint8_t N>
class MedianSampler {
  static_assert(N > 0 && N <= 64, "MedianSampler supports 1..64 samples");

 public:
  // Begin a new batch on `pin`. One throw-away read lets the ADC's input
  // capacitor settle after switching from the previous channel.
  void start(uint8_t pin, uint16_t spacingMs, uint32_t nowMs) {
    pin_       = pin;
    spacingMs_ = spacingMs;
    count_     = 0;
    busy_      = true;
    lastMs_    = nowMs - spacingMs;  // first real sample on the next update()
    (void)analogRead(pin_);
  }

  // Call every loop(). Returns true exactly once, when the batch is complete.
  bool update(uint32_t nowMs) {
    if (!busy_) return false;
    if (nowMs - lastMs_ < spacingMs_) return false;
    lastMs_ = nowMs;
    buf_[count_++] = static_cast<uint16_t>(analogRead(pin_));
    if (count_ < N) return false;

    busy_   = false;
    median_ = hydro::medianInPlace(buf_, N);  // buf_ is now sorted
    spread_ = buf_[N - 1] - buf_[0];
    return true;
  }

  bool     busy()   const { return busy_; }
  float    median() const { return median_; }  // ADC counts, 0..1023
  uint16_t spread() const { return spread_; }  // max - min of the batch (noise)

 private:
  uint16_t buf_[N] = {};
  uint8_t  pin_       = 0;
  uint8_t  count_     = 0;
  bool     busy_      = false;
  uint16_t spacingMs_ = 0;
  uint32_t lastMs_    = 0;
  float    median_    = 0.0f;
  uint16_t spread_    = 0;
};
