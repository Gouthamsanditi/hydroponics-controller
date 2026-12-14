#pragma once
// =============================================================================
//  sensor_math.h - pure maths, no hardware access.
//
//  Shared by sketch 02 and sketch 03. Both folders hold an IDENTICAL copy
//  (tools/build_all.sh checks this). Edit one, copy it to the other.
//
//  Because nothing here touches a pin, the same file also compiles on a
//  laptop, where tests/test_logic.cpp checks every formula.
// =============================================================================
#include <stdint.h>

namespace hydro {

// DS18B20 special values reported instead of a real temperature.
const float DS18B20_DISCONNECTED_C = -127.0f;  // no reply / CRC error
const float DS18B20_POWER_ON_C     = 85.0f;    // register value before the first conversion

inline float absf(float x) { return x < 0.0f ? -x : x; }

// Sorts `values` in place (insertion sort: fast for ~30 items, no extra RAM)
// and returns the median. For an even count it averages the two middle values.
// Example: {500, 501, 499, 1023} -> sorted {499, 500, 501, 1023} -> 500.5
inline float medianInPlace(uint16_t* values, uint8_t count) {
  if (count == 0) return 0.0f;
  for (uint8_t i = 1; i < count; ++i) {
    const uint16_t key = values[i];
    uint8_t j = i;
    while (j > 0 && values[j - 1] > key) {
      values[j] = values[j - 1];
      --j;
    }
    values[j] = key;
  }
  const uint8_t mid = count / 2;
  if (count % 2 != 0) return static_cast<float>(values[mid]);
  return (static_cast<float>(values[mid - 1]) + static_cast<float>(values[mid])) * 0.5f;
}

// ADC count (0..1023) -> volts.  Example: 512 * 5.0 / 1023 = 2.502 V
inline float adcToVolts(float raw, float vref, float maxCount) {
  return raw * vref / maxCount;
}

// True when a reading sits on 0 V or 5 V: usually a broken or shorted wire.
inline bool adcAtLowRail(float raw, uint16_t margin)  { return raw <= static_cast<float>(margin); }
inline bool adcAtHighRail(float raw, float maxCount, uint16_t margin) {
  return raw >= maxCount - static_cast<float>(margin);
}

// Two-point pH calibration: pH = slope * V + offset.
// slope  = (6.86 - 4.01) / (V_686 - V_401)
// offset = 6.86 - slope * V_686
inline float phSlope(float phA, float voltsA, float phB, float voltsB) {
  return (phA - phB) / (voltsA - voltsB);
}
inline float phOffset(float phA, float voltsA, float slope) { return phA - slope * voltsA; }
inline float phFromVolts(float volts, float slope, float offset) { return slope * volts + offset; }

// DFRobot Analog TDS V1.0 transfer curve -> EC in mS/cm at the water's
// actual temperature, multiplied by the calibration factor K.
// The polynomial gives uS/cm; dividing by 1000 gives mS/cm.
// Example: 1.000 V -> 133.42 - 255.86 + 857.39 = 734.95 uS/cm = 0.735 mS/cm
inline float ecFromVolts_mS(float volts, float kFactor) {
  const float v  = volts < 0.0f ? 0.0f : volts;
  const float uS = (133.42f * v * v * v - 255.86f * v * v + 857.39f * v) * kFactor;
  return uS / 1000.0f;
}

// Temperature compensation to 25 C:  EC_comp = EC_raw / (1 + coeff * (T - 25))
// Example: 1.50 mS/cm at 30 C, coeff 0.02 -> 1.50 / 1.10 = 1.364 mS/cm
inline float ecCompensateTo25C(float ecRaw, float tempC, float coeffPerC) {
  const float factor = 1.0f + coeffPerC * (tempC - 25.0f);
  if (factor < 0.1f) return ecRaw;  // nonsense temperature: do not divide by ~0
  return ecRaw / factor;
}

enum class TempStatus : uint8_t { Ok, Disconnected, PowerOnValue, OutOfRange };

// Decides whether a DS18B20 value can be trusted.
inline TempStatus classifyTemp(float celsius, float minValidC, float maxValidC) {
  if (absf(celsius - DS18B20_DISCONNECTED_C) < 0.5f) return TempStatus::Disconnected;
  if (absf(celsius - DS18B20_POWER_ON_C) < 0.01f)    return TempStatus::PowerOnValue;
  if (celsius < minValidC || celsius > maxValidC)    return TempStatus::OutOfRange;
  return TempStatus::Ok;
}

}  // namespace hydro
