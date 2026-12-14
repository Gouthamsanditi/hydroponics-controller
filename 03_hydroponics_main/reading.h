#pragma once
// =============================================================================
//  reading.h - the data passed between modules.
// =============================================================================
#include <stdint.h>

class __FlashStringHelper;  // Arduino's "string stored in flash" type

// One complete set of sensor results, produced once per measurement cycle.
struct Reading {
  uint32_t cycleStartMs;  // when this cycle began
  uint32_t timestampMs;   // when it finished (the CSV timestamp)

  float tempC;            // temperature actually used (may be a fallback)
  bool  tempValid;        // false -> tempC is the last good value, or 25.0 C

  float    phRaw;         // median ADC count (0..1023)
  float    phVolts;
  float    ph;
  bool     phValid;
  uint16_t phSpread;      // max - min of the 30 raw samples (noise)

  float    tdsRaw;
  float    tdsVolts;
  float    ecRawMs;       // EC at the real water temperature, mS/cm
  float    ecCompMs;      // EC compensated to 25 C, mS/cm (alarms use this)
  bool     ecValid;
  uint16_t tdsSpread;
};

// Status flags. The order is the priority used when the LCD rotates through
// several active messages (lowest number first).
enum StatusBit : uint8_t {
  SB_TEMP_ERR = 0,
  SB_PH_ERR,
  SB_EC_ERR,
  SB_PH_LOW,
  SB_PH_HIGH,
  SB_EC_LOW,
  SB_EC_HIGH,
  SB_DOSE_FAULT,
  SB_DOSE_A,
  SB_AB_WAIT,
  SB_DOSE_B,
  SB_DOSE_PH_DOWN,
  SB_DOSE_PH_UP,
  SB_MIX_LOCK,
  SB_DOSE_CAP,
  SB_DOSE_NOCAL,
  SB_PH_UNCAL,
  SB_EC_UNCAL,
  SB_MUTED,
  SB_COUNT
};

inline uint32_t statusMask(StatusBit bit) { return 1UL << bit; }

// Text for each flag: forLcd=false -> CSV token (e.g. "PH_LOW"),
// forLcd=true -> 8-character LCD text (e.g. "PH LOW"). Defined in alerts.cpp.
const __FlashStringHelper* statusText(StatusBit bit, bool forLcd);
