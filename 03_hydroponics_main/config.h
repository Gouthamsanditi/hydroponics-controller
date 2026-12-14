#pragma once
// =============================================================================
//  config.h - every setting you might want to change, in one place:
//  pins, timing, alarm limits and feature switches.
//
//  Numbers you MEASURE (calibration) live in calibration.h instead.
// =============================================================================
#include <Arduino.h>

#define FIRMWARE_NAME    "hydroponics-controller"
#define FIRMWARE_VERSION "1.0.0"

namespace cfg {

// -----------------------------------------------------------------------------
// Pin map - must match the wiring diagram
// -----------------------------------------------------------------------------
constexpr uint8_t PIN_PH_ANALOG  = A0;  // pH-4502C "PO" output
constexpr uint8_t PIN_TDS_ANALOG = A1;  // Analog TDS V1.0 "A" output
constexpr uint8_t PIN_TDS_POWER  = 9;   // TDS board VCC wire goes here (not to 5 V)
constexpr uint8_t PIN_ONE_WIRE   = 2;   // DS18B20 data, 4.7 kOhm pull-up to 5 V
constexpr uint8_t PIN_BUZZER     = 8;   // 5 V active buzzer, HIGH = sound
// A4 (SDA) and A5 (SCL) are used by the LCD through the Wire library.

// Phase 2 relay inputs. The relay board is ACTIVE-LOW: LOW = pump ON.
constexpr uint8_t PIN_PUMP_NUTRIENT_A = 4;  // relay IN1 -> Pump 1
constexpr uint8_t PIN_PUMP_NUTRIENT_B = 5;  // relay IN2 -> Pump 2
constexpr uint8_t PIN_PUMP_PH_DOWN    = 6;  // relay IN3 -> Pump 3
constexpr uint8_t PIN_PUMP_PH_UP      = 7;  // relay IN4 -> Pump 4 (reserved)
constexpr uint8_t RELAY_ON_LEVEL      = LOW;
constexpr uint8_t RELAY_OFF_LEVEL     = HIGH;

// -----------------------------------------------------------------------------
// Feature switches
// -----------------------------------------------------------------------------
// true  = TDS board powered from D9 and switched OFF while pH is read.
//         This stops the EC probe's AC signal disturbing the pH probe.
// false = TDS board VCC is on the 5 V rail; D9 is simply held HIGH.
constexpr bool TDS_POWER_GATING = true;

// Phase 2 master switch. While false, no pump can ever turn on.
constexpr bool DOSING_ENABLED = false;

// Reset the board automatically if the firmware ever freezes for 4 s.
constexpr bool WATCHDOG_ENABLED = true;

// -----------------------------------------------------------------------------
// Serial and measurement timing
// -----------------------------------------------------------------------------
constexpr uint32_t SERIAL_BAUD       = 115200UL;
constexpr uint32_t CYCLE_PERIOD_MS   = 2000UL;  // one full reading every 2 s
constexpr uint8_t  MEDIAN_SAMPLES    = 30;      // readings per median
constexpr uint16_t SAMPLE_SPACING_MS = 5;       // 30 x 5 ms = 150 ms per sensor
constexpr uint32_t PH_SETTLE_MS      = 500UL;   // TDS must be OFF this long before pH is read
constexpr uint32_t TDS_SETTLE_MS     = 1000UL;  // TDS board warm-up after power-on
constexpr uint8_t  TEMP_RESOLUTION_BITS = 12;   // 0.0625 C steps, 750 ms conversion

// -----------------------------------------------------------------------------
// Sensor sanity limits (outside these, a reading is treated as an ERROR)
// -----------------------------------------------------------------------------
constexpr float    TEMP_FALLBACK_C  = 25.0f;  // used until the first good reading
constexpr float    TEMP_MIN_VALID_C = 0.0f;
constexpr float    TEMP_MAX_VALID_C = 50.0f;
constexpr float    PH_MIN_VALID     = 0.0f;
constexpr float    PH_MAX_VALID     = 14.0f;
constexpr float    TDS_MAX_VALID_V  = 3.0f;   // board tops out near 2.3 V
constexpr uint16_t ADC_RAIL_MARGIN  = 2;      // within 2 counts of 0 / 1023 = wire fault

// -----------------------------------------------------------------------------
// Alarm limits (buzzer + LCD). An alarm needs N reads in a row to start and
// N reads back inside the limits by the hysteresis margin to clear.
// -----------------------------------------------------------------------------
constexpr float   PH_ALARM_LOW           = 5.5f;
constexpr float   PH_ALARM_HIGH          = 6.5f;
constexpr float   PH_ALARM_HYSTERESIS    = 0.05f;
constexpr float   EC_ALARM_LOW_MS        = 1.0f;   // mS/cm, compensated to 25 C
constexpr float   EC_ALARM_HIGH_MS       = 2.0f;   // TDS V1.0 saturates near 2.2
constexpr float   EC_ALARM_HYSTERESIS_MS = 0.05f;
constexpr uint8_t ALARM_CONSECUTIVE_READS        = 3;
constexpr uint8_t SENSOR_ERROR_CONSECUTIVE_READS = 3;

// Buzzer: double chirp every 2 s while an alarm is active.
constexpr uint32_t BUZZER_BEEP_MS           = 120UL;
constexpr uint32_t BUZZER_PATTERN_PERIOD_MS = 2000UL;
constexpr uint32_t BUZZER_BOOT_CHIRP_MS     = 60UL;
constexpr uint32_t BUZZER_TEST_BEEP_MS      = 200UL;
constexpr uint32_t BUZZER_MUTE_MS           = 30UL * 60UL * 1000UL;  // 'm' key mutes 30 min

// -----------------------------------------------------------------------------
// LCD
// -----------------------------------------------------------------------------
// 0x00 = auto-detect (tries 0x27, then 0x3F, then the rest of both ranges).
// Or put the address that sketch 02 printed, e.g. 0x27.
constexpr uint8_t  LCD_I2C_ADDRESS = 0x00;
constexpr uint8_t  LCD_COLS        = 16;
constexpr uint8_t  LCD_ROWS        = 2;
constexpr uint32_t I2C_TIMEOUT_US  = 25000UL;  // a bad I2C wire can never freeze the loop

// -----------------------------------------------------------------------------
// Phase 2 dosing (only used when DOSING_ENABLED is true)
// -----------------------------------------------------------------------------
constexpr float DOSE_EC_BELOW_MS       = 1.0f;  // add Nutrient A + B when EC is below this
constexpr float DOSE_EC_BLOCK_ABOVE_MS = 2.0f;  // EC above this: no pumps at all, alarm only
constexpr float DOSE_PH_ABOVE          = 6.5f;  // add pH Down when pH is above this
constexpr float DOSE_PH_BELOW          = 5.5f;  // add pH Up when pH is below this...
constexpr bool  PH_UP_PUMP_INSTALLED   = false; // ...but only if Pump 4 is fitted

constexpr float DOSE_NUTRIENT_ML = 2.0f;  // per part: 2 mL of A, then 2 mL of B
constexpr float DOSE_PH_ML       = 1.0f;

// Most mL each pump may add per 24 h. Scale these to your reservoir volume.
constexpr float DAILY_MAX_ML_NUTRIENT_A = 40.0f;
constexpr float DAILY_MAX_ML_NUTRIENT_B = 40.0f;
constexpr float DAILY_MAX_ML_PH_DOWN    = 15.0f;
constexpr float DAILY_MAX_ML_PH_UP      = 15.0f;

constexpr uint32_t AB_SEPARATION_MS     = 60UL * 1000UL;       // wait between A and B
constexpr uint32_t MIXING_LOCKOUT_MS    = 5UL * 60UL * 1000UL; // after every dose
constexpr uint32_t PH_REVERSAL_BLOCK_MS = 30UL * 60UL * 1000UL;// no pH Up right after pH Down (and vice versa)
constexpr uint32_t PUMP_MAX_ON_MS       = 10000UL;             // hard cap per pump run
constexpr uint32_t PUMP_GUARD_MARGIN_MS = 500UL;               // independent watchdog on top of the cap
constexpr uint32_t DAILY_WINDOW_MS      = 24UL * 60UL * 60UL * 1000UL;
constexpr uint8_t  DOSE_CONFIRM_READS       = 3;  // same need on 3 fresh reads before dosing
constexpr uint8_t  DOSE_FAULT_CONFIRM_READS = 3;  // 3 bad reads in a row latch a FAULT

// -----------------------------------------------------------------------------
// Compile-time checks: the build fails with a clear message if these break.
// -----------------------------------------------------------------------------
static_assert(PH_SETTLE_MS + TDS_SETTLE_MS +
                  2UL * MEDIAN_SAMPLES * SAMPLE_SPACING_MS < CYCLE_PERIOD_MS,
              "Settle + sampling time no longer fits inside CYCLE_PERIOD_MS");
static_assert((750UL >> (12 - TEMP_RESOLUTION_BITS)) < CYCLE_PERIOD_MS,
              "DS18B20 conversion is slower than one measurement cycle");
static_assert(TEMP_RESOLUTION_BITS >= 9 && TEMP_RESOLUTION_BITS <= 12,
              "DS18B20 resolution must be 9..12 bits");
static_assert(PH_ALARM_LOW + 2 * PH_ALARM_HYSTERESIS < PH_ALARM_HIGH,
              "pH alarm band is narrower than its hysteresis");
static_assert(EC_ALARM_LOW_MS + 2 * EC_ALARM_HYSTERESIS_MS < EC_ALARM_HIGH_MS,
              "EC alarm band is narrower than its hysteresis");
static_assert(PUMP_MAX_ON_MS <= 30000UL, "A pump run longer than 30 s is not a 'small dose'");

}  // namespace cfg
