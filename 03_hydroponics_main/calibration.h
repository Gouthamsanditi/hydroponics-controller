#pragma once
// =============================================================================
//  calibration.h - numbers YOU measure, using sketch 02.
//
//  Sketch 02 prints ready-to-paste lines. Replace the matching lines below,
//  then re-upload this sketch.
//
//  Until a *_CALIBRATED flag is true, the LCD and CSV show PH_UNCAL / EC_UNCAL
//  and Phase 2 dosing refuses to run.
// =============================================================================

namespace cal {

// -----------------------------------------------------------------------------
// ADC reference. The UNO measures 0..5 V as counts 0..1023.
// For pH this number cancels out (calibration uses the same scale).
// For EC, measuring your real 5V pin with a multimeter and entering it here
// makes the TDS voltage more accurate (the EC K factor also absorbs it).
// -----------------------------------------------------------------------------
constexpr float ADC_VREF_V    = 5.00f;
constexpr float ADC_MAX_COUNT = 1023.0f;

// -----------------------------------------------------------------------------
// pH: two-point calibration with pH 6.86 and pH 4.01 buffers (values at 25 C).
//   pH = m * V + b,   m = (6.86 - 4.01) / (V_686 - V_401),   b = 6.86 - m * V_686
// The placeholder voltages below are typical for a pH-4502C board whose
// offset trimmer puts pH 7 near 2.5 V. They are NOT your probe's values.
// -----------------------------------------------------------------------------
constexpr float PH_BUFFER_686 = 6.86f;
constexpr float PH_BUFFER_401 = 4.01f;

constexpr float PH_V_686 = 2.5300f;   // <- replace with sketch 02 output
constexpr float PH_V_401 = 3.0400f;   // <- replace with sketch 02 output
constexpr bool  PH_CALIBRATED = false;

constexpr float PH_SLOPE  = (PH_BUFFER_686 - PH_BUFFER_401) / (PH_V_686 - PH_V_401);
constexpr float PH_OFFSET = PH_BUFFER_686 - PH_SLOPE * PH_V_686;

static_assert(PH_V_686 - PH_V_401 > 0.05f || PH_V_401 - PH_V_686 > 0.05f,
              "PH_V_686 and PH_V_401 are within 50 mV of each other - recalibrate");

// -----------------------------------------------------------------------------
// EC: one-point calibration in 1413 uS/cm solution.
//   EC_raw  = TDS_polynomial(V) * K / 1000            (mS/cm)
//   EC_comp = EC_raw / (1 + 0.02 * (T - 25))          (mS/cm at 25 C)
// -----------------------------------------------------------------------------
constexpr float EC_CAL_K      = 1.0000f;  // <- replace with sketch 02 output
constexpr bool  EC_CALIBRATED = false;
constexpr float EC_TEMP_COEFF_PER_C = 0.02f;

static_assert(EC_CAL_K > 0.2f && EC_CAL_K < 5.0f, "EC_CAL_K looks wrong - recalibrate");

// -----------------------------------------------------------------------------
// Phase 2 pump flow rates (mL per second). Measure each pump: run it for
// 60 s into a measuring cylinder, then mL/s = millilitres / 60.
// -----------------------------------------------------------------------------
constexpr float PUMP_ML_PER_S_NUTRIENT_A = 1.00f;
constexpr float PUMP_ML_PER_S_NUTRIENT_B = 1.00f;
constexpr float PUMP_ML_PER_S_PH_DOWN    = 1.00f;
constexpr float PUMP_ML_PER_S_PH_UP      = 1.00f;
constexpr bool  PUMPS_CALIBRATED = false;

}  // namespace cal
