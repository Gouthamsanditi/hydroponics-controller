#pragma once
// =============================================================================
//  sensors.h - the non-blocking measurement cycle (temperature, pH, EC).
// =============================================================================
#include <stdint.h>
#include "reading.h"

void sensorsBegin(uint32_t nowMs);

// Call every loop(). Returns a pointer to a NEW Reading on the one pass where
// a measurement cycle completes (every CYCLE_PERIOD_MS); nullptr otherwise.
const Reading* sensorsUpdate(uint32_t nowMs);

bool sensorsTempProbeFound();
void sensorsPrintTempProbe();  // ROM address or "not found", for the console
