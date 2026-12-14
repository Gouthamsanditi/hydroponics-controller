#pragma once
// =============================================================================
//  alerts.h - alarm decisions, status flags and the D8 buzzer.
// =============================================================================
#include <stdint.h>
#include "reading.h"

void     alertsBegin(uint32_t nowMs);                       // buzzer pin + boot chirp
void     alertsEvaluate(const Reading& r, uint32_t nowMs, uint32_t dosingBits);
void     alertsUpdateBuzzer(uint32_t nowMs);                // call every loop()
uint32_t alertsStatus();                                    // StatusBit mask of the last evaluation
bool     alertsToggleMute(uint32_t nowMs);                  // returns true if now muted
void     alertsTestBeep(uint32_t nowMs);                    // one 200 ms beep
