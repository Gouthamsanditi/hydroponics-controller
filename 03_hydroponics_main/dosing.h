#pragma once
// =============================================================================
//  dosing.h - Phase 2 auto-dosing: relay outputs, EEPROM ledger, safety guard.
//  The decisions themselves live in dosing_logic.h.
//
//  While cfg::DOSING_ENABLED is false (the default), only dosingInitPinsSafe()
//  does anything: it holds D4-D7 HIGH so every relay stays OFF.
// =============================================================================
#include <stdint.h>
#include "reading.h"

// FIRST call in setup(): drive D4-D7 to the OFF level, THEN make them outputs.
void     dosingInitPinsSafe();
void     dosingBegin(uint32_t nowMs);
// Call on EVERY loop() pass (pump timing needs it). `fresh` = new reading or nullptr.
void     dosingStep(uint32_t nowMs, const Reading* fresh);
uint32_t dosingStatusBits();                 // StatusBit mask for LCD/CSV
bool     dosingResetFault(uint32_t nowMs);   // serial 'r'
void     dosingPrintSummary(uint32_t nowMs); // serial 's'
