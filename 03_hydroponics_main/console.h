#pragma once
// =============================================================================
//  console.h - Serial output (CSV telemetry, '#' info lines) and key commands.
//
//  Every line that is NOT data starts with '#', so a logger or spreadsheet
//  can skip it. Data lines follow the header:
//    timestamp_ms,temp_c,ph_volts,ph,ec_ms,status
// =============================================================================
#include <stdint.h>
#include "reading.h"

void consoleBegin();                                   // Serial.begin + banner
void consolePrintBootInfo();                           // config/calibration summary + CSV header
void consolePrintCsv(const Reading& r, uint32_t status);
void consolePoll(uint32_t nowMs);                      // reads single-key commands
