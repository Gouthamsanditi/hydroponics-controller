#pragma once
// =============================================================================
//  display.h - 16x2 I2C LCD. The firmware keeps running if no LCD is found.
// =============================================================================
#include <stdint.h>
#include "reading.h"

bool    displayBegin();        // finds the LCD; false = none found (Serial-only mode)
uint8_t displayAddress();      // 0 when no LCD
void    displayShow(const Reading& r, uint32_t status);
