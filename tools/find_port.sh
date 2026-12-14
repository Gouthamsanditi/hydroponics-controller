#!/usr/bin/env bash
# Prints the first USB serial port that looks like an Arduino, or nothing.
#   /dev/cu.usbserial-*     CH340 clone using macOS's built-in driver
#   /dev/cu.wchusbserial*   CH340 clone using the WCH vendor driver
#   /dev/cu.usbmodem*       genuine UNO R3 (ATmega16U2 USB chip)
ls /dev/cu.usbserial* /dev/cu.wchusbserial* /dev/cu.usbmodem* 2>/dev/null | head -1
