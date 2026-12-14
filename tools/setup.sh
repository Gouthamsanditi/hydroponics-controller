#!/usr/bin/env bash
# =============================================================================
#  setup.sh - install the exact toolchain and libraries this project is tested
#  with. This file is the project's dependency "lock file".
#
#  Needs arduino-cli:  brew install arduino-cli   (macOS)
#                      https://arduino.github.io/arduino-cli/latest/installation/
#
#  Usage:  tools/setup.sh
# =============================================================================
set -euo pipefail

arduino-cli core update-index
arduino-cli core install arduino:avr@1.8.8
arduino-cli lib install "OneWire@2.3.8" "DallasTemperature@4.0.6" "LiquidCrystal I2C@1.1.2"

echo
echo "Done. Check everything with:  tools/build_all.sh"
