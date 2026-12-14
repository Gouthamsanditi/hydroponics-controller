#!/usr/bin/env bash
# =============================================================================
#  build_all.sh - one command that checks everything without a board attached:
#    1. the shared headers in sketch 02 and sketch 03 are identical
#    2. all three sketches compile for the Arduino UNO, with all warnings on
#       (warnings from OUR files fail the build; warnings inside the Arduino
#       core or third-party libraries are counted but not ours to fix)
#    3. the laptop logic tests pass (maths, alarms, dosing safety rules)
#
#  Usage:  tools/build_all.sh
# =============================================================================
set -uo pipefail
cd "$(dirname "$0")/.."

FQBN="arduino:avr:uno"
SKETCHES=(01_hardware_smoke_test 02_i2c_scanner_and_calibration 03_hydroponics_main)
SHARED=(sensor_math.h median_sampler.h)
LIBDIR="$(arduino-cli config get directories.user 2>/dev/null || echo "$HOME/Documents/Arduino")/libraries"
mkdir -p build
status=0

echo "== 1. Shared headers =="
for f in "${SHARED[@]}"; do
  if cmp -s "03_hydroponics_main/$f" "02_i2c_scanner_and_calibration/$f"; then
    echo "   ok        $f"
  else
    echo "   DIFFERENT $f  -> copy 03_hydroponics_main/$f into 02_i2c_scanner_and_calibration/"
    status=1
  fi
done

echo "== 2. Compile for $FQBN (--warnings all) =="
for sketch in "${SKETCHES[@]}"; do
  log="build/${sketch}.log"
  if arduino-cli compile --clean --fqbn "$FQBN" --warnings all "$sketch" >"$log" 2>&1; then
    ours=$(grep -E "(warning|error):" "$log" | grep -v -e "/Arduino15/packages/" -e "$LIBDIR" || true)
    other=$(grep -E "warning:" "$log" | grep -c -e "/Arduino15/packages/" -e "$LIBDIR" || true)
    flash=$(grep -Eo "Sketch uses [0-9]+ bytes \([0-9]+%\)" "$log" | grep -Eo "[0-9]+%" || true)
    ram=$(grep -Eo "Global variables use [0-9]+ bytes \([0-9]+%\)" "$log" | grep -Eo "[0-9]+%" || true)
    if [ -n "$ours" ]; then
      echo "   WARNINGS  $sketch"
      echo "$ours" | sed 's/^/             /'
      status=1
    else
      printf "   ok        %-32s flash %4s  RAM %4s  (our warnings: 0, core/library warnings: %s)\n" \
        "$sketch" "$flash" "$ram" "$other"
    fi
  else
    echo "   FAILED    $sketch  (full log: $log)"
    grep -E "error" "$log" | head -20 | sed 's/^/             /'
    status=1
  fi
done

echo "== 3. Laptop logic tests =="
if c++ -std=c++11 -Wall -Wextra -Werror -pedantic -I 03_hydroponics_main \
     tests/test_logic.cpp -o build/test_logic; then
  if ./build/test_logic >build/test_logic.log 2>&1; then
    echo "   ok        $(tail -1 build/test_logic.log)"
  else
    echo "   FAILED    $(tail -1 build/test_logic.log)"
    grep "FAIL" build/test_logic.log | sed 's/^/           /'
    status=1
  fi
else
  echo "   FAILED    the test program did not compile"
  status=1
fi

echo
if [ "$status" -eq 0 ]; then echo "ALL CHECKS PASSED"; else echo "SOMETHING FAILED (see above)"; fi
exit "$status"
