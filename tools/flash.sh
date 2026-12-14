#!/usr/bin/env bash
# =============================================================================
#  flash.sh - compile one sketch and upload it to the UNO.
#
#  Usage:  tools/flash.sh <sketch-folder> [port]
#  e.g.    tools/flash.sh 01_hardware_smoke_test
#          tools/flash.sh 03_hydroponics_main /dev/cu.usbserial-1420
#
#  With no port given it picks the first USB serial device it can find.
# =============================================================================
set -euo pipefail
cd "$(dirname "$0")/.."

sketch="${1:?usage: tools/flash.sh <sketch-folder> [port]}"
sketch="${sketch%/}"
port="${2:-$(tools/find_port.sh || true)}"

if [ -z "$port" ]; then
  echo "No Arduino found on USB."
  echo "  - Use a DATA USB cable (many cheap cables only charge)."
  echo "  - Then run:  tools/find_port.sh   (it should print /dev/cu.usbmodem... or /dev/cu.usbserial-...)"
  exit 1
fi

echo "Compiling and uploading $sketch to $port ..."
arduino-cli compile --fqbn arduino:avr:uno --upload --port "$port" "$sketch"
echo
echo "Done. Watch the output with:  tools/monitor.sh $port"
