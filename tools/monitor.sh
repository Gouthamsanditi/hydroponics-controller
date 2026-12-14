#!/usr/bin/env bash
# =============================================================================
#  monitor.sh - open the Serial Monitor at 115200 baud. Ctrl-C to quit.
#
#  Usage:  tools/monitor.sh [port] [logfile]
#  e.g.    tools/monitor.sh                         # just watch
#          tools/monitor.sh "" logs/run1.csv        # watch AND save to a file
#
#  Type a key (e.g. s) and press Enter to send a command to the board.
#  Opening the monitor resets the UNO, so you always see the boot banner.
# =============================================================================
set -euo pipefail
cd "$(dirname "$0")/.."

port="${1:-}"
[ -n "$port" ] || port="$(tools/find_port.sh || true)"
if [ -z "$port" ]; then
  echo "No Arduino found on USB. Check the cable (it must carry data), then run:  tools/find_port.sh"
  exit 1
fi

if [ -n "${2:-}" ]; then
  mkdir -p "$(dirname "$2")"
  echo "Logging to $2 (Ctrl-C to stop)"
  arduino-cli monitor --quiet -p "$port" -c baudrate=115200 | tee "$2"
else
  arduino-cli monitor --quiet -p "$port" -c baudrate=115200
fi
