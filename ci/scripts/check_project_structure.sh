#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
# Structure checks of each board in this repo. What only one board needs is in
# ci/ams/check_structure.sh and ci/ecu/check_structure.sh.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

for board in AMS ECU; do
  [[ -d "$board" ]] || continue
  echo "== $board"
  bash "ci/${board,,}/check_structure.sh"
  python3 ci/scripts/check_layers.py "$board"
  python3 ci/scripts/check_switches.py "$board"
done
python3 Tools/settings.py check
python3 Tools/can_messages.py check

echo "Project structure check passed."
