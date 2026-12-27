#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
# The library test, then what the AMS sends to the cell chips against recordings/, for the car and charger builds.
#   cell_monitor/run.sh          compare
#   cell_monitor/run.sh write    write new recordings: only for a change that is wanted
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; out="$here/../build/cell_monitor"; mkdir -p "$out"
# The library alone, without a header of ST, the RTOS or the AMS settings: 1, 4 and 5 chips.
(cd "$here/../.." && "${CC:-gcc}" -std=gnu11 -Wall -Wextra -Wno-unused -Wno-parentheses -Wno-sign-compare \
  -Wno-misleading-indentation -I. -o "$out/library_test" \
  host_tests/cell_monitor/library_test.c drivers/cell_monitor/{adbms*,cell_monitor}.c -lm)
"$out/library_test"
# Outside the library the AMS uses cell_monitor.h, and only the command line cell_debug.h.
if (cd "$here/../.." && grep -rnE 'cell_monitor/(cell_debug|adbms6830_(functions|internal))\.h' app logic board/Core drivers config \
  | grep -vE '^(drivers/cell_monitor|app/cli)/'); then echo "FAIL: use cell_monitor.h"; exit 1; fi
export RIG_MAIN="$here/record.c"; failed=0
for build in wheels drive charger charger_lv; do
  board="${build%_lv}"; [[ $board == charger ]] || board=car     # both cars and both chargers send the same
  RIG_RELAXED=1 RIG_BUILD="$build" bash "$here/../rig/build.sh" "$out/$build"
  for part in calls tasks; do
    file="$here/recordings/$board.$part.txt"
    "$out/$build" "$part" > "$out/$build.$part.txt"
    if [[ "${1:-}" == write ]]; then cp "$out/$build.$part.txt" "$file"
    else python3 "$here/compare.py" "$file" "$out/$build.$part.txt" || failed=1; fi
  done
done
exit $failed
