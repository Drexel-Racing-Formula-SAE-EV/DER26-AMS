#!/usr/bin/env bash
# What the AMS sends to the cell chips against recordings/, for the car and charger builds.
#   cell_monitor/run.sh          compare
#   cell_monitor/run.sh write    write new recordings: only for a change that is wanted
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; out="$here/../build/cell_monitor"; mkdir -p "$out"
# The library needs nothing from ST or the RTOS: it compiles without their headers.
for f in "$here"/../../drivers/cell_monitor/adbms*.c; do
  "${CC:-gcc}" -std=gnu11 -w -I"$here/../.." -DAMS_BUILD_PROFILE=4 -c "$f" -o "$out/alone.o"
done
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
