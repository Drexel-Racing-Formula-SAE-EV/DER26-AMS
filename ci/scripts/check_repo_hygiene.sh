#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
# The same for both boards: no build output in the repo.
set -euo pipefail

echo "Checking for forbidden generated artifacts..."

forbidden_dirs=(
  {AMS,ECU}/build
  {AMS,ECU}/board/{Debug,Release}
  {AMS,ECU}/host_tests/build
  AMS/{Debug,Release}
  sim/hil/esp32_plant/build
  sim/plant/slprj
  build
  ci_artifacts
)

for path in "${forbidden_dirs[@]}"; do
  if [[ -e "$path" ]]; then
    echo "Forbidden generated directory committed or present: $path"
    exit 1
  fi
done

bad_files=$(
  find . \
    -path "./.git" -prune -o \
    \( -name "*.elf" \
    -o -name "*.bin" \
    -o -name "*.hex" \
    -o -name "*.map" \
    -o -name "*.list" \
    -o -name "*.lst" \
    -o -name "*.o" \
    -o -name "*.d" \
    -o -name "*.su" \
    -o -name "*.plist" \
    -o -name "*.slxc" \
    -o -name "*.log" \
    -o -name "*.tmp" \
    -o -name "*.bak" \
    -o -name "*.orig" \
    -o -name "*.rej" \) \
    -print
)

if [[ -n "$bad_files" ]]; then
  echo "Forbidden generated files found:"
  echo "$bad_files"
  exit 1
fi

# PC test programs have no file ending, so look at what is inside.
programs=$(git ls-files -z | xargs -0 -r sh -c 'for f; do [ -f "$f" ] && [ "$(head -c 4 "$f" | tail -c 3)" = ELF ] && echo "$f"; done; true' sh)
if [[ -n "$programs" ]]; then
  echo "Compiled programs are committed:"
  echo "$programs"
  exit 1
fi

echo "Repo hygiene check passed."
