#!/usr/bin/env bash
# Build a flashable release with the settings saved in ci/stm32/presets.
#   ci/stm32/build_release.sh [preset] [output directory]
# Commit first: the image records the commit it was built from.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
preset="${1:-wheels-up-60s}"; out="$(realpath -m "${2:-release/$preset}")"
set -a; . "ci/stm32/presets/$preset.env"; set +a
export SOURCE_DATE_EPOCH="${SOURCE_DATE_EPOCH:-$(git log -1 --format=%ct)}"
bash ci/stm32/build_ams_headless_gcc.sh
build="$(ls -td AMS/build/Release.*/ | head -1)"
mkdir -p "$out"
cp "$build"/AMS-image.bin "$build"/AMS-first-install.bin "$build"/DER26-AMS.elf "$build"/BUILD_PROVENANCE.txt "$out"/
echo "Ready in $out"; echo "Flash: python Tools/can_dfu/derflash.py $out/AMS-image.bin"
