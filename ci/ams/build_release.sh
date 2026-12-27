#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
# Build a flashable release with the settings saved in ci/ams/presets.
#   ci/ams/build_release.sh [preset] [output directory]
# Commit first: the image records the commit it was built from.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
preset="${1:-wheels-up-60s}"; out="$(realpath -m "${2:-release/$preset}")"
[[ "${AMS_DRIVE_TEST:-0}" == 0 ]] || { echo "AMS_DRIVE_TEST cannot make a release" >&2; exit 2; }
set -a; . "ci/ams/presets/$preset.env"; set +a
export SOURCE_DATE_EPOCH="${SOURCE_DATE_EPOCH:-$(git log -1 --format=%ct)}"
bash ci/ams/build_ams_headless_gcc.sh
build="$(ls -td AMS/build/Release.*/ | head -1)"
mkdir -p "$out"
cp "$build"/AMS-image.bin "$build"/AMS-first-install.bin "$build"/DER26-AMS.elf "$build"/BUILD_PROVENANCE.txt "$out"/
echo "Ready in $out"; echo "Flash: python Tools/flash/derflash.py $out/AMS-image.bin"
