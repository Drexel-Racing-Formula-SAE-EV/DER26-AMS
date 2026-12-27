#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
# Build every preset of each board in this repo and pack the files of a GitHub release.
#   ci/scripts/package_release.sh VERSION [output directory]
# The presets are in ci/ams/presets and ci/ecu/presets. .github/workflows/release.yml runs
# this for a version tag. Commit first: the images record the commit they were built from.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
version="${1:?give a version, for example v1.0.0}"; out="$(realpath -m "${2:-release/$version}")"
[[ "$version" =~ ^[A-Za-z0-9._-]+$ ]] || { echo "Use only letters, digits, dot, dash and underscore in the version" >&2; exit 2; }
[[ ! -e "$out" ]] || { echo "$out exists already" >&2; exit 2; }
mkdir -p "$out/files"

{
  echo "Built from commit \`$(git rev-parse HEAD)\` with \`$(arm-none-eabi-gcc --version | head -n 1)\`."
  echo
  echo "Passing CI is all this release stands for. It does not say the firmware ran on a bench or the car."
  echo
  echo "| Download | What it is |"
  echo "| --- | --- |"
} > "$out/notes.md"

for board in AMS ECU; do
  [[ -d "$board" ]] || continue
  name="DER26-$board"
  for file in "ci/${board,,}/presets"/*.env; do
    preset="$(basename "$file" .env)"; folder="$out/files/$name/$preset"
    bash "ci/${board,,}/build_release.sh" "$preset" "$folder"
    cp Tools/flash/derflash.py "$folder/"
    (cd "$out/files/$name" && python3 -m zipfile -c "$out/$name-$version-$preset.zip" "$preset")
    # The first sentence of the comment at the top of the preset.
    about="$(awk '!/^#/ {exit} {sub(/^# */, ""); text = text $0 " "} END {sub(/\. .*/, ".", text); print text}' "$file")"
    echo "| \`$name-$version-$preset.zip\` | $about |" >> "$out/notes.md"
  done
done
cp can/ams_ecu.dbc "$out/"
(cd "$out/files" && sha256sum -- */*/*) > "$out/SHA256SUMS.txt"
(cd "$out" && sha256sum ams_ecu.dbc) >> "$out/SHA256SUMS.txt"

cat >> "$out/notes.md" <<EOF

- To flash: HV off, serial terminal closed, USB cable in the ECU. Unzip, then in that folder run \`python derflash.py <name>-image.bin --port COM3\` (needs \`pip install pyserial\`).
- \`ams_ecu.dbc\` is the CAN message list of this version. Its SHA-256 starts with \`$(sha256sum can/ams_ecu.dbc | cut -c1-12)\`. Flash an AMS and an ECU release that show the same one.
- \`SHA256SUMS.txt\` has the checksum of every file inside the zips.
EOF
echo "Release files are in $out"
