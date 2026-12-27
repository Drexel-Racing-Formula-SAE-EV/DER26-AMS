#!/usr/bin/env bash
# Build every preset in ci/stm32/presets and pack the files of a GitHub release.
#   ci/stm32/package_release.sh VERSION [output directory]
# IDENTICAL COPY in DER26-AMS and DER26-ECU. .github/workflows/release.yml runs it for a
# version tag. Commit first: the images record the commit they were built from.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
version="${1:?give a version, for example v1.0.0}"; out="$(realpath -m "${2:-release/$version}")"
[[ "$version" =~ ^[A-Za-z0-9._-]+$ ]] || { echo "Use only letters, digits, dot, dash and underscore in the version" >&2; exit 2; }
[[ ! -e "$out" ]] || { echo "$out exists already" >&2; exit 2; }
name=DER26-AMS; [[ ! -d ECU ]] || name=DER26-ECU
mkdir -p "$out/files"

{
  echo "Built from commit \`$(git rev-parse HEAD)\` with \`$(arm-none-eabi-gcc --version | head -n 1)\`."
  echo
  echo "Passing CI is all this release stands for. It does not say the firmware ran on a bench or the car."
  echo
  echo "| Download | What it is |"
  echo "| --- | --- |"
} > "$out/notes.md"

for file in ci/stm32/presets/*.env; do
  preset="$(basename "$file" .env)"
  bash ci/stm32/build_release.sh "$preset" "$out/files/$preset"
  cp Tools/flash/derflash.py "$out/files/$preset/"
  (cd "$out/files" && python3 -m zipfile -c "$out/$name-$version-$preset.zip" "$preset")
  # The first sentence of the comment at the top of the preset.
  about="$(awk '!/^#/ {exit} {sub(/^# */, ""); text = text $0 " "} END {sub(/\. .*/, ".", text); print text}' "$file")"
  echo "| \`$name-$version-$preset.zip\` | $about |" >> "$out/notes.md"
done
cp can/ams_ecu.dbc "$out/"
(cd "$out/files" && sha256sum -- */*) > "$out/SHA256SUMS.txt"
(cd "$out" && sha256sum ams_ecu.dbc) >> "$out/SHA256SUMS.txt"

cat >> "$out/notes.md" <<EOF

- To flash: HV off, serial terminal closed, USB cable in the ECU. Unzip, then in that folder run \`python derflash.py <name>-image.bin --port COM3\` (needs \`pip install pyserial\`).
- \`ams_ecu.dbc\` is the CAN message list of this version. Its SHA-256 starts with \`$(sha256sum can/ams_ecu.dbc | cut -c1-12)\`. Flash an AMS and an ECU release that show the same one.
- \`SHA256SUMS.txt\` has the checksum of every file inside the zips.
EOF
echo "Release files are in $out"
