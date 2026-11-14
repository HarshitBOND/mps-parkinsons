#!/usr/bin/env bash
# Builds dist/MPS_Parkinsons_Firmware.zip for the technicians: an Arduino IDE sketch folder
# (flat .h/.cpp + a near-empty .ino) plus README and REPORT. No tests, simulator or tooling.
#
#   bash tools/make_arduino_package.sh
#
# Re-run after every firmware change, so the zip never drifts from lib/ and src/.
set -euo pipefail
cd "$(dirname "$0")/.."

OUT=dist
STAGE=$OUT/stage
SKETCH=$STAGE/MPS_Parkinsons
rm -rf "$STAGE" "$OUT/MPS_Parkinsons_Firmware.zip"
mkdir -p "$SKETCH"

cp lib/mps_core/src/*.h lib/mps_core/src/*.cpp "$SKETCH/"
cp lib/mps_hal/src/*.h lib/mps_hal/src/*.cpp "$SKETCH/"
# setup()/loop() live in a .cpp, so Arduino's .ino preprocessing never touches the real code.
cp src/main.cpp "$SKETCH/MPS_Firmware.cpp"
cp package/MPS_Parkinsons.ino "$SKETCH/"
cp package/README.md package/REPORT.md "$STAGE/"

# Flat folder: every include must resolve inside the sketch folder or to a library.
for f in "$SKETCH"/*; do
  for inc in $( (grep -ho '#include "[^"]*"' "$f" || true) | sed 's/#include "\(.*\)"/\1/'); do
    [ -f "$SKETCH/$inc" ] || { echo "missing include $inc in $f" >&2; exit 1; }
  done
done

(cd "$STAGE" && zip -qr -X ../MPS_Parkinsons_Firmware.zip MPS_Parkinsons README.md REPORT.md)
rm -rf "$STAGE"
echo "built $OUT/MPS_Parkinsons_Firmware.zip"
unzip -l "$OUT/MPS_Parkinsons_Firmware.zip"
