# MPS Parkinsons — Multipurpose Stabilizer

Tremor-cancelling handle with swappable heads, 3 gimbal motors and per-user calibration (ESP32-S3).
Full product notes, the corrected design and the rules for working in this repo are in **[CLAUDE.md](CLAUDE.md)**.

## Setup (macOS)
```bash
python3 -m venv .venv
.venv/bin/pip install platformio numpy scipy matplotlib pyserial
brew install cmake
```
For the CAD and PCB tools (needs ~8 GB free): `brew install --cask kicad freecad prusaslicer`.

## Everyday commands
```bash
source .venv/bin/activate
pio test -e native            # unit tests, no hardware needed
python sim/run_sim.py         # tremor simulation → sim/out/*.png
pio run -e esp32s3 -t upload  # build + flash the device
python tools/serial_plot.py   # live view of the device
bash tools/make_arduino_package.sh  # technician zip (Arduino IDE) → dist/
```

Wiring: [hardware/WIRING.md](hardware/WIRING.md)
