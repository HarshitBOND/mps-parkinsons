---
name: build-flash
description: Build the ESP32-S3 firmware, flash it over USB and open the telemetry monitor/plotter.
---
1. `.venv/bin/pio run -e esp32s3`. On compile errors in mps_core, run `/test` first: the core must also build natively.
2. `.venv/bin/pio device list` to find the port (usually /dev/cu.usbmodem*). If nothing shows, try another USB-C cable (many are charge-only) and the board's other USB port.
3. Flash: `.venv/bin/pio run -e esp32s3 -t upload`. If it hangs at "Connecting", hold BOOT, tap RESET, release BOOT.
4. Monitor: `.venv/bin/pio device monitor -e esp32s3`, or live plots with `.venv/bin/python tools/serial_plot.py`.
5. Check the boot log: no "BMI160 not found", state reaches IDLE when a head is attached, and the head name matches the resistor.
6. Before flashing a board whose motors are connected, warn the user that the first boot runs FOC alignment (the motors twitch).
