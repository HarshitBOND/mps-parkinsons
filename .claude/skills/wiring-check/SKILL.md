---
name: wiring-check
description: Validate a pin assignment or wiring change for the ESP32-S3 N16R8 against the project rules, and keep Pins.h and hardware/WIRING.md in sync.
---
Check every pin in lib/mps_hal/src/Pins.h (and any proposed change) against these rules:
- Forbidden: GPIO 0, 3, 45, 46 (strapping); 19, 20 (USB); 26-32 (flash); 33-37 (octal PSRAM on N16R8); 43, 44 (UART0).
- Analog inputs only on ADC1 (GPIO 1-10).
- No pin used twice. SPI CS lines are unique. The 3 motors x (3 PWM + EN) = 12 pins.
- RGB LED is GPIO 48 (DevKitC-1 v1.0) or 38 (v1.1).
- Power: the drivers' VM comes from the BMS output (not through the SS12D10 switch); the logic 5 V comes from the Mini360 set to 5.0 V; sensors run on 3V3 only.
- Every SimpleFOCMini has a 100-220 uF cap at VM.
Then diff Pins.h against the table in hardware/WIRING.md and fix any mismatch in both. Report: OK / problems found, with the reason for each.
