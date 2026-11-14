# MPS Parkinsons — wiring (built only from the final BOM)

Pin numbers come from [lib/mps_hal/src/Pins.h](../lib/mps_hal/src/Pins.h). If you change one, change both.

## Power path

```
3× Samsung 25R 18650 (3S, 9.0–12.6 V)  ── nickel strip, barley-paper rings, 73 mm PVC sleeve
        │  B-, B1, B2, B+ balance taps
   3S 10 A BMS ──────────────── 3S Type-C boost charger (charges the pack through the BMS P+/P-)
        │ P+ / P-
        ├── Slide switch (SS12D10, LOW CURRENT ~0.5 A DC)
        │      └── Mini360 buck IN  →  set to 5.0 V BEFORE connecting  →  DevKit 5V pin
        │                                                    DevKit 3V3 pin → IMU, 3× MT6835, ID pull-up
        └── VM of 3× SimpleFOCMini (always powered; ESP32 holds EN low = motors off)
              100–220 µF low-ESR cap right at each driver's VM/GND
        P+ ── 100 kΩ ──┬── 22 kΩ ── GND        (battery sense, max 2.27 V at 12.6 V)
                       └── GPIO 2
```

Why the switch only feeds the logic: the SS12D10 is not a power switch. With motors behind it, inrush and
stall current would burn the contacts. With the logic off, the drivers' EN pins are low and the drivers
draw only a few mA; the BMS under-voltage cut-off protects the cells if the device is left for weeks.

## Signals

| From | To ESP32-S3 | Notes |
|---|---|---|
| SPI SCK | GPIO 12 | shared by IMU + 3 encoders |
| SPI MOSI | GPIO 11 | |
| SPI MISO | GPIO 13 | |
| GY-BMI160 CS | GPIO 10 | GY board: SCL→SCK, SDA→MOSI, SAO→MISO, VIN→3V3 |
| MT6835 #1 CS (joint 1, roll) | GPIO 14 | |
| MT6835 #2 CS (joint 2, pitch) | GPIO 21 | |
| MT6835 #3 CS (joint 3, head yaw) | GPIO 47 | |
| Driver 1 IN1/IN2/IN3/EN | GPIO 4 / 5 / 6 / 7 | |
| Driver 2 IN1/IN2/IN3/EN | GPIO 15 / 16 / 17 / 18 | |
| Driver 3 IN1/IN2/IN3/EN | GPIO 39 / 40 / 41 / 42 | 39–42 are JTAG pins; fine because we use USB-JTAG |
| Head ID | GPIO 1 | 10 kΩ from 3V3 to GPIO 1; head resistor between the ID pin and GND |
| Battery sense | GPIO 2 | divider above |
| Button A (start / pose) | GPIO 8 → button → GND | internal pull-up |
| Button B (calibrate / battery) | GPIO 9 → button → GND | internal pull-up |
| Status LED | GPIO 48 | the DevKit's own RGB LED (38 on v1.1 boards) |

Do not use: GPIO 0, 3, 45, 46 (strapping), 19/20 (USB), 26–37 (flash + octal PSRAM), 43/44 (UART0).

## Head connector (2.54 mm headers from the BOM)

3-pin female header on the handle (joint 3 output), 3-pin male header on the head:

```
pin 1  GND
pin 2  ID   (head resistor between pin 2 and pin 1)
pin 3  GND  (second ground pin = more reliable contact; GND-ID-GND is symmetric, so the head works either way round)
```

The 2 wires to this connector pass through all 3 joints. Joint travel is limited (pose ± 30°), so use
slack loops of the 24 AWG silicone wire. No slip ring is needed.

Seal the resistor inside the head (epoxy or a printed pocket + glue). Water on the contacts makes the
reading drop towards "short", and the firmware then turns the motors off (safe failure).

## Head resistor values (E24, 5 %)

| Head | R_id | ADC volts | Default pose |
|---|---|---|---|
| spoon | 1.0 kΩ | 0.30 V | straight |
| fork | 2.2 kΩ | 0.60 V | straight |
| soup spoon (level-hold) | 3.9 kΩ | 0.93 V | straight |
| comb | 6.8 kΩ | 1.34 V | straight |
| toothbrush | 10 kΩ | 1.65 V | straight |
| cup (level-hold) | 15 kΩ | 1.98 V | 90° on joint 3 |
| pen | 22 kΩ | 2.27 V | straight |
| makeup | 33 kΩ | 2.53 V | straight |
| test rig | 47 kΩ | 2.72 V | straight |
| any other value | — | — | "generic", mass = 5 g per kΩ |
| none (open) | ∞ | ≥ 2.95 V | motors off (the S3 ADC saturates near 3.1 V, so the threshold sits below it) |

## Assembly checks before first power-on
1. Mini360 output set to 5.0 V with a multimeter, without the ESP32 connected.
2. Every driver has its capacitor, with the polarity checked.
3. Measure each motor's phase resistance and enter it in `MotorSpec::phase_res_ohm` (HeadId.h).
4. First boot with **no head attached** (motors off, blinking blue). Bend the joints straight by hand, then send `z`
   on the serial monitor to store the joint zero. `z` is refused while the motors hold (it would make the joints jump).
