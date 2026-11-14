# MPS Parkinsons — firmware for technicians

Handheld tremor-cancelling handle with swappable heads (spoon, fork, cup, comb …), 3 gimbal motors and per-user tremor calibration.
**Student prototype — not a certified medical device.** Read `REPORT.md` for what the product does, what was fixed and what is still unproven.

## What is in this zip

```
MPS_Parkinsons/            ← open THIS folder in Arduino IDE (File → Open → MPS_Parkinsons.ino)
  MPS_Parkinsons.ino       almost empty, on purpose
  MPS_Firmware.cpp         setup() and loop(): hardware glue (motors, IMU, LED, buttons, serial)
  Controller.*             state machine (boot → head → pose → calibrate → stabilise, faults)
  Stabilizer.*, Biquad.*   tremor filter + motor set-points
  TremorCalibrator.*       measures the patient's tremor frequency
  HeadId.*                 head resistor → head type
  GimbalKinematics.h, Math3D.h, OrientationFilter.*, Button.h, Storage.h
  Bmi160Spi.*, NvsStorage.h, Pins.h    ESP32-only drivers and the PIN MAP
README.md                  this file
REPORT.md                  product report, bugs fixed, known limits, hardware checks
```

Do **not** move the files into sub-folders and do not rename the folder: Arduino IDE needs `MPS_Parkinsons/MPS_Parkinsons.ino` with all `.h/.cpp` next to it.

---

## 1. This is NOT an Arduino Uno project

The board is the **ESP32-S3 DevKitC-1 WROOM-1 N16R8**. The firmware cannot run on an Arduino Uno, and no change to the code can make it fit:

| Needed | Arduino Uno | ESP32-S3 |
|---|---|---|
| RAM for filters + calibration | 2 KB | 512 KB (+8 MB PSRAM) |
| PWM outputs for 3 brushless motors | 6 | 9 used of 12 (MCPWM) |
| Float maths at 1 kHz + 3 FOC loops | 16 MHz, no FPU | 240 MHz, FPU |
| Logic level of IMU / encoders | 5 V | 3.3 V (matches) |

Uploading to a Uno will fail at compile time. Use the ESP32-S3.

---

## 2. Arduino IDE setup (once per computer)

1. Install **Arduino IDE 2.x** (arduino.cc).
2. *File → Preferences → Additional boards manager URLs*, add:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
3. *Tools → Board → Boards Manager*: search **esp32**, install **"esp32 by Espressif Systems" version 3.x**
   (tested with 3.3.12). Version 2.x does **not** work: current Simple FOC refuses it.
4. *Tools → Manage Libraries*:
   - **Simple FOC** (by Simplefoc) **≥ 2.3.5** (tested with 2.4.0)
   - **SimpleFOCDrivers** (by Simplefoc) **≥ 1.0.9** (tested with 1.0.9)
   `SPI` and `Preferences` come with the ESP32 core; nothing else is needed.

## 3. Board settings (Tools menu) — all of them matter

| Setting | Value |
|---|---|
| Board | **ESP32S3 Dev Module** |
| USB CDC On Boot | **Enabled** (the serial monitor and the `z/p/r/a` commands use the USB port) |
| USB Mode | **Hardware CDC and JTAG** |
| CPU Frequency | 240MHz (WiFi) |
| Flash Mode | QIO 80MHz |
| Flash Size | **16MB (128Mb)** |
| Partition Scheme | **16M Flash (3MB APP/9.9MB FATFS)** |
| PSRAM | **OPI PSRAM** (N16R8 has octal PSRAM; it also occupies GPIO 33–37) |
| Arduino Runs On / Events Run On | Core 1 / Core 1 |
| Upload Mode | UART0 / Hardware CDC |
| Upload Speed | 921600 |
| Core Debug Level | None |

**Upload:** plug the USB-C port marked **USB** (not "COM/UART"), choose its port, press Upload.
If upload does not start: hold **BOOT**, tap **RST**, release BOOT, upload again, then tap RST.

**Serial Monitor:** **921600 baud**, line ending "No line ending". You will see `# …` status lines and then
100 lines/s of CSV telemetry (`t_ms,state,gx,gy,gz,q1,q2,q3,qc1,qc2,qc3,vbat,head`).

---

## 4. Wiring (pin map = `Pins.h`; change both together)

### Power

```
3× Samsung 25R 18650 in series (3S, 9.0–12.6 V)
   └─ 3S 10 A BMS ── 3S USB-C boost charger (charges through the BMS)
        P+ / P-
        ├─ SS12D10 slide switch (LOW CURRENT, ~0.5 A) ── Mini360 buck IN
        │        Mini360 OUT set to 5.0 V BEFORE connecting ── DevKit 5V pin
        │        DevKit 3V3 pin ── BMI160 VIN, 3× MT6835 VDD, 10 kΩ head-ID pull-up
        ├─ VM of the 3 SimpleFOCMini drivers (always powered; the ESP32 holds EN low = off)
        │        100–220 µF low-ESR cap right at EACH driver VM/GND, polarity checked
        └─ 100 kΩ ──┬── 22 kΩ ── GND   battery sense (2.27 V at 12.6 V)
                    └── GPIO 2
All grounds common.
```

The slide switch only feeds the logic. Never put the motor current through it.

### Signals

| Signal | ESP32-S3 GPIO | Notes |
|---|---|---|
| SPI SCK / MOSI / MISO | 12 / 11 / 13 | shared by IMU + 3 encoders |
| BMI160 CS | 10 | GY-BMI160: SCL→SCK, SDA→MOSI, SAO→MISO, VIN→3V3 |
| Encoder 1 CS (joint 1, roll) | 14 | MT6835 |
| Encoder 2 CS (joint 2, pitch, middle joint) | 21 | MT6835 |
| Encoder 3 CS (joint 3, head bend) | 47 | MT6835 |
| Driver 1 IN1 / IN2 / IN3 / EN | 4 / 5 / 6 / 7 | SimpleFOCMini |
| Driver 2 IN1 / IN2 / IN3 / EN | 15 / 16 / 17 / 18 | |
| Driver 3 IN1 / IN2 / IN3 / EN | 39 / 40 / 41 / 42 | JTAG pins, fine with USB-JTAG |
| Head ID | 1 | 10 kΩ from 3V3 to GPIO 1; head resistor from GPIO 1 to GND |
| Battery sense | 2 | divider above |
| Button A (start / pose) | 8 | button to GND, internal pull-up |
| Button B (calibrate / battery) | 9 | button to GND, internal pull-up |
| Status LED | 48 | DevKit's own RGB LED. **DevKitC-1 v1.1 boards use GPIO 38** → change `RGB_LED` in `Pins.h` |

**Never use** GPIO 0, 3, 45, 46 (strapping), 19/20 (USB), 26–37 (flash + octal PSRAM), 43/44 (UART0).

### Head connector (2.54 mm header, 3 pins)

```
pin 1 GND   pin 2 ID   pin 3 GND        head resistor between ID and GND
```
GND-ID-GND is symmetric, so the head works either way round. Seal the resistor (epoxy) — water on the
contacts reads as "short" and the motors switch off (safe failure). Food-contact heads in **PETG, not PLA**.

## 5. Head resistors (E24, 5 %)

| Head | Resistor | ADC volts | Default pose |
|---|---|---|---|
| spoon | 1.0 kΩ | 0.30 V | straight |
| fork | 2.2 kΩ | 0.60 V | straight |
| soup spoon (kept level) | 3.9 kΩ | 0.93 V | straight |
| comb | 6.8 kΩ | 1.34 V | straight |
| toothbrush | 10 kΩ | 1.65 V | straight |
| cup (kept level) | 15 kΩ | 1.98 V | 90° on joint 3 |
| pen | 22 kΩ | 2.27 V | straight |
| makeup | 33 kΩ | 2.53 V | straight |
| test rig | 47 kΩ | 2.72 V | straight |
| any other value 300 Ω … 84 kΩ | — | — | "generic" head, mass = 5 g per kΩ |
| no head (open) | — | ≥ 2.95 V | motors off |
| short (< 300 Ω) | — | — | FAULT, motors off |

Heads must be **balanced** (centre of mass within 2–3 cm of the joint axis) and light: cup + drink ≤ ~100 g.
The 2805 gimbal motors give only ~0.034 N·m.

---

## 6. First power-on (follow in this order)

**Before any power:** Mini360 set to 5.0 V with a multimeter (ESP32 disconnected) · every driver cap fitted with
correct polarity · no short between P+ and P- · all three motors, encoders and the IMU wired (the firmware
refuses to run the motors if any of them is missing).

1. **Flash over USB only (battery disconnected).** In the Serial Monitor you must see `# MPS Parkinsons boot`
   and **no** `BMI160 not found`. You **will** see `HW FAULT: motor supply …` and the LED double-flashes red:
   correct, because the motors have no power on USB alone.
2. **Connect the battery, no head attached, joints free to move.** Press RST. On the very first boot each motor
   twitches for a few seconds (FOC alignment); the result is stored in flash. Check the log for
   `HW FAULT: motor N …` or `encoder N not answering` — if present, fix that motor/encoder first (see §8).
   LED blinking **blue** = no head, motors off.
3. **Store the joint zero:** with no head attached (motors off), bend all three joints by hand to "straight"
   (head in line with the handle) and send **`z`**. Reply: `# joint zero saved`. `z` is refused while the
   motors hold — that is deliberate.
4. **IMU orientation:** watch `gx,gy,gz` in the telemetry. Rolling the handle about its long axis must change
   `gx`; tilting the tip up/down `gy`; turning left/right `gz`. If not, edit `kImuAxis` / `kImuSign` in `Pins.h`
   and re-upload. (Handle x = towards the head, z = up.)
5. **Attach the test-rig or spoon head.** LED turns green, the head moves to its pose.
6. **Tune the motors** (needs a person who knows SimpleFOC): raise `P_angle.P` and `PID_velocity` in
   `setupMotor()` (`MPS_Firmware.cpp`) until a joint follows a 5 Hz ±3° movement (compare `q` with `qc` in the
   telemetry) without buzzing. Target loop bandwidth ≥ 25 Hz.
7. **Measure each motor's phase resistance** with a multimeter and enter it in `MotorSpec::phase_res_ohm`
   (`HeadId.h`, default 10 Ω).
8. Only then: user test (§7).

## 7. How the user operates it

| Action | Result |
|---|---|
| Switch on, device lying still | 2 s gyro calibration (white LED) |
| Attach head | head moves to its remembered pose, LED green |
| Hold **A** 1 s | POSE: motors limp (blinking cyan); bend head; tap **A** to save |
| Tap **A** (first time) | tremor calibration 25 s in the eating posture (blinking yellow), then stabilising |
| Tap **A** | start / stop stabilising (breathing green) |
| Hold **B** 1 s | re-calibrate (do it when medication changes) |
| Tap **B** | battery level on the LED (red → green) |

Every state change is also felt as a short buzz from the motors.

### LED codes

| LED | Meaning |
|---|---|
| white | booting / gyro calibration |
| blinking blue | no head, motors off |
| green | ready (IDLE) |
| blinking cyan | POSE, motors limp |
| blinking yellow | tremor calibration |
| breathing green | stabilising |
| red blink (3 s, 3 buzzes) | refused: pose too close to gimbal lock, or calibration found no clear tremor |
| steady red blink | head connector shorted / wet → motors off. Dry it; hold B to retry |
| orange | battery < 9.6 V → motors off. Charge |
| **red double flash** | **hardware fault**, motors off until power-cycle. Serial log says which part |

## 8. Serial commands (Serial Monitor, 921600 baud)

| Send | Does |
|---|---|
| `z` | save joint zero (joints straight). Only with motors off (no head, or POSE) |
| `p` | print the tremor profile (f0, bandwidth, amplitude) |
| `r` | forget tremor profile + all poses, reboot (joint zero and motor alignment are kept) |
| `a` | redo motor alignment at next boot; send `z` again afterwards |

## 9. Troubleshooting

| Serial message | Check |
|---|---|
| `BMI160 not found (chip id 0x..)` | IMU 3V3/GND, CS on GPIO 10, SCL→SCK, SDA→MOSI, SAO→MISO |
| `encoder N (CS GPIO x) not answering` | that MT6835's CS wire, 3V3, MISO |
| `WARNING encoder N: weak magnetic field` | magnet gap / centring on that joint |
| `motor N FOC init failed` | 3 phase wires, driver EN wire, driver VM power, magnet glued to the shaft; then send `a` and reboot |
| `motor N driver init failed` | PWM pins of that driver |
| `motor supply x V` | battery switched off / BMS tripped / divider on GPIO 2 |
| head not recognised | measure the head resistor and the 10 kΩ pull-up; the `head` column of the telemetry shows what the device sees |
| LED does nothing | DevKit v1.1: set `RGB_LED = 38` in `Pins.h` |
