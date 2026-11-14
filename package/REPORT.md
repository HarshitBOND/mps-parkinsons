# MPS Parkinsons — Multipurpose Stabilizer: product & firmware report

Status: **firmware complete and verified in software only (unit tests, simulation, compile).**
Nothing in this report has been measured on a real device yet. **Student prototype — not a certified medical device.**

---

## 1. What the product does

A handheld handle for people with Parkinson's disease that actively cancels hand tremor at the tool tip, similar to Liftware but:

- **Multipurpose:** detachable heads (spoon, fork, soup spoon, cup, comb, toothbrush, pen, makeup). Each head has an ID resistor, so the handle knows what is attached and uses that head's limits.
- **3 motor axes** (roll, pitch, head bend) instead of 2.
- **Posable:** the user bends the head to any angle (spoon straight, cup at 90°), presses a button, and the device stabilises around that pose. The pose is remembered per head type.
- **Per-user calibration:** the device listens for 25 s in the eating posture, finds *this* patient's tremor frequency (2.5–12 Hz), and cancels only that band. Slow voluntary motion (bringing the spoon to the mouth) passes through.

### How it works

```
BMI160 gyro (1 kHz) → bias removed → high-pass 1.5 Hz → band-pass at the patient's f0 → leaky integrator
      = estimated tremor rotation d
target head orientation = Exp(−gain·d) · FK(posed angles) [· keep level, for cup/soup spoon]
      → inverse kinematics → clamp to pose ± joint limit → 3 × SimpleFOC angle loops (MT6835 encoders)
```

The band-pass has gain 1 and phase 0 at the patient's own frequency, so the counter-motion is neither late nor too small. Inverse kinematics is needed because joints 2 and 3 move with joint 1: the same hand wobble needs a different motor mix at the cup's 90° pose than at the straight spoon pose.

### Simulated performance (software-in-the-loop, real firmware code, motor modelled as a 25 Hz loop)

| Scenario (5 Hz, 3° tremor with drift, plus reach-to-mouth motion) | Tip tremor, rigid tool | Stabilised | Reduction |
|---|---|---|---|
| Spoon, straight | 2.53 mm rms | 0.43 mm rms | −15.4 dB (83 %) |
| Cup, 90°, kept level | 3.94 mm rms | 0.75 mm rms | −14.4 dB (81 %) |
| Spoon, unusual user pose | 2.35 mm rms | 0.40 mm rms | −15.4 dB (83 %) |

Voluntary motion is kept fully (0 dB) for the spoon; the cup reduces tilt on purpose (−3 dB) to stay level.
**Real motors will perform worse than the model.** These numbers must be re-measured on hardware.

---

## 2. Bill of materials (final; nothing else can be bought)

| # | Part | Qty | Notes |
|---|---|---|---|
| 1 | ESP32-S3 DevKitC-1 WROOM-1 **N16R8** | 1 | octal PSRAM uses GPIO 33–37 |
| 2 | GY-BMI160 6-axis IMU (SPI) | 1 | the BOM sheet says "BMI270": label error, the part and the code are BMI160 |
| 3 | MT6835 21-bit magnetic encoder (SPI) | 3 | one per joint |
| 4 | 2805 140 KV gimbal BLDC (12N14P, 7 pole pairs) | 3 | low torque, ~0.034 N·m usable |
| 5 | SimpleFOCMini driver (MS8313, 8–30 V, 2.5 A) | 3 | 3-PWM + EN |
| 6 | Samsung INR18650-25R | 3 | 3S pack, 9.0–12.6 V |
| 7 | 3S 10 A BMS | 1 | also acts as the fuse |
| 8 | 3S USB-C boost charger | 1 | |
| 9 | Mini360 buck → 5 V | 1 | set to 5.0 V before connecting |
| 11–22 | screws, 24 AWG silicone wire, 100–220 µF caps, 2 tactile buttons, SS12D10 slide switch, nickel strip, 2.54 mm headers, 18650 rings + sleeve, heat-shrink, 3D-printed body (PETG for food parts), 5×7 cm perfboard | | |

Gaps covered with existing parts: head connector = 2.54 mm headers; status display = DevKit RGB LED + motor buzz; ID pull-up and battery divider = plain resistors; fuse = BMS cut-off + software voltage limits.

---

## 3. Bugs fixed in the final review

Each fix is covered by a unit test or a firmware compile check (46 unit tests, previously 31).

| # | Problem | Consequence before | Fix |
|---|---|---|---|
| 1 | FOC alignment saved to flash even when `initFOC()` failed | a garbage motor zero stored for every later boot → motor runs rough or not at all | saved only if `motor_status == motor_ready` and direction is known |
| 2 | "No head" threshold 3.10 V sat at the ESP32-S3 ADC saturation edge | an empty socket could read as a heavy unknown head and **power the motors** | threshold 2.95 V; the 47 kΩ test rig (2.72 V) still fits |
| 3 | USB serial write could block up to 100 ms (host connected, no monitor open) | motor loop stalled, joints jerk | non-blocking USB (`setTxTimeoutMs(0)`), lines skipped when the buffer is full |
| 4 | Inverse kinematics ignored the second solution (q1+π, π−q2, q3+π) | near gimbal lock joints 1 and 3 flipped 180° and slammed into their limits | picks the solution closest to the current angles; POSE refuses poses within **15° + head joint limit** of the lock |
| 5 | Battery reading ~0 V on USB power → motor driver divided by zero | NaN / inf PWM | supply value floored at 8 V (motors are off in that case anyway) |
| 6 | Data read from flash (profile, poses, joint zero) never checked; `wrapNear()` looped | NaN motor set-points; a huge stored value froze the CPU in an endless loop | all loads validated; `wrapNear` is O(1) (`std::remainder`); stabiliser never outputs NaN |
| 7 | Encoder chip-selects floated during IMU start-up | encoders could answer on the shared bus → IMU init fails randomly | all CS pins driven HIGH before any SPI traffic |
| 8 | Missing IMU / failed motor was only printed | device ran with a dead sensor | new **HW_FAULT** state: motors off, red double flash, until power-cycle |
| 9 | Serial `z` (save joint zero) worked while motors held position | joints jumped by the offset change | `z` only accepted with motors off |
| 10 | `neopixelWrite` deprecated in Arduino-ESP32 3.x | build warning, future break | `rgbLedWrite` (selected by core version) |

### Additional bugs found and fixed

| Problem | Consequence before | Fix |
|---|---|---|
| Serial `r` erased the whole flash namespace | it also erased the joint zero and motor alignment, not only profile + poses as documented | only profile and poses are erased |
| 1 kHz control tick re-armed from "now" | real rate ~5–10 % below 1 kHz → filter centre frequency shifted off the patient's f0 | fixed 1 ms grid, resync after a stall |
| A NaN/inf sensor sample entered the filters | one bad sample poisoned all filter states permanently | inputs sanitised; `dt` clamped to ≤ 10 ms |
| IMU dying while running was not detected | stabiliser fed zeros / garbage | dead-bus frames or no gravity for 0.5 s → HW_FAULT; short glitches are bridged |
| Missing encoder not detected at boot | with a stored alignment the motor would be driven blind | encoder presence check at boot → HW_FAULT |
| Motor driver init failure ignored | `initFOC()` ran on an uninitialised driver | checked; failed motors are never enabled |
| Stored FOC alignment not validated | corrupt value used as motor zero | must be finite with direction ±1, else re-align |
| Calibration result saved without checking | an out-of-range profile could be stored | validated before saving |
| Driver EN pins undefined until motor init | drivers could be briefly enabled at power-on | EN driven LOW first thing in `setup()` |
| Wiring doc called the GND-ID-GND connector "polarised" | wrong assembly assumption | corrected: it is symmetric, works either way round |

### Verification done (software only)

- **46 / 46 unit tests pass** (filters, calibrator, head ID, kinematics incl. a full ±100° sweep through gimbal lock, state machine, corrupted-flash cases, NaN inputs, hardware-fault paths).
- **Simulation:** −15.4 / −14.4 / −15.4 dB (requirement: better than −10 dB) — unchanged by the fixes.
- **Firmware compiles** for the ESP32-S3 (Arduino-ESP32 3.3.12, Simple FOC 2.4.0, SimpleFOCDrivers 1.0.9) with no warnings from the project code: 432 KB flash, 27 KB static RAM.
- The Arduino-IDE sketch folder in this zip was compiled separately from its own flat layout with the same core and libraries.

---

## 4. Known limits (be honest with users and testers)

1. **Not tested on hardware.** Motor gains are starting values; the 25 Hz loop bandwidth the simulation assumes is not yet proven.
2. **Torque.** ~0.034 N·m per motor. Heads must be balanced (centre of mass within 2–3 cm of the axis); cup + drink ≤ ~100 g. A full mug is impossible with these motors.
3. **Translation tremor.** The joints only rotate. Rotation of wrist/forearm (most of the tremor) is cancelled; side-to-side shifting of the whole hand only partly.
4. **Joint travel** is pose ± 20–30°. Big tilts while drinking hit the limit (level-hold stops there).
5. **Gimbal lock.** Big bends must go on joint 3 (head bend). The middle joint is kept ≥ 15° + travel away from 90°; such poses are refused.
6. **Weight ≈ 350 g** — heavy for a hand with rigidity. Keep the battery low in the handle.
7. **Calibration** assumes one dominant tremor frequency; the filter covers about ±1 Hz drift. Re-calibrate when medication changes (levodopa ON/OFF differ).
8. **Generic heads** (unknown resistor) share one remembered pose.
9. Saving the profile/pose to flash pauses the control loop for a few ms (motors hold their last output).
10. **HW_FAULT** needs a power-cycle. An encoder that fails *after* boot is not detected (only at boot); a dead IMU is.
11. On **USB power alone** the device always shows HW_FAULT (no motor power) — expected on the bench.
12. LED is GPIO 48 (DevKitC-1 v1.0); v1.1 boards need GPIO 38.

## 5. Must be checked on the hardware before any user touches it

1. Mini360 output 5.0 V; driver caps polarity; no P+/P- short; switch only on the 5 V logic feed.
2. Boot log: no `BMI160 not found`, no `encoder … not answering`, no `motor … FOC init failed`.
3. FOC alignment succeeds on all 3 motors; joint zero stored with `z` (joints straight, no head).
4. IMU axis mapping (`kImuAxis/kImuSign` in `Pins.h`) matches the mounted board.
5. Motor tuning: each joint follows 5 Hz ±3° (`q` vs `qc` in telemetry) without buzzing or overheating.
6. Motor phase resistance measured → `MotorSpec::phase_res_ohm`.
7. Head ID: every head reads its expected voltage (README §5); empty socket reads ≥ 2.95 V → "none"; a wet/shorted connector → FAULT, motors off.
8. Battery sense: telemetry `vbat` within 0.2 V of a multimeter; below 9.6 V for 2 s → motors stop (orange).
9. Removing the head while stabilising → motors off immediately.
10. Joint limits: with a large shake the joints stop at pose ± limit and never hit the mechanical end stops; wires through the joints have slack.
11. Motor/driver temperature after 10 min stabilising with the heaviest head.
12. Tremor reduction measured on a shaker or with a volunteer (tip accelerometer or video), compared with the simulation table above.
13. Washability: heads in PETG, ID resistor sealed; connector dry before use.
