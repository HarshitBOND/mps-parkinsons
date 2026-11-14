# MPS Parkinsons — Multipurpose Stabilizer

Handheld active tremor-cancelling handle for people with Parkinson's disease. Similar to Liftware, but:
- **Multipurpose:** detachable heads (spoon, fork, soup spoon, cup, comb, toothbrush, pen, makeup…). Each head carries an ID resistor, so the handle knows what is attached.
- **3 motor axes** instead of 2.
- **Posable:** the user bends the head to any angle (spoon straight, cup at 90°, comb wherever is comfortable), presses start, and the device stabilises around that pose.
- **Per-user calibration:** it measures *this* patient's tremor frequency and cancels only that band. Slow voluntary motion (bringing the spoon to the mouth) passes through.

This is a student product-design prototype, **not a certified medical device**.

---

## 1. Bill of materials (final: nothing new can be bought)

| # | Part | Qty | Notes |
|---|---|---|---|
| 1 | ESP32-S3 DevKit WROOM-1 **N16R8** | 1 | Octal PSRAM uses GPIO 33–37: never use those pins |
| 2 | **GY-BMI160** 6-axis IMU (SPI) | 1 | The sheet's name column says "BMI270". That is a label error: the part is a **BMI160** and the code uses BMI160 |
| 3 | MT6835 21-bit magnetic encoder (SPI) | 3 | One per joint, absolute single-turn |
| 4 | 2805 140 KV gimbal BLDC | 3 | 12N14P → 7 pole pairs. Low torque (see §5.4) |
| 5 | SimpleFOCMini (MS8313, 8–30 V, 2.5 A) | 3 | 3-PWM + EN |
| 6 | Samsung INR18650-25R | 3 | 3S pack, 9.0–12.6 V |
| 7 | 3S 10 A BMS | 1 | |
| 8 | 3S Type-C boost charger | 1 | |
| 9 | Mini360 buck → 5 V | 1 | Set to 5.0 V **before** connecting it |
| 11–22 | Screws, 24 AWG silicone wire, 100–220 µF caps, 2 tactile buttons, SS12D10 slide switch, nickel strip, 2.54 mm headers, 18650 rings and sleeve, heat-shrink, 3D-printed body, 5×7 cm perfboard | | Row 10 is just a numbering gap |

Gaps in the BOM and how existing parts cover them:
- Head connector → 2.54 mm headers.
- Status display → the DevKit's onboard RGB LED, plus haptic "buzz" from the motors.
- ID pull-up and battery-sense divider → plain resistors.
- Fuse → the BMS 10 A cut-off plus the software voltage limits.

Full wiring: [hardware/WIRING.md](hardware/WIRING.md). Pin map: [lib/mps_hal/src/Pins.h](lib/mps_hal/src/Pins.h).

---

## 2. How it works

```
BMI160 (in handle, 1 kHz) ─► gyro bias removed ─► high-pass 1.5 Hz ─► band-pass at user's f0 ─► leaky integrate
                                                                                         = tremor rotation d
posed home angles q_home ─► FK ─► target = Exp(−gain·d) · FK(q_home) [· level-hold]  ─► IK ─► clamp ±limit
                                                                                         = joint setpoints
SimpleFOC angle loop (×3) ◄─ MT6835 encoders                ◄────────────────────────────┘
```

- **Why a band-pass and not "low-pass + high-pass":** a 2nd-order band-pass has gain 1 and phase 0 at its centre frequency, so at the patient's own tremor frequency the counter-motion is neither late nor too small. A plain high-pass or low-pass shifts the phase at 4–6 Hz, and the correction then arrives late and cancels less.
- **Phase of the whole chain is not 0°.** Only the band-pass alone has phase 0 at f0. The 1.5 Hz high-pass in front of it leads by ≈ +25° at 5 Hz, which roughly cancels the ≈ 20° lag of the 25 Hz motor loop (checked by `test_hp_lead_offsets_motor_lag`). If you change `hp_hz` or the motor tuning, re-check the net phase and `sim/run_sim.py`.
- **Why IK:** joints 2 and 3 move with joint 1. A handle wobble at the 90° cup pose needs a different motor mix than at the straight spoon pose. A fixed "IMU axis i → motor i" mapping would be wrong. [GimbalKinematics.h](lib/mps_core/src/GimbalKinematics.h): `R = Rx(q1)·Ry(q2)·Rz(q3)`.
- **Gimbal lock rule:** joint 2 (the middle one) must stay away from ±90°. Put big bends, like the cup's 90°, on **joint 3**. POSE refuses a pose that is too close to lock (LED error and 3 buzzes).
- **ESP-DSP:** we deliberately use our own portable `Biquad`, so the identical code runs in the simulator. ESP-DSP is only worth it later for an on-device FFT.

### Simulation result (software-in-the-loop, see §7)
Tremor at 5 Hz, 3°, with slowly drifting frequency and amplitude, plus reach-to-mouth motion. Motor modelled as a 25 Hz position loop with 1 ms delay.

| Scenario | Tip tremor, rigid tool | Stabilised | Voluntary motion kept |
|---|---|---|---|
| Spoon, straight | 2.53 mm rms | 0.43 mm (**−83 %**) | 0 dB (fully) |
| Cup, 90° + level-hold | 3.94 mm | 0.75 mm (**−81 %**) | −3 dB (tilt held level on purpose) |
| Spoon, odd user pose | 2.35 mm | 0.40 mm (**−83 %**) | 0 dB |
| Spoon, 7 Hz / 2° patient | 1.69 mm | 0.39 mm (−77 %) | |

The real motors will be worse than the model. Re-measure on hardware with `tools/serial_plot.py`.

---

## 3. User flow (buttons A and B, LED colour, buzz on every state change)

1. **Power on** with the device lying still (2 s gyro calibration, white LED). It still works in a shaking hand, because tremor averages out, but lying still is better.
2. **Attach a head.** The head ID is read and the head drives to its remembered (or default) pose. Green LED = IDLE. Blinking blue = no head, motors off.
3. **Pose (optional):** hold **A** for 1 s, and the motors go limp (blinking cyan). Bend the head to the angle you like, then tap **A**. The pose is saved for this head type, so next time that head is attached it returns to this angle by itself.
4. **First use (tremor calibration):** tap **A**. Hold the device in the **real eating posture** (arm raised, as if bringing food to the mouth) for **25 s** (blinking yellow). The device listens with the motors locked, finds the tremor frequency, bandwidth and amplitude, and saves them.
   - Fails if there is no clear tremor peak, or if the user moved around too much. The LED turns red with 3 buzzes; just try again.
5. **Stabilising** (breathing green). Tap **A** to stop, hold **A** to re-pose, hold **B** to recalibrate.
   - Recalibrate when medication changes: tremor amplitude and frequency differ between levodopa ON and OFF.
6. Tap **B** to show the battery level (red→green). Below 9.6 V for 2 s the motors stop (orange LED).

---

## 4. Head identification

**Circuit:** 3V3 → 10 kΩ → ADC (GPIO 1) → head resistor → GND. `R = 10k·V/(3.3−V)`.

| Head | R | Head | R |
|---|---|---|---|
| spoon | 1.0 k | cup (90°, level) | 15 k |
| fork | 2.2 k | pen | 22 k |
| soup spoon (level) | 3.9 k | makeup | 33 k |
| comb | 6.8 k | test rig | 47 k |
| toothbrush | 10 k | open | no head → motors off |

- Known heads match within ±12 %, which covers 5 % resistors and ADC error.
- **Any other resistor still works:** it becomes a *generic* head with **mass = 5 g per kΩ**. That keeps the original "linear mapping" idea, so a random head never breaks anything; heavy generic heads just get a lower gain.
- Short (< 300 Ω, e.g. a wet connector) → FAULT, motors off. Open socket = ≥ 2.95 V at the ADC.
- Head parameters (mass, centre-of-mass offset, voltage limit, gain, joint limit, level-hold, default pose): `kTable` in [HeadId.cpp](lib/mps_core/src/HeadId.cpp). Use `/head-add` to add one.

---

## 5. Corrections to the original plan (read this first)

1. **IMU name mismatch.** BMI270 ≠ BMI160: different chips and drivers. We have the GY-BMI160, so everything uses the BMI160.
2. **0.2 Ω … 30 Ω head resistors cannot work.** Connector contact resistance is 10–100 mΩ and drifts with wear, water and food, which is as big as the signal itself. The ESP32 ADC cannot measure milliohms either. → Use 1 k–47 kΩ, as in §4.
3. **Mass alone is the wrong number.** The motor feels torque = mass × g × *distance of the centre of mass from the axis*, plus inertia × angular acceleration. The table stores mass **and** CoM offset, and checks them against the motor (`overweight` flag).
4. **A 300 g cup is beyond these motors.** Kt = 60/(2π·140) ≈ 0.068 N·m/A. With SVPWM on 3S, the motor gets ≈ 5 V; over ~10 Ω phase resistance that is ≈ 0.5 A, so ≈ **0.034 N·m**. 300 g at 6 cm needs 0.18 N·m just to hold it. Like camera gimbals, **heads must be balanced**: the CoM within ~2–3 cm of the joint axis (shape or counterweight in the print), and the cup + drink ≤ ~100 g. A small cup or a sippy cup is realistic; a full mug is not (future revision: geared motors).
5. **Filter design.** "Low-pass + high-pass" becomes high-pass (removes voluntary motion and bias) + band-pass centred on the calibrated f0 (see §2). Q = f0/bandwidth, clamped to 0.6–1.2, so a ±1 Hz drift is still covered. Stretch goal: an adaptive filter (WFLC/BMFLC) that tracks drift live.
6. **What "hold still" calibration measures.** Parkinson's tremor is mostly *rest* tremor (4–6 Hz) and *re-emergent postural* tremor. Arm on the table ≠ eating, so calibrate in the eating posture. Gyro bias is a separate 2 s step at power-on.
7. **Rotation cannot cancel pure translation.** The 3 rotary joints cancel tip motion caused by wrist and forearm *rotation* (most of the tremor). Side-to-side *translation* of the whole hand is only partly compensated. Joints: 1 = roll along the handle, 2 = pitch, 3 = head yaw/bend. The third axis earns its weight because it allows any pose (cup at 90°) and adds the yaw correction a 2-axis Liftware lacks.
8. **Weight.** 3× 18650 (~140 g) + 3 motors (~3 × 40 g) + electronics + print ≈ 350 g, which is heavy for a hand with rigidity and bradykinesia. Keep the battery low in the handle (balance point near the grip). A future revision should use 2S or smaller cells.
9. **Power switch.** The SS12D10 is a low-current switch (~0.5 A DC). It only switches the 5 V logic buck; the drivers sit on the BMS output and are held off by EN.
10. **Hygiene and safety.** Heads must be washable: seal the ID resistor, and print food-contact parts in **PETG, not PLA** (PLA is porous and deforms in hot water). Motors go off when the head is removed, the battery is low, or the connector is shorted. Joint travel is limited to pose ±20–30°, and the voltage limit is set per head.
11. **Level-hold range.** Cup level-hold is limited by the joint limit (±20°). Big reach tilts hit the stop, which the sim shows. That is acceptable for drinking; widen it only if the mechanics allow.

---

## 6. Code layout

```
lib/mps_core/src/   PORTABLE C++17. No Arduino headers. Runs on the ESP32 AND the Mac.
  Math3D.h            Vec3, Mat3, exp map
  Biquad.*            RBJ biquads + leaky integrator
  OrientationFilter.* Mahony (gravity direction for level-hold)
  TremorCalibrator.*  streaming Goertzel bank 2.5–12 Hz (0.04 Hz bins) → f0, bw, amplitude (band energy)
  HeadId.*            resistor → head params, torque check, debounce (per ADC sample)
  GimbalKinematics.h  FK / IK / gimbal-lock / clamp
  Stabilizer.*        HP → BP → integrate → IK
  Controller.*        state machine: BOOT→CAL_SENSORS→NO_HEAD→MOVE_TO_POSE→IDLE⇄POSE→CAL_TREMOR→STABILIZE (+LOW_BATTERY, FAULT, HW_FAULT)
  Storage.h, Button.h
lib/mps_hal/src/    ESP32 only: Pins.h, Bmi160Spi.*, NvsStorage.h
src/main.cpp        firmware glue: SimpleFOC ×3, 1 kHz Controller tick, LED, haptic buzz, 100 Hz CSV telemetry
test/               Unity tests (native): test_signal, test_head_kinematics, test_controller
sim/                plant.py (synthetic patient), sim_main.cpp (runs Controller), run_sim.py (metrics + plots)
tools/serial_plot.py live plot from the real device
tools/make_arduino_package.sh  flattens lib/ + src/ into an Arduino IDE sketch; package/ holds its .ino, README, REPORT
hardware/WIRING.md   power path, pin table, head connector, resistor table
```

### Rules
- **Logic lives in `mps_core`**, never in `main.cpp`, so that everything is testable in the simulator. `mps_core` must not include Arduino or ESP-IDF headers.
- SI units everywhere: rad, rad/s, m, s, Hz, V. Convert degrees only at the edges (`kDeg`).
- No heap allocation or blocking calls in the 1 kHz path.
- After any change to filters, the controller or the head table: run `pio test -e native` **and** `sim/run_sim.py`. Attenuation must stay better than −10 dB.
- Keep [hardware/WIRING.md](hardware/WIRING.md) and `Pins.h` in sync.
- After any firmware change, re-run `tools/make_arduino_package.sh` and update `package/REPORT.md` / `package/README.md` if behaviour, pins or numbers changed.

---

## 7. Commands

```bash
source .venv/bin/activate                 # PlatformIO + numpy/scipy/matplotlib/pyserial live here
pio test -e native                        # 46 unit tests on the Mac
python sim/run_sim.py                     # SIL simulation, plots in sim/out/*.png
python sim/run_sim.py --scenario cup --f0 6.5 --amp 4
pio run -e esp32s3                        # build firmware
pio run -e esp32s3 -t upload              # flash over USB
python tools/serial_plot.py               # live telemetry (921600 baud)
bash tools/make_arduino_package.sh        # technician zip → dist/MPS_Parkinsons_Firmware.zip (Arduino IDE sketch + package/README.md + package/REPORT.md)
```

Haptic buzz: the motors make it, so the HAL powers them briefly for it even in NO_HEAD and POSE (`Outputs::haptic_ok`). It is dropped in BOOT, FAULT, LOW_BATTERY and HW_FAULT, where the motors must stay off. Head ID is debounced over 8 *ADC samples* (80 ms at the 100 Hz ADC rate; `Inputs::head_fresh`), not over 1 kHz ticks.

Serial commands to the device: `z` = save joint zero (head straight; refused while the motors hold, so use it with no head attached or in POSE), `p` = print profile, `r` = wipe the profile and poses (joint zero and FOC alignment are kept), `a` = redo the FOC alignment next boot.

**HW_FAULT** (red double flash, motors off until power-cycle): IMU not found or silent for 0.5 s, an encoder not answering, a motor whose FOC init failed, or motor supply < 8.5 V at boot (USB power only). The serial log says which part.

**Robustness rules (from the final review):** everything read from NVS is validated (`validProfile/validPose/validJointZero` in Storage.h) before use; Controller sanitises NaN/inf inputs and clamps dt; Stabilizer never outputs NaN; IK picks the closer of its two solutions; POSE refuses a pose whose middle joint is within 15° + the head's joint limit of 90°; the head socket counts as open from 2.95 V (ADC saturates ~3.1 V); the 1 kHz tick runs on a fixed grid.

### First hardware bring-up
1. Check the BMI160 alone: the boot log must not say "BMI160 not found".
2. Check one motor + encoder: the first boot runs the SimpleFOC alignment (small twitch). The result is stored in NVS.
3. Straighten the head and send `z`.
4. Tune: raise `P_angle.P` and `PID_velocity` in `setupMotor()` until the joint follows a 5 Hz ±3° command (watch qc vs q in serial_plot) without buzzing. Target loop bandwidth ≥ 25 Hz (the sim assumes this).
5. Fix `kImuAxis`/`kImuSign` in Pins.h to match how the IMU board is mounted (handle x = towards the head, z = up).
6. Measure the motor phase resistance → `MotorSpec::phase_res_ohm`.

---

## 8. Tooling and where things are tested
- **Mac:** `.venv` (PlatformIO Core, numpy, scipy, matplotlib, pyserial), cmake, PrusaSlicer. VS Code extensions installed: clangd, Serial Monitor, Wokwi. The Mac disk is nearly full, so heavy builds run in the cloud.
- **Cloud (GitHub Actions, private repo `mps-parkinsons`):** every push runs `.github/workflows/ci.yml`: 46 unit tests, the tremor simulation (plots saved as an artifact), and a **real ESP32-S3 firmware build** (firmware.bin saved as an artifact). Check with `gh run list` / `gh run view`.
- **Platform note:** the firmware uses the **pioarduino** platform (Arduino-ESP32 3.x) because current SimpleFOC refuses Arduino-ESP32 2.x. Do not switch back to the stock `espressif32` platform.
- Not installed: PlatformIO IDE extension (disk), KiCad, FreeCAD (`brew install --cask kicad freecad` needs ~8 GB). OpenSCAD's cask is disabled. Fusion 360 needs an Autodesk login.
- Wokwi cannot simulate BLDC + SimpleFOC + MT6835, so the motor/tremor simulator is the SIL in `sim/`. Wokwi is only useful for buttons, LED and head-ID logic and needs a free token.

## 9. Claude skills in this repo
`/test`, `/sim`, `/build-flash`, `/wiring-check`, `/head-add`, `/ux-review`, in `.claude/skills/`.
