// MPS Parkinsons firmware (ESP32-S3).
// All decision logic lives in lib/mps_core (Controller); this file only moves data between
// the hardware and the Controller, so what you simulate on the Mac is what runs here.
//
// Loop: every pass runs loopFOC() for the 3 motors (as fast as possible, ~3-6 kHz);
//       every 1 ms runs one Controller step (IMU read, buttons, head ID, setpoints).
// Serial commands (921600 baud): z = save joint zero (head straight; only while the motors are
//       OFF), p = print profile, r = forget profile + poses, a = force FOC re-alignment next boot.
#include <Arduino.h>
#include <SPI.h>
#include <SimpleFOC.h>
#include <SimpleFOCDrivers.h>
#include <encoders/mt6835/MagneticSensorMT6835.h>

#include "Bmi160Spi.h"
#include "Controller.h"
#include "NvsStorage.h"
#include "Pins.h"

using namespace mps;

static NvsStorage storage;
static Controller* controller = nullptr;
static Bmi160Spi imu(SPI, pins::CS_IMU);

static MagneticSensorMT6835 enc0(pins::CS_ENC[0]), enc1(pins::CS_ENC[1]), enc2(pins::CS_ENC[2]);
static MagneticSensorMT6835* enc[3] = {&enc0, &enc1, &enc2};
static BLDCDriver3PWM drv0(pins::M_IN[0][0], pins::M_IN[0][1], pins::M_IN[0][2], pins::M_EN[0]);
static BLDCDriver3PWM drv1(pins::M_IN[1][0], pins::M_IN[1][1], pins::M_IN[1][2], pins::M_EN[1]);
static BLDCDriver3PWM drv2(pins::M_IN[2][0], pins::M_IN[2][1], pins::M_IN[2][2], pins::M_EN[2]);
static BLDCDriver3PWM* drv[3] = {&drv0, &drv1, &drv2};
static BLDCMotor mot0(kPolePairs), mot1(kPolePairs), mot2(kPolePairs);
static BLDCMotor* mot[3] = {&mot0, &mot1, &mot2};

static Vec3 joint_offset;        // shaft angle at joint zero (rad), unwrapped near current position
static Vec3 target_shaft;
static MotorMode last_mode = MotorMode::Off;
static uint32_t next_tick_us = 0, tick = 0;
static float head_volts = 3.3f, vbat = 11.1f;
static int haptic_ms = 0;
static bool motor_ok[3] = {false, false, false};
static bool hw_ok = true;            // false: a part failed at boot -> Controller enters HW_FAULT
constexpr float kBuzzVolts = 2.0f;   // motor voltage limit used for the haptic buzz when no head sets one
// SimpleFOC divides by voltage_power_supply. On USB power alone the battery ADC reads ~0 V, so it
// never gets less than this (the motors are off then anyway: LOW_BATTERY or HW_FAULT).
constexpr float kSupplyFloorV = 8.0f, kSupplyCeilV = 13.0f;
constexpr float kMotorPowerMinV = 8.5f;  // below this at boot the drivers have no power: skip FOC
constexpr int kTelemetryMinFree = 160;   // bytes free in the USB TX buffer before a line is printed

static float supplyVolts(float v) {
  if (!(v > kSupplyFloorV)) return kSupplyFloorV;  // also catches NaN
  return v > kSupplyCeilV ? kSupplyCeilV : v;
}

static float readVolts(int pin, int n = 8) {
  uint32_t s = 0;
  for (int i = 0; i < n; ++i) s += analogReadMilliVolts(pin);
  return s / (1000.0f * n);
}

static void ledWrite(uint8_t r, uint8_t g, uint8_t b) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(pins::RGB_LED, r, g, b);  // neopixelWrite() is deprecated in Arduino-ESP32 3.x
#else
  neopixelWrite(pins::RGB_LED, r, g, b);
#endif
}

static void setLed(const Outputs& o, uint32_t ms) {
  uint8_t r = 0, g = 0, b = 0;
  bool blink = (ms / 300) % 2;
  float breathe = 0.5f + 0.5f * sinf(ms * 0.003f);
  switch (o.led) {
    case Led::Boot: r = g = b = 40; break;
    case Led::NoHead: b = blink ? 60 : 0; break;
    case Led::Idle: g = 60; break;
    case Led::Pose: g = b = blink ? 80 : 0; break;
    case Led::Calibrating: r = g = blink ? 80 : 20; break;
    case Led::Stabilizing: g = uint8_t(20 + 60 * breathe); break;
    case Led::Battery: r = uint8_t(80 * (1 - o.led_level)); g = uint8_t(80 * o.led_level); break;
    case Led::Error: r = blink ? 120 : 0; break;
    case Led::LowBattery: r = 80; g = 20; break;
    case Led::HardwareFault: {  // red DOUBLE flash once a second (shorted head = steady blink)
      uint32_t p = ms % 1000;
      r = (p < 120 || (p >= 240 && p < 360)) ? 150 : 0;
      break;
    }
    case Led::Off: break;
  }
  ledWrite(r, g, b);
}

// A missing MT6835 reads all-0 or all-1 bits; a real 21-bit encoder always shows LSB noise.
static bool encoderPresent(int i) {
  uint32_t first = enc[i]->readRawAngle21();
  bool constant = true;
  for (int k = 0; k < 20; ++k) {
    delayMicroseconds(200);
    if (enc[i]->readRawAngle21() != first) constant = false;
  }
  if (constant && (first == 0 || first == 0x1FFFFF)) return false;
  uint8_t st = enc[i]->getStatus();
  if (st & 0x02) Serial.printf("# WARNING encoder %d: weak magnetic field (check magnet gap)\n", i + 1);
  if (st & 0x04) Serial.printf("# WARNING encoder %d: under-voltage\n", i + 1);
  return true;
}

// Returns true when the motor is ready for closed-loop control.
static bool setupMotor(int i, bool power_ok) {
  enc[i]->init(&SPI);
  mot[i]->linkSensor(enc[i]);
  if (!encoderPresent(i)) {
    Serial.printf("# HW FAULT: encoder %d (CS GPIO %d) not answering\n", i + 1, pins::CS_ENC[i]);
    return false;
  }
  if (!power_ok) return false;  // reported once by the caller

  const float vs = supplyVolts(vbat);
  drv[i]->voltage_power_supply = vs;
  drv[i]->voltage_limit = vs;
  drv[i]->pwm_frequency = 25000;
  drv[i]->init();
  mot[i]->linkDriver(drv[i]);
  mot[i]->foc_modulation = FOCModulationType::SpaceVectorPWM;
  mot[i]->controller = MotionControlType::angle;
  mot[i]->torque_controller = TorqueControlType::voltage;
  // Starting gains for 2805 gimbal motors; TUNE on the real gimbal (see CLAUDE.md "Tuning").
  mot[i]->PID_velocity.P = 0.2f;
  mot[i]->PID_velocity.I = 10.0f;
  mot[i]->PID_velocity.D = 0;
  mot[i]->LPF_velocity.Tf = 0.005f;
  mot[i]->P_angle.P = 30.0f;
  mot[i]->velocity_limit = 30.0f;
  mot[i]->voltage_limit = 3.0f;     // overwritten per head by the Controller
  mot[i]->voltage_sensor_align = 2.0f;
  float ze; int dir;
  const bool have_align = storage.loadFocAlign(i, ze, dir);
  if (have_align) {
    mot[i]->zero_electric_angle = ze;
    mot[i]->sensor_direction = dir > 0 ? Direction::CW : Direction::CCW;
  }
  if (!drv[i]->initialized || !mot[i]->init()) {
    Serial.printf("# HW FAULT: motor %d driver init failed (PWM pins?)\n", i + 1);
    return false;
  }
  mot[i]->initFOC();  // aligns only if no stored values
  const bool ready = mot[i]->motor_status == FOCMotorStatus::motor_ready &&
                     mot[i]->sensor_direction != Direction::UNKNOWN;
  if (!ready) {
    Serial.printf("# HW FAULT: motor %d FOC init failed (status %d). Check phases, driver EN, encoder magnet.\n",
                  i + 1, int(mot[i]->motor_status));
    mot[i]->disable();
    return false;
  }
  // Write flash only after a SUCCESSFUL real alignment, not on every boot (NVS wear), and never
  // after a failed one (that would store a garbage zero angle for every later boot).
  if (!have_align)
    storage.saveFocAlign(i, mot[i]->zero_electric_angle, mot[i]->sensor_direction == Direction::CW ? 1 : -1);
  return true;
}

// Shaft angle of joint i. A motor that failed init has no known sensor direction, so read the
// encoder directly (telemetry only: such a motor is never enabled).
static float shaftAngle(int i) { return motor_ok[i] ? mot[i]->shaftAngle() : enc[i]->getAngle(); }

static Vec3 jointAngles() {
  Vec3 q;
  for (int i = 0; i < 3; ++i) q[i] = shaftAngle(i) - joint_offset[i];
  return q;
}

static void handleSerial() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'z') {
    // With the motors holding, a new zero would make every joint jump to the old target
    // measured in the new frame. Only allow it while the motors are off (NO_HEAD or POSE).
    if (last_mode != MotorMode::Off) {
      Serial.println("# 'z' refused: motors are on. Hold A for 1 s (POSE, motors limp) or remove the head first.");
      return;
    }
    if (!hw_ok) { Serial.println("# 'z' refused: hardware fault, fix it first"); return; }
    Vec3 z;
    for (int i = 0; i < 3; ++i) z[i] = shaftAngle(i);
    if (!validJointZero(z)) { Serial.println("# 'z' refused: encoder reading invalid"); return; }
    storage.saveJointZero(z);
    joint_offset = z;
    Serial.println("# joint zero saved");
  } else if (c == 'p') {
    const TremorProfile& p = controller->profile();
    Serial.printf("# profile valid=%d f0=%.2f bw=%.2f amp=%.2fdeg\n", p.valid, p.f0_hz, p.bw_hz, p.amp_rad / kDeg);
  } else if (c == 'r') {
    storage.clearUserData();
    Serial.println("# profile and poses cleared (joint zero + FOC alignment kept), rebooting");
    Serial.flush();
    delay(100);
    ESP.restart();
  } else if (c == 'a') {
    for (int i = 0; i < 3; ++i) storage.saveFocAlign(i, NOT_SET, 0);
    Serial.println("# FOC alignment will run at next boot. Re-send 'z' afterwards: the joint zero may move.");
  }
}

void setup() {
  // Every SPI chip-select HIGH before ANY SPI traffic: a floating encoder CS would let that
  // chip answer (and fight on MISO) while the IMU is being initialised.
  pinMode(pins::CS_IMU, OUTPUT);
  digitalWrite(pins::CS_IMU, HIGH);
  for (int i = 0; i < 3; ++i) { pinMode(pins::CS_ENC[i], OUTPUT); digitalWrite(pins::CS_ENC[i], HIGH); }
  // Driver enables LOW (drivers off) until SimpleFOC takes over.
  for (int i = 0; i < 3; ++i) { pinMode(pins::M_EN[i], OUTPUT); digitalWrite(pins::M_EN[i], LOW); }

  Serial.begin(921600);
#if ARDUINO_USB_CDC_ON_BOOT
  // With a USB host attached but no terminal reading, a CDC write would block up to 100 ms per
  // call and stall loopFOC(). Never block; telemetry below also checks the free buffer space.
  Serial.setTxTimeoutMs(0);
#endif
  delay(300);
  Serial.println("# MPS Parkinsons boot");
  storage.begin();
  ledWrite(40, 40, 40);

  pinMode(pins::BTN_A, INPUT_PULLUP);
  pinMode(pins::BTN_B, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetPinAttenuation(pins::HEAD_ID_ADC, ADC_11db);
  analogSetPinAttenuation(pins::VBAT_ADC, ADC_11db);
  vbat = readVolts(pins::VBAT_ADC) * kVbatDivider;
  Serial.printf("# battery %.2f V\n", vbat);

  SPI.begin(pins::SPI_SCK, pins::SPI_MISO, pins::SPI_MOSI);
  if (!imu.begin()) {
    Serial.printf("# HW FAULT: BMI160 not found (chip id 0x%02X). Check wiring/CS.\n", imu.chipId());
    hw_ok = false;
  }
  const bool power_ok = vbat >= kMotorPowerMinV;
  if (!power_ok)
    Serial.printf("# HW FAULT: motor supply %.1f V (USB only / battery off?). Motors disabled until reboot.\n", vbat);
  for (int i = 0; i < 3; ++i) {
    motor_ok[i] = setupMotor(i, power_ok);
    if (!motor_ok[i]) hw_ok = false;
  }

  Vec3 z;
  if (!storage.loadJointZero(z)) {
    for (int i = 0; i < 3; ++i) z[i] = shaftAngle(i);
    Serial.println("# no joint zero stored: using current position. Straighten head and send 'z' (motors off).");
  }
  // Single-turn absolute encoders: pick the zero representation closest to where we are now.
  for (int i = 0; i < 3; ++i) joint_offset[i] = wrapNear(z[i], shaftAngle(i));
  for (int i = 0; i < 3; ++i) {
    target_shaft[i] = shaftAngle(i);
    if (motor_ok[i]) mot[i]->disable();
  }

  static ControllerConfig cfg;
  controller = new Controller(storage, cfg);
  if (!hw_ok) Serial.println("# HARDWARE FAULT: motors stay off (LED red double flash). Fix and power-cycle.");
  Serial.println("t_ms,state,gx,gy,gz,q1,q2,q3,qc1,qc2,qc3,vbat,head");
  next_tick_us = micros() + 1000;
}

void loop() {
  for (int i = 0; i < 3; ++i) {
    if (motor_ok[i]) {
      mot[i]->loopFOC();
      mot[i]->move(target_shaft[i]);
    } else {
      enc[i]->update();  // keep the joint angle readable for telemetry
    }
  }

  // Fixed 1 kHz grid: the biquads are designed for fs = 1000 Hz. Re-arming from "now" made the
  // real rate ~5-10 % lower (each tick started late by part of a loopFOC pass) and shifted f0.
  const uint32_t now = micros();
  if (int32_t(now - next_tick_us) < 0) return;
  next_tick_us += 1000;
  if (int32_t(now - next_tick_us) > 5000) next_tick_us = now + 1000;  // stalled: resync, do not burst
  ++tick;

  Inputs in;
  in.dt = 0.001f;
  in.hw_ok = hw_ok;
  Vec3 g_raw, a_raw;
  in.imu_ok = imu.read(g_raw, a_raw);
  for (int i = 0; i < 3; ++i) {
    in.gyro[i] = kImuSign[i] * g_raw[kImuAxis[i]];
    in.accel[i] = kImuSign[i] * a_raw[kImuAxis[i]];
  }
  if (tick % 10 == 0) {  // slow signals at 100 Hz
    head_volts = readVolts(pins::HEAD_ID_ADC, 4);
    vbat = readVolts(pins::VBAT_ADC, 4) * kVbatDivider;
    const float vs = supplyVolts(vbat);
    for (int i = 0; i < 3; ++i) drv[i]->voltage_power_supply = vs;
  }
  in.head_volts = head_volts;
  in.head_fresh = (tick % 10 == 0);  // the head ADC only changes at 100 Hz: debounce counts samples
  in.vbat = vbat;
  in.btn_a = digitalRead(pins::BTN_A) == LOW;
  in.btn_b = digitalRead(pins::BTN_B) == LOW;
  in.q_meas = jointAngles();

  Outputs out = controller->step(in);

  haptic_ms += out.haptic_pulses * 240;
  if (!out.haptic_ok) haptic_ms = 0;  // FAULT / LOW_BATTERY / HW_FAULT / boot: motors stay off
  float buzz = 0;
  bool buzzing = false;
  if (haptic_ms > 0) {  // felt, not just seen: 40 Hz +/-1 deg buzz, 120 ms on / 120 ms off
    --haptic_ms;
    if ((haptic_ms / 120) % 2 == 0) {
      buzz = ((millis() / 12) % 2 ? 1.0f : -1.0f) * kDeg;
      buzzing = true;
    }
  }
  // The buzz is made by the motors, so power them for it even in NO_HEAD / POSE (target = where
  // they are now, +/-1 deg), then release them again.
  const bool motors_on = hw_ok && (out.motor_mode == MotorMode::Position || buzzing);
  MotorMode eff_mode = motors_on ? MotorMode::Position : MotorMode::Off;
  if (eff_mode != last_mode) {
    for (int i = 0; i < 3; ++i) {
      if (!motor_ok[i]) continue;
      if (eff_mode == MotorMode::Position) mot[i]->enable(); else mot[i]->disable();
    }
    last_mode = eff_mode;
  }
  const float vlim = out.motor_mode == MotorMode::Position ? out.voltage_limit : (buzzing ? kBuzzVolts : 0.0f);
  for (int i = 0; i < 3; ++i) {
    mot[i]->voltage_limit = vlim;
    // SimpleFOC copies voltage_limit into the velocity PID limit only once, in init(); without this
    // line the per-head limit would never take effect and the 3 V set at setup would stay.
    mot[i]->PID_velocity.limit = vlim;
    target_shaft[i] = out.q_cmd[i] + joint_offset[i] + (i == 0 ? buzz : 0);
  }
  setLed(out, millis());

  if (tick % 10 == 0 && Serial.availableForWrite() >= kTelemetryMinFree) {  // 100 Hz, never blocks
    char line[200];
    int n = snprintf(line, sizeof line, "%lu,%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%s\n",
                     (unsigned long)millis(), stateName(controller->state()), in.gyro.x, in.gyro.y, in.gyro.z,
                     in.q_meas.x, in.q_meas.y, in.q_meas.z, out.q_cmd.x, out.q_cmd.y, out.q_cmd.z, vbat,
                     controller->head().name);
    if (n > 0 && n < int(sizeof line) && Serial.availableForWrite() >= n) Serial.write((const uint8_t*)line, n);
  }
  handleSerial();
}
