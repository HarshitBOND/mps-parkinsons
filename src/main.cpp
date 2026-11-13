// MPS Parkinsons firmware (ESP32-S3).
// All decision logic lives in lib/mps_core (Controller); this file only moves data between
// the hardware and the Controller, so what you simulate on the Mac is what runs here.
//
// Loop: every pass runs loopFOC() for the 3 motors (as fast as possible, ~3-6 kHz);
//       every 1 ms runs one Controller step (IMU read, buttons, head ID, setpoints).
// Serial commands (921600 baud): z = save joint zero (head straight), p = print profile,
//       r = forget profile + poses, a = force FOC re-alignment on next boot.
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
static uint32_t last_tick_us = 0, tick = 0;
static float head_volts = 3.3f, vbat = 11.1f;
static int haptic_ms = 0;
constexpr float kBuzzVolts = 2.0f;  // motor voltage limit used for the haptic buzz when no head sets one

static float readVolts(int pin, int n = 8) {
  uint32_t s = 0;
  for (int i = 0; i < n; ++i) s += analogReadMilliVolts(pin);
  return s / (1000.0f * n);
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
    case Led::Off: break;
  }
  neopixelWrite(pins::RGB_LED, r, g, b);
}

static void setupMotor(int i) {
  enc[i]->init(&SPI);
  drv[i]->voltage_power_supply = vbat;
  drv[i]->voltage_limit = vbat;
  drv[i]->pwm_frequency = 25000;
  drv[i]->init();
  mot[i]->linkSensor(enc[i]);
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
  mot[i]->init();
  mot[i]->initFOC();  // aligns only if no stored values
  // Write flash only after a real alignment, not on every boot (NVS wear).
  if (!have_align)
    storage.saveFocAlign(i, mot[i]->zero_electric_angle, mot[i]->sensor_direction == Direction::CW ? 1 : -1);
}

static Vec3 jointAngles() {
  Vec3 q;
  for (int i = 0; i < 3; ++i) q[i] = mot[i]->shaftAngle() - joint_offset[i];
  return q;
}

static void handleSerial() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'z') {
    Vec3 z;
    for (int i = 0; i < 3; ++i) z[i] = mot[i]->shaftAngle();
    storage.saveJointZero(z);
    joint_offset = z;
    Serial.println("# joint zero saved");
  } else if (c == 'p') {
    const TremorProfile& p = controller->profile();
    Serial.printf("# profile valid=%d f0=%.2f bw=%.2f amp=%.2fdeg\n", p.valid, p.f0_hz, p.bw_hz, p.amp_rad / kDeg);
  } else if (c == 'r') {
    storage.clearAll();
    Serial.println("# storage cleared, rebooting");
    delay(100);
    ESP.restart();
  } else if (c == 'a') {
    for (int i = 0; i < 3; ++i) storage.saveFocAlign(i, NOT_SET, 0);
    Serial.println("# FOC alignment will run at next boot. Re-send 'z' afterwards: the joint zero may move.");
  }
}

void setup() {
  Serial.begin(921600);
  delay(300);
  Serial.println("# MPS Parkinsons boot");
  storage.begin();

  pinMode(pins::BTN_A, INPUT_PULLUP);
  pinMode(pins::BTN_B, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetPinAttenuation(pins::HEAD_ID_ADC, ADC_11db);
  analogSetPinAttenuation(pins::VBAT_ADC, ADC_11db);
  vbat = readVolts(pins::VBAT_ADC) * kVbatDivider;

  SPI.begin(pins::SPI_SCK, pins::SPI_MISO, pins::SPI_MOSI);
  if (!imu.begin()) {
    Serial.printf("# BMI160 not found (chip id 0x%02X). Check wiring/CS.\n", imu.chipId());
  }
  for (int i = 0; i < 3; ++i) setupMotor(i);

  Vec3 z;
  if (!storage.loadJointZero(z)) {
    for (int i = 0; i < 3; ++i) z[i] = mot[i]->shaftAngle();
    Serial.println("# no joint zero stored: using current position. Straighten head and send 'z'.");
  }
  // Single-turn absolute encoders: pick the zero representation closest to where we are now.
  for (int i = 0; i < 3; ++i) joint_offset[i] = wrapNear(z[i], mot[i]->shaftAngle());
  for (int i = 0; i < 3; ++i) { target_shaft[i] = mot[i]->shaftAngle(); mot[i]->disable(); }

  static ControllerConfig cfg;
  controller = new Controller(storage, cfg);
  Serial.println("t_ms,state,gx,gy,gz,q1,q2,q3,qc1,qc2,qc3,vbat,head");
  last_tick_us = micros();
}

void loop() {
  for (int i = 0; i < 3; ++i) {
    mot[i]->loopFOC();
    mot[i]->move(target_shaft[i]);
  }

  uint32_t now = micros();
  if (now - last_tick_us < 1000) return;
  float dt = (now - last_tick_us) * 1e-6f;
  last_tick_us = now;
  ++tick;

  Inputs in;
  in.dt = dt;
  Vec3 g_raw, a_raw;
  imu.read(g_raw, a_raw);
  for (int i = 0; i < 3; ++i) {
    in.gyro[i] = kImuSign[i] * g_raw[kImuAxis[i]];
    in.accel[i] = kImuSign[i] * a_raw[kImuAxis[i]];
  }
  if (tick % 10 == 0) {  // slow signals at 100 Hz
    head_volts = readVolts(pins::HEAD_ID_ADC, 4);
    vbat = readVolts(pins::VBAT_ADC, 4) * kVbatDivider;
    for (int i = 0; i < 3; ++i) drv[i]->voltage_power_supply = vbat;
  }
  in.head_volts = head_volts;
  in.head_fresh = (tick % 10 == 0);  // the head ADC only changes at 100 Hz: debounce counts samples
  in.vbat = vbat;
  in.btn_a = digitalRead(pins::BTN_A) == LOW;
  in.btn_b = digitalRead(pins::BTN_B) == LOW;
  in.q_meas = jointAngles();

  Outputs out = controller->step(in);

  haptic_ms += out.haptic_pulses * 240;
  if (!out.haptic_ok) haptic_ms = 0;  // FAULT / LOW_BATTERY / boot: motors stay off, drop the buzz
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
  const bool motors_on = out.motor_mode == MotorMode::Position || buzzing;
  MotorMode eff_mode = motors_on ? MotorMode::Position : MotorMode::Off;
  if (eff_mode != last_mode) {
    for (int i = 0; i < 3; ++i) {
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

  if (tick % 10 == 0) {  // 100 Hz telemetry for tools/serial_plot.py
    Serial.printf("%lu,%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%s\n", millis(),
                  stateName(controller->state()), in.gyro.x, in.gyro.y, in.gyro.z, in.q_meas.x, in.q_meas.y,
                  in.q_meas.z, out.q_cmd.x, out.q_cmd.y, out.q_cmd.z, vbat, controller->head().name);
  }
  handleSerial();
}
