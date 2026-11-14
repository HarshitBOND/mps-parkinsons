// State machine: boot -> head -> pose -> calibrate -> stabilise, persistence, safety.
#include <unity.h>

#include <cmath>
#include <cstring>

#include "Controller.h"

using namespace mps;

void setUp() {}
void tearDown() {}

struct Rig {
  MemoryStorage store;
  Controller ctl{store};
  Inputs in;
  Outputs out;
  float t = 0;
  float tremor_deg = 3.0f;
  Rig() { in.accel = {0, 0, 9.81f}; in.head_volts = HeadId::ohmsToVolts(1000); }  // spoon
  void run(float seconds) {
    int n = int(seconds * 1000);
    for (int i = 0; i < n; ++i) {
      float w = 2 * kPi * 5.0f;
      in.gyro = {tremor_deg * kDeg * w * std::cos(w * t), 0, 0};
      out = ctl.step(in);
      if (out.motor_mode == MotorMode::Position) in.q_meas = out.q_cmd;  // ideal motors
      t += 0.001f;
    }
  }
  void press(bool& b, float hold) { b = true; run(hold); b = false; run(0.1f); }
};

static void test_boot_to_idle_with_spoon() {
  Rig r;
  r.run(3.0f);
  TEST_ASSERT_EQUAL_STRING("IDLE", stateName(r.ctl.state()));
  TEST_ASSERT_EQUAL_STRING("spoon", r.ctl.head().name);
}

static void test_no_head_motors_off() {
  Rig r;
  r.in.head_volts = 3.3f;
  r.run(3.0f);
  TEST_ASSERT_EQUAL_STRING("NO_HEAD", stateName(r.ctl.state()));
  TEST_ASSERT_TRUE(r.out.motor_mode == MotorMode::Off);
}

static void test_first_start_calibrates_then_stabilises() {
  Rig r;
  r.run(3.0f);
  r.press(r.in.btn_a, 0.2f);
  TEST_ASSERT_EQUAL_STRING("CAL_TREMOR", stateName(r.ctl.state()));
  r.run(26.0f);
  TEST_ASSERT_EQUAL_STRING("STABILIZE", stateName(r.ctl.state()));
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 5.0f, r.ctl.profile().f0_hz);
  TremorProfile saved;
  TEST_ASSERT_TRUE(r.store.loadProfile(saved));
}

static void test_pose_mode_captures_cup_angle_and_remembers_it() {
  Rig r;
  r.run(3.0f);
  r.press(r.in.btn_a, 1.2f);  // long press -> POSE
  TEST_ASSERT_EQUAL_STRING("POSE", stateName(r.ctl.state()));
  TEST_ASSERT_TRUE(r.out.motor_mode == MotorMode::Free);
  r.in.q_meas = {0, 0, 90 * kDeg};  // user bends the head to 90 deg
  r.press(r.in.btn_a, 0.2f);        // confirm
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 90 * kDeg, r.ctl.qHome().z);
  Vec3 q;
  TEST_ASSERT_TRUE(r.store.loadPose(HeadType::Spoon, q));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 90 * kDeg, q.z);
}

static void test_pose_near_gimbal_lock_is_refused() {
  Rig r;
  r.run(3.0f);
  r.press(r.in.btn_a, 1.2f);
  r.in.q_meas = {0, 88 * kDeg, 0};
  r.press(r.in.btn_a, 0.2f);
  TEST_ASSERT_EQUAL_STRING("POSE", stateName(r.ctl.state()));
}

static void test_stabilize_stays_within_joint_limits() {
  Rig r;
  r.tremor_deg = 60.0f;  // absurdly large tremor
  TremorProfile p; p.valid = true; p.f0_hz = 5; p.bw_hz = 2;
  r.store.saveProfile(p);
  Controller c2(r.store);
  // Use the second controller with stored profile
  Inputs in = r.in; Outputs out;
  float lim = HeadId::fromType(HeadType::Spoon).joint_limit_rad;
  float t = 0; bool pressed = false;
  for (int i = 0; i < 8000; ++i) {
    if (i == 3000) pressed = true;
    if (i == 3200) pressed = false;
    in.btn_a = pressed;
    float w = 2 * kPi * 5.0f;
    in.gyro = {60 * kDeg * w * std::cos(w * t), 0, 0};
    out = c2.step(in);
    if (out.motor_mode == MotorMode::Position) in.q_meas = out.q_cmd;
    for (int k = 0; k < 3; ++k) TEST_ASSERT_TRUE(std::fabs(out.q_cmd[k]) <= lim + 1e-4f);  // home is 0,0,0
    t += 0.001f;
  }
  TEST_ASSERT_EQUAL_STRING("STABILIZE", stateName(c2.state()));
}

static void test_head_removed_turns_motors_off() {
  Rig r;
  r.run(3.0f);
  r.in.head_volts = 3.3f;
  r.run(0.2f);
  TEST_ASSERT_TRUE(r.out.motor_mode == MotorMode::Off);
}

static void test_low_battery_stops_motors() {
  Rig r;
  r.run(3.0f);
  r.in.vbat = 9.0f;
  r.run(2.5f);
  TEST_ASSERT_EQUAL_STRING("LOW_BATTERY", stateName(r.ctl.state()));
  TEST_ASSERT_TRUE(r.out.motor_mode == MotorMode::Off);
}

static void test_fault_recovers_when_shorted_head_is_replaced_by_good_head() {
  Rig r;
  r.in.head_volts = HeadId::ohmsToVolts(100);  // wet / shorted connector
  r.run(3.0f);
  TEST_ASSERT_EQUAL_STRING("FAULT", stateName(r.ctl.state()));
  r.in.head_volts = HeadId::ohmsToVolts(1000);  // spoon plugged in without ever reading "open"
  r.run(1.0f);
  TEST_ASSERT_EQUAL_STRING("spoon", r.ctl.head().name);
  TEST_ASSERT_TRUE(r.ctl.state() == State::MoveToPose || r.ctl.state() == State::Idle);
}

static void test_head_debounce_counts_adc_samples_not_ticks() {
  Rig r;
  r.run(3.0f);  // spoon, IDLE
  // The firmware only gets a new ADC value every 10 ticks. Stale ticks must not count.
  r.in.head_volts = 3.3f;
  r.in.head_fresh = false;
  r.run(1.0f);
  TEST_ASSERT_EQUAL_STRING("IDLE", stateName(r.ctl.state()));
  // A single fresh glitch sample is not enough either.
  r.in.head_fresh = true;
  r.run(0.002f);
  r.in.head_volts = HeadId::ohmsToVolts(1000);
  r.run(0.5f);
  TEST_ASSERT_EQUAL_STRING("spoon", r.ctl.head().name);
  TEST_ASSERT_TRUE(r.ctl.state() != State::NoHead);
}

static void test_haptic_allowed_with_motors_off_but_not_in_fault_or_low_battery() {
  Rig r;
  r.run(3.0f);
  r.press(r.in.btn_a, 1.2f);  // POSE: motors Free, the 3-buzz refusal must still be feelable
  r.in.q_meas = {0, 88 * kDeg, 0};
  int pulses = 0; bool ok_all = true;
  r.in.btn_a = true; r.run(0.1f); r.in.btn_a = false;
  for (int i = 0; i < 300; ++i) {
    r.run(0.001f);
    pulses += r.out.haptic_pulses;
    if (r.out.haptic_pulses) ok_all = ok_all && r.out.haptic_ok && r.out.motor_mode == MotorMode::Free;
  }
  TEST_ASSERT_EQUAL(3, pulses);
  TEST_ASSERT_TRUE(ok_all);

  Rig f;
  f.in.head_volts = HeadId::ohmsToVolts(100);
  bool fault_pulse_allowed = false;
  for (int i = 0; i < 3000; ++i) {
    f.run(0.001f);
    if (f.ctl.state() == State::Fault && f.out.haptic_pulses && f.out.haptic_ok) fault_pulse_allowed = true;
  }
  TEST_ASSERT_FALSE(fault_pulse_allowed);
  TEST_ASSERT_FALSE(f.out.haptic_ok);
}

static bool finiteOut(const Outputs& o) { return finite3(o.q_cmd) && std::isfinite(o.voltage_limit); }

// Fix 4: POSE refusal margin is 15 deg + joint limit. 55 deg used to be accepted for the spoon.
static void test_pose_refused_when_travel_could_reach_lock() {
  Rig r;
  r.run(3.0f);
  r.press(r.in.btn_a, 1.2f);
  r.in.q_meas = {0, 55 * kDeg, 0};
  r.press(r.in.btn_a, 0.2f);
  TEST_ASSERT_EQUAL_STRING("POSE", stateName(r.ctl.state()));
  Vec3 q;
  TEST_ASSERT_FALSE(r.store.loadPose(HeadType::Spoon, q));
  r.in.q_meas = {0, 45 * kDeg, 0};  // fine
  r.press(r.in.btn_a, 0.2f);
  TEST_ASSERT_EQUAL_STRING("CAL_TREMOR", stateName(r.ctl.state()));
}

// Fix 6: corrupted NVS data must never reach the motors.
static void test_corrupt_stored_profile_is_ignored() {
  const float bad_f0[] = {NAN, INFINITY, -3.0f, 1e30f, 0.0f};
  for (float f0 : bad_f0) {
    MemoryStorage store;
    TremorProfile p; p.valid = true; p.f0_hz = f0; p.bw_hz = 1;
    store.saveProfile(p);
    Controller c(store);
    TEST_ASSERT_FALSE(c.profile().valid);
  }
  {  // a stored "valid" byte that is neither 0 nor 1
    MemoryStorage store;
    TremorProfile p; p.f0_hz = 5; p.bw_hz = 1;
    uint8_t junk = 0x37;
    std::memcpy(&p.valid, &junk, 1);
    store.saveProfile(p);
    Controller c(store);
    TEST_ASSERT_FALSE(c.profile().valid);
  }
  {  // a good profile is kept
    MemoryStorage store;
    TremorProfile p; p.valid = true; p.f0_hz = 5; p.bw_hz = 1; p.amp_rad = 0.05f;
    store.saveProfile(p);
    Controller c(store);
    TEST_ASSERT_TRUE(c.profile().valid);
  }
}

static void test_corrupt_stored_pose_falls_back_to_default() {
  const Vec3 bad[] = {{NAN, 0, 0}, {0, 1e30f, 0}, {0, 0, -INFINITY}, {0, 80 * kDeg, 0}, {7.0f, 0, 0}};
  for (const Vec3& q : bad) {
    Rig r;
    r.store.savePose(HeadType::Spoon, q);
    r.run(3.0f);
    TEST_ASSERT_EQUAL_STRING("IDLE", stateName(r.ctl.state()));
    TEST_ASSERT_TRUE(finite3(r.ctl.qHome()));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0, r.ctl.qHome().norm());  // spoon default = straight
    TEST_ASSERT_TRUE(finiteOut(r.out));
  }
  Rig ok;  // a sane stored pose is still used
  ok.store.savePose(HeadType::Spoon, {0.1f, -0.2f, 0.5f});
  ok.run(3.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, ok.ctl.qHome().z);
}

static void test_joint_zero_validation() {
  TEST_ASSERT_TRUE(validJointZero({0.1f, 6.0f, -3.0f}));
  TEST_ASSERT_FALSE(validJointZero({NAN, 0, 0}));
  TEST_ASSERT_FALSE(validJointZero({0, 1e30f, 0}));
}

// Fix 6: NaN from the IMU (or anywhere upstream) must not produce NaN setpoints.
static void test_nan_imu_sample_never_reaches_motors() {
  Rig r;
  TremorProfile p; p.valid = true; p.f0_hz = 5; p.bw_hz = 1; p.amp_rad = 0.05f;
  r.store.saveProfile(p);
  Controller c(r.store);
  Inputs in = r.in; Outputs out;
  for (int i = 0; i < 6000; ++i) {
    in.btn_a = (i >= 3000 && i < 3200);
    float t = i * 0.001f, w = 2 * kPi * 5.0f;
    in.gyro = {3 * kDeg * w * std::cos(w * t), 0, 0};
    if (i == 4500) in.gyro = {NAN, 0, 0};
    if (i == 4501) in.accel = {INFINITY, 0, 0};
    if (i == 4502) { in.accel = {0, 0, 9.81f}; in.dt = NAN; }
    if (i == 4503) in.dt = 5.0f;  // stalled loop
    if (i == 4504) in.dt = 0.001f;
    out = c.step(in);
    TEST_ASSERT_TRUE(finiteOut(out));
    if (out.motor_mode == MotorMode::Position) in.q_meas = out.q_cmd;
  }
  TEST_ASSERT_EQUAL_STRING("STABILIZE", stateName(c.state()));
}

static void test_stabilizer_nan_guard_holds_home() {
  Stabilizer s;
  TremorProfile p; p.valid = true; p.f0_hz = 5; p.bw_hz = 1;
  s.configure(1000, p, HeadId::fromType(HeadType::Cup));
  Vec3 home{0, 0, 90 * kDeg};
  s.start(home, {0, 0, 1});
  Vec3 q = s.update({NAN, 0, 0}, {0, 0, 1}, 0.001f);
  TEST_ASSERT_TRUE(finite3(q));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, home.z, q.z);
  for (int i = 0; i < 100; ++i) q = s.update({0.1f, 0, 0}, {0, 0, 1}, 0.001f);  // recovers
  TEST_ASSERT_TRUE(finite3(q));
}

// Fix 8: hardware fault = motors off, red double flash, sticky until reboot.
static void test_hardware_fault_from_hal_is_sticky_and_motors_off() {
  Rig r;
  r.run(3.0f);
  TEST_ASSERT_EQUAL_STRING("IDLE", stateName(r.ctl.state()));
  r.in.hw_ok = false;
  r.run(0.01f);
  TEST_ASSERT_EQUAL_STRING("HW_FAULT", stateName(r.ctl.state()));
  r.in.hw_ok = true;
  r.press(r.in.btn_a, 0.2f);
  r.press(r.in.btn_b, 1.5f);
  r.in.head_volts = 3.3f; r.run(0.5f);
  r.in.head_volts = HeadId::ohmsToVolts(1000); r.run(0.5f);
  TEST_ASSERT_EQUAL_STRING("HW_FAULT", stateName(r.ctl.state()));
  TEST_ASSERT_TRUE(r.out.motor_mode == MotorMode::Off);
  TEST_ASSERT_TRUE(r.out.led == Led::HardwareFault);
  TEST_ASSERT_FALSE(r.out.haptic_ok);
}

static void test_dead_imu_trips_hardware_fault_but_glitch_does_not() {
  Rig r;
  r.run(3.0f);
  r.in.imu_ok = false; r.run(0.1f); r.in.imu_ok = true; r.run(0.2f);  // one short glitch
  TEST_ASSERT_EQUAL_STRING("IDLE", stateName(r.ctl.state()));
  r.in.accel = {0, 0, 0};  // SPI bus dead: all-zero frames, no gravity
  r.run(0.7f);
  TEST_ASSERT_EQUAL_STRING("HW_FAULT", stateName(r.ctl.state()));
  TEST_ASSERT_TRUE(r.out.motor_mode == MotorMode::Off);
}

static void test_hardware_fault_led_overrides_battery_display() {
  Rig r;
  r.run(3.0f);
  r.press(r.in.btn_b, 0.2f);  // battery level on the LED for 2 s
  TEST_ASSERT_TRUE(r.out.led == Led::Battery);
  r.in.hw_ok = false;
  r.run(0.01f);
  TEST_ASSERT_TRUE(r.out.led == Led::HardwareFault);
}

static void test_missing_imu_at_boot_never_enables_motors() {
  Rig r;
  r.in.hw_ok = false;
  for (int i = 0; i < 4000; ++i) {
    r.run(0.001f);
    TEST_ASSERT_TRUE(r.out.motor_mode == MotorMode::Off);
  }
  TEST_ASSERT_EQUAL_STRING("HW_FAULT", stateName(r.ctl.state()));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_boot_to_idle_with_spoon);
  RUN_TEST(test_no_head_motors_off);
  RUN_TEST(test_first_start_calibrates_then_stabilises);
  RUN_TEST(test_pose_mode_captures_cup_angle_and_remembers_it);
  RUN_TEST(test_pose_near_gimbal_lock_is_refused);
  RUN_TEST(test_stabilize_stays_within_joint_limits);
  RUN_TEST(test_head_removed_turns_motors_off);
  RUN_TEST(test_low_battery_stops_motors);
  RUN_TEST(test_fault_recovers_when_shorted_head_is_replaced_by_good_head);
  RUN_TEST(test_head_debounce_counts_adc_samples_not_ticks);
  RUN_TEST(test_haptic_allowed_with_motors_off_but_not_in_fault_or_low_battery);
  RUN_TEST(test_pose_refused_when_travel_could_reach_lock);
  RUN_TEST(test_corrupt_stored_profile_is_ignored);
  RUN_TEST(test_corrupt_stored_pose_falls_back_to_default);
  RUN_TEST(test_joint_zero_validation);
  RUN_TEST(test_nan_imu_sample_never_reaches_motors);
  RUN_TEST(test_stabilizer_nan_guard_holds_home);
  RUN_TEST(test_hardware_fault_from_hal_is_sticky_and_motors_off);
  RUN_TEST(test_dead_imu_trips_hardware_fault_but_glitch_does_not);
  RUN_TEST(test_missing_imu_at_boot_never_enables_motors);
  RUN_TEST(test_hardware_fault_led_overrides_battery_display);
  return UNITY_END();
}
