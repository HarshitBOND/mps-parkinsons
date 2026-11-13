// State machine: boot -> head -> pose -> calibrate -> stabilise, persistence, safety.
#include <unity.h>

#include <cmath>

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
  return UNITY_END();
}
