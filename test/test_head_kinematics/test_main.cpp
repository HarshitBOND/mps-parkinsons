// Head ID + gimbal kinematics.  Run: pio test -e native
#include <unity.h>

#include <initializer_list>

#include "GimbalKinematics.h"
#include "HeadId.h"

using namespace mps;

void setUp() {}
void tearDown() {}

static void test_every_table_head_classifies_with_5pct_tolerance() {
  int n;
  const HeadParams* t = HeadId::table(n);
  for (int i = 0; i < n; ++i) {
    for (float tol : {0.95f, 1.0f, 1.05f}) {
      float v = HeadId::ohmsToVolts(t[i].r_nominal_ohm * tol);
      HeadParams p = HeadId::classify(v);
      TEST_ASSERT_EQUAL_STRING(t[i].name, p.name);
    }
  }
}

static void test_open_and_short() {
  TEST_ASSERT_TRUE(HeadId::classify(3.29f).type == HeadType::None);
  TEST_ASSERT_TRUE(HeadId::classify(0.01f).type == HeadType::Shorted);
}

static void test_unknown_resistor_is_generic_linear_mass() {
  // 12k is between the 10k and 15k bins -> generic, 5 g per kOhm = 60 g
  HeadParams p = HeadId::classify(HeadId::ohmsToVolts(12000));
  TEST_ASSERT_TRUE(p.type == HeadType::Generic);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.060f, p.mass_kg);
}

static void test_table_heads_within_motor_torque() {
  int n;
  const HeadParams* t = HeadId::table(n);
  for (int i = 0; i < n; ++i) {
    HeadParams p = HeadId::fromType(t[i].type);
    TEST_ASSERT_FALSE_MESSAGE(p.overweight, p.name);
  }
}

static void test_300g_cup_flagged_overweight() {
  HeadParams p = HeadId::fromType(HeadType::Cup);
  TEST_ASSERT_FALSE(p.overweight);  // the real 100 g, 2 cm cup is fine
  p.mass_kg = 0.300f;
  p.com_m = 0.06f;
  MotorSpec m;
  TEST_ASSERT_TRUE(p.mass_kg * 9.81f * p.com_m > m.max_torque(p.voltage_limit));  // beyond the motor
  HeadId::checkTorque(p, m);
  TEST_ASSERT_TRUE(p.overweight);  // and the flag the firmware relies on is actually raised
}

static void test_swapping_between_generic_heads_is_detected() {
  HeadDetector d(5);
  int changes = 0;
  for (int i = 0; i < 10; ++i) changes += d.update(HeadId::ohmsToVolts(5000));
  TEST_ASSERT_EQUAL(1, changes);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.025f, d.current().mass_kg);
  // 8 kOhm is also generic (between the 6.8k and 10k bins) but a different head.
  for (int i = 0; i < 10; ++i) changes += d.update(HeadId::ohmsToVolts(8000));
  TEST_ASSERT_EQUAL(2, changes);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.040f, d.current().mass_kg);
  // Small resistor jitter on the same generic head must NOT count as a swap.
  for (int i = 0; i < 10; ++i) changes += d.update(HeadId::ohmsToVolts(8000 * 1.03f));
  TEST_ASSERT_EQUAL(2, changes);
}

static void test_head_detector_debounce() {
  HeadDetector d(5);
  float v = HeadId::ohmsToVolts(1000);
  int changes = 0;
  for (int i = 0; i < 4; ++i) changes += d.update(v);
  TEST_ASSERT_EQUAL(0, changes);
  for (int i = 0; i < 10; ++i) changes += d.update(v);
  TEST_ASSERT_EQUAL(1, changes);
  TEST_ASSERT_TRUE(d.current().type == HeadType::Spoon);
}

static void test_ik_roundtrip_spoon_and_cup_poses() {
  Vec3 poses[] = {{0, 0, 0}, {0, 0, 90 * kDeg}, {10 * kDeg, -20 * kDeg, 45 * kDeg}, {-30 * kDeg, 30 * kDeg, -80 * kDeg}};
  for (auto& q : poses) {
    Vec3 r = GimbalKinematics::inverse(GimbalKinematics::forward(q), q);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, q.x, r.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, q.y, r.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, q.z, r.z);
  }
}

static void test_same_handle_roll_needs_different_motors_at_cup_pose() {
  // Undo a 2 deg rotation of the handle about its own y axis (pitch).
  Mat3 corr = Mat3::expMap(Vec3{0, -2 * kDeg, 0});
  Vec3 spoon{0, 0, 0}, cup{0, 0, 90 * kDeg};
  Vec3 qs = GimbalKinematics::inverse(corr * GimbalKinematics::forward(spoon), spoon);
  Vec3 qc = GimbalKinematics::inverse(corr * GimbalKinematics::forward(cup), cup);
  // Both use joint 2 here because joint 2's axis sits before joint 3 in the chain...
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -2 * kDeg, qs.y);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -2 * kDeg, qc.y);
  // ...but a handle yaw at a 30 deg roll pose needs joints 2 AND 3 together.
  Vec3 rolled{30 * kDeg, 0, 0};
  Mat3 yaw = Mat3::expMap(Vec3{0, 0, -2 * kDeg});
  Vec3 qr = GimbalKinematics::inverse(yaw * GimbalKinematics::forward(rolled), rolled);
  TEST_ASSERT_TRUE(std::fabs(qr.y) > 0.5f * kDeg);
  TEST_ASSERT_TRUE(std::fabs(qr.z - 0) > 0.5f * kDeg);
}

static void test_gimbal_lock_detection() {
  TEST_ASSERT_FALSE(GimbalKinematics::nearGimbalLock({0, 0, 90 * kDeg}));
  TEST_ASSERT_TRUE(GimbalKinematics::nearGimbalLock({0, 85 * kDeg, 0}));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_every_table_head_classifies_with_5pct_tolerance);
  RUN_TEST(test_open_and_short);
  RUN_TEST(test_unknown_resistor_is_generic_linear_mass);
  RUN_TEST(test_table_heads_within_motor_torque);
  RUN_TEST(test_300g_cup_flagged_overweight);
  RUN_TEST(test_head_detector_debounce);
  RUN_TEST(test_swapping_between_generic_heads_is_detected);
  RUN_TEST(test_ik_roundtrip_spoon_and_cup_poses);
  RUN_TEST(test_same_handle_roll_needs_different_motors_at_cup_pose);
  RUN_TEST(test_gimbal_lock_detection);
  return UNITY_END();
}
