// Filters + tremor calibration.  Run: pio test -e native
#include <unity.h>

#include <cmath>
#include <random>

#include "Biquad.h"
#include "TremorCalibrator.h"

using namespace mps;

void setUp() {}
void tearDown() {}

static void test_bandpass_unity_gain_zero_phase_at_center() {
  Biquad bp(Biquad::Type::BandPass, 5.0f, 1.0f, 1000.0f);
  float mag, ph;
  bp.response(5.0f, 1000.0f, mag, ph);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, mag);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.0f, ph);
}

static void test_hp_plus_bp_rejects_voluntary_motion() {
  Biquad hp(Biquad::Type::HighPass, 1.5f, 0.7071f, 1000.0f);
  Biquad bp(Biquad::Type::BandPass, 5.0f, 1.0f, 1000.0f);
  float m1, p1, m2, p2;
  hp.response(0.5f, 1000.0f, m1, p1);
  bp.response(0.5f, 1000.0f, m2, p2);
  TEST_ASSERT_LESS_THAN_FLOAT(0.02f, m1 * m2);  // < -34 dB at a slow 0.5 Hz reach
}

static void test_biquad_time_domain_matches_response() {
  Biquad bp(Biquad::Type::BandPass, 5.0f, 1.0f, 1000.0f);
  float peak = 0;
  for (int n = 0; n < 4000; ++n) {
    float y = bp.process(std::sin(2 * kPi * 5.0f * n / 1000.0f));
    if (n > 2000) peak = std::fmax(peak, std::fabs(y));
  }
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.0f, peak);
}

static void run_calibration(float f_true, float amp_deg, float voluntary_deg, float noise_dps,
                            TremorCalibrator& cal) {
  std::mt19937 rng(42);
  std::normal_distribution<float> noise(0, noise_dps * kDeg);
  const float fs = 1000;
  cal.start(fs, 25.0f);
  for (int n = 0; cal.status() == TremorCalibrator::Status::Running; ++n) {
    float t = n / fs;
    // angle = A sin(2 pi f t) -> rate = A 2 pi f cos(...)
    float w = 2 * kPi * f_true;
    float rate = amp_deg * kDeg * w * std::cos(w * t);
    float vol = voluntary_deg * kDeg * 2 * kPi * 0.3f * std::cos(2 * kPi * 0.3f * t);
    Vec3 g{rate + noise(rng), 0.6f * rate + vol + noise(rng), 0.2f * rate + noise(rng)};
    cal.feed(g);
  }
}

static void test_calibrator_finds_5hz_tremor() {
  TremorCalibrator cal;
  run_calibration(5.0f, 3.0f, 10.0f, 0.5f, cal);
  TEST_ASSERT_TRUE(cal.status() == TremorCalibrator::Status::Done);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 5.0f, cal.result().f0_hz);
  TEST_ASSERT_FLOAT_WITHIN(0.6f * kDeg, 3.0f * kDeg, cal.result().amp_rad);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 1.0f, cal.result().axis_weight.x);
}

static void test_calibrator_finds_7hz_tremor() {
  TremorCalibrator cal;
  run_calibration(7.2f, 1.5f, 5.0f, 0.5f, cal);
  TEST_ASSERT_TRUE(cal.status() == TremorCalibrator::Status::Done);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 7.2f, cal.result().f0_hz);
}

static void test_calibrator_rejects_no_tremor() {
  TremorCalibrator cal;
  run_calibration(5.0f, 0.0f, 0.0f, 0.5f, cal);
  TEST_ASSERT_TRUE(cal.status() == TremorCalibrator::Status::Failed);
  TEST_ASSERT_TRUE(cal.failReason() == TremorCalibrator::FailReason::NoTremorFound);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_bandpass_unity_gain_zero_phase_at_center);
  RUN_TEST(test_hp_plus_bp_rejects_voluntary_motion);
  RUN_TEST(test_biquad_time_domain_matches_response);
  RUN_TEST(test_calibrator_finds_5hz_tremor);
  RUN_TEST(test_calibrator_finds_7hz_tremor);
  RUN_TEST(test_calibrator_rejects_no_tremor);
  return UNITY_END();
}
