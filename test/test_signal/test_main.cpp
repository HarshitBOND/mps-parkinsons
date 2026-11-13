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

static void test_hp_lead_offsets_motor_lag() {
  // Documents the phase budget in Stabilizer.h: the 1.5 Hz high-pass leads by ~25 deg at 5 Hz,
  // which roughly cancels the ~20 deg lag of the 25 Hz motor loop (zeta 0.8) + 1 ms delay.
  Biquad hp(Biquad::Type::HighPass, 1.5f, 0.7071f, 1000.0f);
  Biquad bp(Biquad::Type::BandPass, 5.0f, 1.0f, 1000.0f);
  float m1, p1, m2, p2;
  hp.response(5.0f, 1000.0f, m1, p1);
  bp.response(5.0f, 1000.0f, m2, p2);
  float lead_deg = (p1 + p2) / kDeg;
  TEST_ASSERT_FLOAT_WITHIN(5.0f, 25.0f, lead_deg);
  const float wn = 2 * kPi * 25.0f, zeta = 0.8f, w = 2 * kPi * 5.0f;
  float motor_lag_deg = (std::atan2(2 * zeta * wn * w, wn * wn - w * w) + w * 0.001f) / kDeg;
  TEST_ASSERT_FLOAT_WITHIN(8.0f, 0.0f, lead_deg - motor_lag_deg);  // net phase error stays small
}

static void test_presetDc_has_no_startup_transient() {
  // The level-hold low-pass is preloaded with the current "up" vector; it must then sit still
  // for a constant input instead of ramping up from 0 (which would make the cup lurch at start).
  Biquad cold(Biquad::Type::LowPass, 0.8f, 0.7071f, 1000.0f);
  Biquad warm = cold;
  warm.presetDc(0.7f);
  float cold_first = cold.process(0.7f);
  float warm_min = 1e9f, warm_max = -1e9f;
  for (int i = 0; i < 3000; ++i) {
    float y = warm.process(0.7f);
    warm_min = std::fmin(warm_min, y);
    warm_max = std::fmax(warm_max, y);
  }
  TEST_ASSERT_TRUE(cold_first < 0.01f);                  // un-preset filter starts near 0
  TEST_ASSERT_FLOAT_WITHIN(0.005f, 0.7f, warm_min);      // preset filter starts at the input
  TEST_ASSERT_FLOAT_WITHIN(0.005f, 0.7f, warm_max);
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

static void test_calibrator_amplitude_survives_frequency_drift() {
  // Tremor wanders +/-0.3 Hz during the 25 s window (as in the simulator). The single peak bin
  // used to read ~40 % of the true 3 deg; band integration must stay near it.
  TremorCalibrator cal;
  cal.start(1000.0f, 25.0f);
  float phase = 0;
  for (int n = 0; cal.status() == TremorCalibrator::Status::Running; ++n) {
    float t = n / 1000.0f;
    float f = 5.0f + 0.3f * std::sin(2 * kPi * 0.05f * t + 1.0f);
    phase += 2 * kPi * f / 1000.0f;
    cal.feed(Vec3{3.0f * kDeg * 2 * kPi * f * std::cos(phase), 0, 0});
  }
  TEST_ASSERT_TRUE(cal.status() == TremorCalibrator::Status::Done);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 5.0f, cal.result().f0_hz);
  TEST_ASSERT_FLOAT_WITHIN(0.8f * kDeg, 3.0f * kDeg, cal.result().amp_rad);
}

static void test_calibrator_amplitude_is_independent_of_bin_alignment() {
  // A steady tone used to read 0.8 deg instead of 3 deg when it fell between two Goertzel bins.
  for (float f : {4.93f, 5.0f, 5.03f, 5.07f, 6.61f}) {
    TremorCalibrator cal;
    run_calibration(f, 3.0f, 0.0f, 0.5f, cal);
    TEST_ASSERT_TRUE(cal.status() == TremorCalibrator::Status::Done);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, f, cal.result().f0_hz);
    TEST_ASSERT_FLOAT_WITHIN(0.5f * kDeg, 3.0f * kDeg, cal.result().amp_rad);
  }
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
  RUN_TEST(test_hp_lead_offsets_motor_lag);
  RUN_TEST(test_presetDc_has_no_startup_transient);
  RUN_TEST(test_calibrator_finds_5hz_tremor);
  RUN_TEST(test_calibrator_finds_7hz_tremor);
  RUN_TEST(test_calibrator_amplitude_survives_frequency_drift);
  RUN_TEST(test_calibrator_amplitude_is_independent_of_bin_alignment);
  RUN_TEST(test_calibrator_rejects_no_tremor);
  return UNITY_END();
}
