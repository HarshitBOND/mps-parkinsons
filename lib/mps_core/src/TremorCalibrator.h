// Per-user tremor calibration.
// The user holds the device in their normal eating posture for ~25 s. We decimate the
// gyro to 100 Hz and run a bank of streaming Goertzel detectors from 2.5 to 12 Hz on each
// axis (no sample buffer needed). The strongest peak gives the tremor frequency f0,
// its half-power width gives the bandwidth, and its height gives the amplitude.
#pragma once
#include <cstdint>

#include "Math3D.h"

namespace mps {

struct TremorProfile {
  bool valid = false;
  float f0_hz = 5.0f;        // dominant tremor frequency
  float bw_hz = 2.0f;        // half-power bandwidth
  float amp_rad = 0.0f;      // angular amplitude at f0 (strongest axis)
  float voluntary_ratio = 0; // power < 2 Hz / power in tremor band (quality check)
  Vec3 axis_weight{1, 1, 1}; // relative tremor power per handle axis (0..1)

  // Default used when no calibration exists yet: typical Parkinson's rest tremor.
  static TremorProfile defaults() { TremorProfile p; p.valid = false; return p; }
};

class TremorCalibrator {
 public:
  static constexpr float kFsDecim = 100.0f;  // Hz after decimation
  // Bin spacing = 1 / 25 s: the frequency resolution of the default 25 s window. A coarser grid
  // (it used to be 0.1 Hz) steps over the 0.04 Hz-wide main lobe of a steady tone, and the
  // amplitude then reads up to 4x too low depending on where the tone falls between bins.
  static constexpr float kFmin = 2.5f, kFmax = 12.0f, kFstep = 0.04f;
  static constexpr int kBins = 239;          // = (kFmax - kFmin) / kFstep + 1, written out to avoid float rounding
  static_assert(kFmin + (kBins - 1) * kFstep > kFmax - 0.05f, "bins must reach kFmax");
  static constexpr float kBandHalfHz = 1.0f; // amplitude = band energy within +/- this of the peak
  static constexpr int kLowBins = 6;         // 0.5..1.75 Hz voluntary-band probes
  static constexpr float kLowMin = 0.5f, kLowStep = 0.25f;

  enum class Status { Idle, Running, Done, Failed };
  enum class FailReason { None, NoTremorFound, TooMuchMovement };

  // fs_in: control loop rate (e.g. 1000 Hz). duration_s: how long to record.
  void start(float fs_in, float duration_s = 25.0f);
  // Feed bias-corrected gyro (rad/s) every control tick.
  void feed(const Vec3& gyro);
  Status status() const { return status_; }
  FailReason failReason() const { return fail_; }
  float progress() const;  // 0..1
  const TremorProfile& result() const { return result_; }

 private:
  struct Goertzel {
    float coeff = 0, s1 = 0, s2 = 0;
    void push(float x) { float s = x + coeff * s1 - s2; s2 = s1; s1 = s; }
    float power() const { return s1 * s1 + s2 * s2 - coeff * s1 * s2; }
  };
  void finish();

  Status status_ = Status::Idle;
  FailReason fail_ = FailReason::None;
  TremorProfile result_;
  int decim_ = 10, decim_count_ = 0;
  Vec3 acc_;
  long n_ = 0, n_target_ = 0;
  Goertzel bank_[3][kBins];
  Goertzel low_[3][kLowBins];
};

}  // namespace mps
