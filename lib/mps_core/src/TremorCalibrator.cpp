#include "TremorCalibrator.h"

#include <algorithm>
#include <cmath>

namespace mps {

void TremorCalibrator::start(float fs_in, float duration_s) {
  decim_ = int(fs_in / kFsDecim + 0.5f);
  if (decim_ < 1) decim_ = 1;
  decim_count_ = 0;
  acc_ = Vec3{};
  n_ = 0;
  n_target_ = long(duration_s * kFsDecim);
  for (int a = 0; a < 3; ++a) {
    for (int b = 0; b < kBins; ++b) {
      float f = kFmin + b * kFstep;
      bank_[a][b] = Goertzel{2.0f * std::cos(2 * kPi * f / kFsDecim), 0, 0};
    }
    for (int b = 0; b < kLowBins; ++b) {
      float f = kLowMin + kLowStep * b;
      low_[a][b] = Goertzel{2.0f * std::cos(2 * kPi * f / kFsDecim), 0, 0};
    }
  }
  fail_ = FailReason::None;
  result_ = TremorProfile::defaults();
  status_ = Status::Running;
}

void TremorCalibrator::feed(const Vec3& g) {
  if (status_ != Status::Running) return;
  acc_ = acc_ + g;
  if (++decim_count_ < decim_) return;
  Vec3 x = acc_ * (1.0f / decim_);  // boxcar average = simple anti-alias for < 12 Hz
  acc_ = Vec3{};
  decim_count_ = 0;
  for (int a = 0; a < 3; ++a) {
    for (int b = 0; b < kBins; ++b) bank_[a][b].push(x[a]);
    for (int b = 0; b < kLowBins; ++b) low_[a][b].push(x[a]);
  }
  if (++n_ >= n_target_) finish();
}

float TremorCalibrator::progress() const {
  if (status_ == Status::Done || status_ == Status::Failed) return 1.0f;
  return n_target_ > 0 ? float(n_) / float(n_target_) : 0.0f;
}

void TremorCalibrator::finish() {
  // Sum rate-power over axes; keep per-axis power at the peak.
  float spec[kBins];
  int peak = 0;
  for (int b = 0; b < kBins; ++b) {
    spec[b] = bank_[0][b].power() + bank_[1][b].power() + bank_[2][b].power();
    if (spec[b] > spec[peak]) peak = b;
  }
  float mean = 0;
  for (int b = 0; b < kBins; ++b) mean += spec[b];
  mean /= kBins;

  // Half-power bandwidth around the peak.
  int lo = peak, hi = peak;
  while (lo > 0 && spec[lo - 1] > 0.5f * spec[peak]) --lo;
  while (hi < kBins - 1 && spec[hi + 1] > 0.5f * spec[peak]) ++hi;

  // Parabolic interpolation for sub-bin peak frequency.
  float f0 = kFmin + peak * kFstep;
  if (peak > 0 && peak < kBins - 1) {
    float y0 = spec[peak - 1], y1 = spec[peak], y2 = spec[peak + 1];
    float d = (y0 - 2 * y1 + y2);
    if (std::fabs(d) > 1e-12f) f0 += clampf(0.5f * (y0 - y2) / d, -0.5f, 0.5f) * kFstep;
  }

  // Amplitude from the band ENERGY around the peak, not from the peak bin. The peak bin scallops
  // (a tone between two bins reads up to 36 % low) and a frequency that wanders during the window
  // is spread over many bins. Parseval, with bins dF apart and independent DFT bins fs/N apart:
  //   rate_amp^2 = 4 * dF * sum(P_bin - noise_floor) / (N * fs)
  // The noise floor is the per-axis median bin power (the tremor occupies few of the bins).
  const int half = int(kBandHalfHz / kFstep + 0.5f);
  const int b0 = peak - half < 0 ? 0 : peak - half;
  const int b1 = peak + half > kBins - 1 ? kBins - 1 : peak + half;
  float best_axis_p = 0;
  Vec3 w;
  for (int a = 0; a < 3; ++a) {
    float p[kBins];
    for (int b = 0; b < kBins; ++b) p[b] = bank_[a][b].power();
    std::nth_element(p, p + kBins / 2, p + kBins);
    const float floor_p = p[kBins / 2];
    float sum = 0;
    for (int b = b0; b <= b1; ++b) {
      float e = bank_[a][b].power() - floor_p;
      if (e > 0) sum += e;
    }
    w[a] = sum;
    if (sum > best_axis_p) best_axis_p = sum;
  }
  float rate_amp = std::sqrt(4.0f * kFstep * best_axis_p / (float(n_) * kFsDecim));
  float amp = rate_amp / (2 * kPi * f0);
  for (int a = 0; a < 3; ++a) w[a] = best_axis_p > 0 ? std::sqrt(w[a] / best_axis_p) : 1.0f;

  float low_p = 0, band_p = 0;
  for (int a = 0; a < 3; ++a) {
    for (int b = 0; b < kLowBins; ++b) {
      // compare angle power, not rate power: divide by w^2
      float f = kLowMin + kLowStep * b;
      low_p += low_[a][b].power() / (f * f) * kLowStep;
    }
  }
  for (int b = lo; b <= hi; ++b) {
    float f = kFmin + b * kFstep;
    band_p += spec[b] / (f * f) * kFstep;
  }

  result_.f0_hz = f0;
  result_.bw_hz = (hi - lo + 1) * kFstep;
  result_.amp_rad = amp;
  result_.axis_weight = w;
  result_.voluntary_ratio = band_p > 0 ? low_p / band_p : 1e9f;

  // Quality gates.
  const float kMinAmp = 0.2f * kDeg;  // below this there is nothing worth cancelling
  if (spec[peak] < 4.0f * mean || amp < kMinAmp) {
    fail_ = FailReason::NoTremorFound;
    status_ = Status::Failed;
    return;
  }
  if (result_.voluntary_ratio > 50.0f) {  // user was walking around / waving the device
    fail_ = FailReason::TooMuchMovement;
    status_ = Status::Failed;
    return;
  }
  result_.valid = true;
  status_ = Status::Done;
}

}  // namespace mps
