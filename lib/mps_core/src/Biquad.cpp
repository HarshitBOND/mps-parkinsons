#include "Biquad.h"

#include <cmath>

namespace mps {

void Biquad::design(Type t, float fc, float q, float fs) {
  const double w0 = 2.0 * 3.14159265358979 * fc / fs;
  const double cw = std::cos(w0), sw = std::sin(w0);
  const double alpha = sw / (2.0 * q);
  double b0, b1, b2, a0, a1, a2;
  switch (t) {
    case Type::LowPass:
      b0 = (1 - cw) / 2; b1 = 1 - cw; b2 = (1 - cw) / 2;
      break;
    case Type::HighPass:
      b0 = (1 + cw) / 2; b1 = -(1 + cw); b2 = (1 + cw) / 2;
      break;
    case Type::BandPass:
      b0 = alpha; b1 = 0; b2 = -alpha;
      break;
    case Type::Notch:
    default:
      b0 = 1; b1 = -2 * cw; b2 = 1;
      break;
  }
  a0 = 1 + alpha; a1 = -2 * cw; a2 = 1 - alpha;
  b0_ = float(b0 / a0); b1_ = float(b1 / a0); b2_ = float(b2 / a0);
  a1_ = float(a1 / a0); a2_ = float(a2 / a0);
  reset();
}

void Biquad::response(float f, float fs, float& mag, float& phase) const {
  const double w = 2.0 * 3.14159265358979 * f / fs;
  // H(e^jw) = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2)
  const double c1 = std::cos(w), s1 = -std::sin(w), c2 = std::cos(2 * w), s2 = -std::sin(2 * w);
  const double nr = b0_ + b1_ * c1 + b2_ * c2, ni = b1_ * s1 + b2_ * s2;
  const double dr = 1 + a1_ * c1 + a2_ * c2, di = a1_ * s1 + a2_ * s2;
  const double den = dr * dr + di * di;
  const double hr = (nr * dr + ni * di) / den, hi = (ni * dr - nr * di) / den;
  mag = float(std::sqrt(hr * hr + hi * hi));
  phase = float(std::atan2(hi, hr));
}

}  // namespace mps
