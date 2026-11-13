// 2nd-order IIR section (RBJ cookbook), Direct Form II Transposed.
// Portable replacement for esp-dsp's dsps_biquad_f32 so the same code runs in the simulator.
#pragma once

namespace mps {

class Biquad {
 public:
  enum class Type { LowPass, HighPass, BandPass, Notch };

  Biquad() = default;
  Biquad(Type t, float fc_hz, float q, float fs_hz) { design(t, fc_hz, q, fs_hz); }

  // BandPass uses the constant 0 dB peak-gain form: gain 1 and phase 0 at fc.
  void design(Type t, float fc_hz, float q, float fs_hz);
  void reset() { z1_ = z2_ = 0; }
  // Put the filter in the steady state for a constant input x (what process(x) would settle to
  // after a long run of identical samples), in O(1) instead of thousands of process() calls.
  void presetDc(float x) {
    // Double precision: for a 0.8 Hz low-pass at 1 kHz, 1 + a1 + a2 is ~1e-5, so float cancels badly.
    const double y = (double(b0_) + b1_ + b2_) / (1.0 + double(a1_) + a2_) * x;
    z2_ = float(b2_ * double(x) - a2_ * y);
    z1_ = float(b1_ * double(x) - a1_ * y + z2_);
  }
  float process(float x) {
    float y = b0_ * x + z1_;
    z1_ = b1_ * x - a1_ * y + z2_;
    z2_ = b2_ * x - a2_ * y;
    return y;
  }
  // Complex response magnitude/phase at f (for tests and tuning).
  void response(float f_hz, float fs_hz, float& mag, float& phase_rad) const;

 private:
  float b0_ = 1, b1_ = 0, b2_ = 0, a1_ = 0, a2_ = 0;
  float z1_ = 0, z2_ = 0;
};

// y += (x - leak*y)*dt : integrator with a slow leak so gyro bias/drift cannot wind it up.
class LeakyIntegrator {
 public:
  void setTimeConstant(float tau_s) { leak_ = tau_s > 0 ? 1.0f / tau_s : 0.0f; }
  void reset() { y_ = 0; }
  float process(float x, float dt) {
    y_ += (x - leak_ * y_) * dt;
    return y_;
  }
  float value() const { return y_; }

 private:
  float leak_ = 1.0f;
  float y_ = 0;
};

}  // namespace mps
