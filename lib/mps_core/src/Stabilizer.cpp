#include "Stabilizer.h"

namespace mps {

void Stabilizer::configure(float fs, const TremorProfile& p, const HeadParams& head,
                           const StabilizerConfig& cfg) {
  cfg_ = cfg;
  head_ = head;
  fs_ = fs;
  float bw = p.bw_hz > 0.05f ? p.bw_hz : 0.05f;
  float q = clampf(p.f0_hz / bw, cfg.q_min, cfg.q_max);
  for (int i = 0; i < 3; ++i) {
    hp_[i].design(Biquad::Type::HighPass, cfg.hp_hz, 0.7071f, fs);
    bp_[i].design(Biquad::Type::BandPass, p.f0_hz, q, fs);
    lp_up_[i].design(Biquad::Type::LowPass, cfg.level_lp_hz, 0.7071f, fs);
    integ_[i].setTimeConstant(cfg.leak_tau_s);
  }
}

void Stabilizer::start(const Vec3& q_home, const Vec3& up_body) {
  q_home_ = q_home;
  q_prev_ = q_home;
  up_head_home_ = (GimbalKinematics::forward(q_home).transposed() * up_body).normalized();
  tremor_ = Vec3{};
  ramp_ = 0;
  for (int i = 0; i < 3; ++i) {
    hp_[i].reset(); bp_[i].reset(); integ_[i].reset();
    // Pre-load the level low-pass with the current value to avoid a start-up jump.
    // Closed-form steady state: no loop, so this is safe inside the 1 kHz tick.
    lp_up_[i].reset();
    lp_up_[i].presetDc(up_body[i]);
  }
}

Vec3 Stabilizer::update(const Vec3& gyro, const Vec3& up_body, float dt) {
  for (int i = 0; i < 3; ++i) {
    float r = bp_[i].process(hp_[i].process(gyro[i]));
    tremor_[i] = integ_[i].process(r, dt);
  }
  if (cfg_.ramp_s > 0 && ramp_ < 1.0f) ramp_ = clampf(ramp_ + dt / cfg_.ramp_s, 0, 1);
  else ramp_ = 1.0f;
  float g = head_.cancel_gain * ramp_;

  Mat3 home = GimbalKinematics::forward(q_home_);
  Mat3 target = Mat3::expMap(tremor_ * -g) * home;

  if (head_.level_hold) {
    Vec3 up_lp{lp_up_[0].process(up_body.x), lp_up_[1].process(up_body.y), lp_up_[2].process(up_body.z)};
    Vec3 up_head_now = (home.transposed() * up_lp.normalized()).normalized();
    target = target * Mat3::fromTo(up_head_home_, up_head_now);
  }

  Vec3 q = GimbalKinematics::inverse(target, q_prev_);
  if (!finite3(q)) {
    // NaN/inf (bad IMU sample, corrupted state): never send it to the motors. Restart the
    // filters from rest and hold the posed angle.
    const bool up_ok = finite3(up_body);
    for (int i = 0; i < 3; ++i) {
      hp_[i].reset(); bp_[i].reset(); integ_[i].reset(); lp_up_[i].reset();
      if (up_ok) lp_up_[i].presetDc(up_body[i]);
    }
    tremor_ = Vec3{};
    q = q_home_;
  }
  Vec3 qc = GimbalKinematics::clampAround(q, q_home_, head_.joint_limit_rad);
  saturated_ = (qc.x != q.x) || (qc.y != q.y) || (qc.z != q.z);
  lock_warn_ = GimbalKinematics::nearGimbalLock(qc);
  q_prev_ = qc;
  return qc;
}

}  // namespace mps
