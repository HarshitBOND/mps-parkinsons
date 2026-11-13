// Tremor cancellation around a user-posed home position.
//
//   gyro (handle frame, rad/s)
//     -> high-pass  (removes slow voluntary motion and gyro bias)
//     -> band-pass at the user's f0 (gain 1, phase 0 at f0)
//     -> leaky integrator (rate -> angle)          = tremor rotation vector d (handle frame)
//   target head orientation in handle frame  T = Exp(-gain*d) * FK(q_home) [* level correction]
//   joint command q = IK(T), clamped to q_home +/- joint limit
//
// Voluntary motion (< ~2 Hz) is NOT cancelled, so the spoon still follows the hand to the mouth.
#pragma once
#include "Biquad.h"
#include "GimbalKinematics.h"
#include "HeadId.h"
#include "TremorCalibrator.h"

namespace mps {

struct StabilizerConfig {
  float hp_hz = 1.5f;        // voluntary-motion cut
  float q_min = 0.6f;        // band-pass Q limits (Q = f0 / bw)
  float q_max = 1.2f;
  float leak_tau_s = 1.0f;   // integrator leak
  float level_lp_hz = 0.8f;  // level-hold only follows slow tilts
  float ramp_s = 0.5f;       // soft start of the cancellation gain
};

class Stabilizer {
 public:
  void configure(float fs_hz, const TremorProfile& profile, const HeadParams& head,
                 const StabilizerConfig& cfg = StabilizerConfig{});
  // q_home: posed joint angles. up_body: gravity "up" in handle frame at the moment of start.
  void start(const Vec3& q_home, const Vec3& up_body);
  // Call every control tick. Returns joint setpoints (rad).
  Vec3 update(const Vec3& gyro_body, const Vec3& up_body, float dt);

  const Vec3& tremorEstimate() const { return tremor_; }
  bool gimbalLockWarning() const { return lock_warn_; }
  bool saturated() const { return saturated_; }

 private:
  StabilizerConfig cfg_;
  HeadParams head_;
  float fs_ = 1000;
  Biquad hp_[3], bp_[3], lp_up_[3];
  LeakyIntegrator integ_[3];
  Vec3 q_home_, q_prev_, up_head_home_, tremor_;
  float ramp_ = 0;
  bool lock_warn_ = false, saturated_ = false;
};

}  // namespace mps
