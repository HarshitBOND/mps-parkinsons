// Persistence interface. ESP32: NVS (Preferences) in lib/mps_hal. Sim/tests: MemoryStorage.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>

#include "GimbalKinematics.h"
#include "HeadId.h"
#include "TremorCalibrator.h"

namespace mps {

// ---- Validation of anything read back from flash -----------------------------------------
// NVS can hold garbage (older firmware with another struct layout, a half-written record,
// bit flips). Unchecked, a NaN or huge value goes straight into the motor setpoints.

inline bool validProfile(const TremorProfile& p) {
  uint8_t raw;  // read the bool's byte, not the bool: a stored 0x37 is not a valid bool
  std::memcpy(&raw, &p.valid, 1);
  if (raw != 1) return false;
  return std::isfinite(p.f0_hz) && p.f0_hz >= TremorCalibrator::kFmin && p.f0_hz <= TremorCalibrator::kFmax &&
         std::isfinite(p.bw_hz) && p.bw_hz > 0 && p.bw_hz <= TremorCalibrator::kFmax &&
         std::isfinite(p.amp_rad) && p.amp_rad >= 0 && p.amp_rad < 1.0f &&
         std::isfinite(p.voluntary_ratio) && finite3(p.axis_weight);
}

// Posed home angles: finite, within +/-180 deg, and far enough from gimbal lock for this head.
inline bool validPose(const Vec3& q, float joint_limit_rad) {
  if (!finite3(q)) return false;
  for (int i = 0; i < 3; ++i)
    if (std::fabs(q[i]) > kPi + 1e-3f) return false;
  return !GimbalKinematics::poseTooCloseToLock(q, joint_limit_rad);
}

// Encoder shaft angles at joint zero. SimpleFOC reports single-turn absolute angles at boot,
// so anything beyond a few turns is corrupt.
inline bool validJointZero(const Vec3& z) {
  if (!finite3(z)) return false;
  for (int i = 0; i < 3; ++i)
    if (std::fabs(z[i]) > 8 * kPi) return false;
  return true;
}

class Storage {
 public:
  virtual ~Storage() = default;
  virtual bool loadProfile(TremorProfile& out) = 0;
  virtual void saveProfile(const TremorProfile& p) = 0;
  // User-posed joint angles, remembered per head type.
  virtual bool loadPose(HeadType head, Vec3& q_home) = 0;
  virtual void savePose(HeadType head, const Vec3& q_home) = 0;
  // Encoder reading (rad) of each joint when the gimbal is in its mechanical zero.
  virtual bool loadJointZero(Vec3& zero) = 0;
  virtual void saveJointZero(const Vec3& zero) = 0;
};

class MemoryStorage : public Storage {
 public:
  static constexpr int kMaxHeads = 16;
  bool loadProfile(TremorProfile& out) override { if (!has_profile_) return false; out = profile_; return true; }
  void saveProfile(const TremorProfile& p) override { profile_ = p; has_profile_ = true; }
  bool loadPose(HeadType h, Vec3& q) override {
    int i = int(h); if (i >= kMaxHeads || !has_pose_[i]) return false; q = pose_[i]; return true;
  }
  void savePose(HeadType h, const Vec3& q) override {
    int i = int(h); if (i >= kMaxHeads) return; pose_[i] = q; has_pose_[i] = true;
  }
  bool loadJointZero(Vec3& z) override { if (!has_zero_) return false; z = zero_; return true; }
  void saveJointZero(const Vec3& z) override { zero_ = z; has_zero_ = true; }

 private:
  TremorProfile profile_;
  bool has_profile_ = false;
  Vec3 pose_[kMaxHeads];
  bool has_pose_[kMaxHeads] = {};
  Vec3 zero_;
  bool has_zero_ = false;
};

}  // namespace mps
