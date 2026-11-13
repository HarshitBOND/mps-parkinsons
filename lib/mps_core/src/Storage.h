// Persistence interface. ESP32: NVS (Preferences) in lib/mps_hal. Sim/tests: MemoryStorage.
#pragma once
#include "HeadId.h"
#include "TremorCalibrator.h"

namespace mps {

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
