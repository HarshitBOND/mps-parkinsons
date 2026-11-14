// Storage on the ESP32's NVS flash (survives power-off and firmware updates).
#pragma once
#include <Preferences.h>

#include <cmath>

#include "Storage.h"

class NvsStorage : public mps::Storage {
 public:
  void begin() { prefs_.begin("mps", false); }
  // Every load is validated (mps::valid*): flash can hold garbage, see Storage.h.
  bool loadProfile(mps::TremorProfile& out) override {
    mps::TremorProfile p;
    if (prefs_.getBytes("profile", &p, sizeof p) != sizeof p || !mps::validProfile(p)) return false;
    out = p;
    return true;
  }
  void saveProfile(const mps::TremorProfile& p) override { prefs_.putBytes("profile", &p, sizeof p); }
  bool loadPose(mps::HeadType h, mps::Vec3& q) override {
    return prefs_.getBytes(key("pose", h), &q, sizeof q) == sizeof q;
  }
  void savePose(mps::HeadType h, const mps::Vec3& q) override { prefs_.putBytes(key("pose", h), &q, sizeof q); }
  bool loadJointZero(mps::Vec3& z) override {
    mps::Vec3 v;
    if (prefs_.getBytes("jzero", &v, sizeof v) != sizeof v || !mps::validJointZero(v)) return false;
    z = v;
    return true;
  }
  void saveJointZero(const mps::Vec3& z) override { prefs_.putBytes("jzero", &z, sizeof z); }

  // SimpleFOC alignment results, so the motors do not twitch through alignment at every boot.
  // Returns false when nothing valid is stored (dir == 0 is the "redo alignment" marker written
  // by the 'a' serial command), so the caller leaves direction UNKNOWN and SimpleFOC aligns fully.
  bool loadFocAlign(int motor, float& zero_elec, int& dir) {
    float v[2];
    if (prefs_.getBytes(key("foc", motor), v, sizeof v) != sizeof v) return false;
    if (!std::isfinite(v[0]) || std::fabs(v[0]) > 100.0f) return false;  // garbage or NOT_SET
    if (v[1] != 1.0f && v[1] != -1.0f) return false;                     // 0 = "redo alignment"
    zero_elec = v[0]; dir = int(v[1]);
    return true;
  }
  void saveFocAlign(int motor, float zero_elec, int dir) {
    float v[2] = {zero_elec, float(dir)};
    prefs_.putBytes(key("foc", motor), v, sizeof v);
  }
  // Serial 'r': forget the tremor profile and the per-head poses. The joint zero ('z') and the
  // FOC alignment are hardware calibration and are kept (prefs_.clear() used to wipe them too).
  void clearUserData() {
    if (prefs_.isKey("profile")) prefs_.remove("profile");
    for (int h = 0; h < mps::MemoryStorage::kMaxHeads; ++h)
      if (prefs_.isKey(key("pose", h))) prefs_.remove(key("pose", h));
  }

 private:
  template <typename T>
  const char* key(const char* base, T idx) {
    snprintf(buf_, sizeof buf_, "%s%d", base, int(idx));
    return buf_;
  }
  Preferences prefs_;
  char buf_[16];
};
