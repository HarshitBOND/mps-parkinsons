// Storage on the ESP32's NVS flash (survives power-off and firmware updates).
#pragma once
#include <Preferences.h>

#include "Storage.h"

class NvsStorage : public mps::Storage {
 public:
  void begin() { prefs_.begin("mps", false); }
  bool loadProfile(mps::TremorProfile& out) override {
    return prefs_.getBytes("profile", &out, sizeof out) == sizeof out && out.valid;
  }
  void saveProfile(const mps::TremorProfile& p) override { prefs_.putBytes("profile", &p, sizeof p); }
  bool loadPose(mps::HeadType h, mps::Vec3& q) override {
    return prefs_.getBytes(key("pose", h), &q, sizeof q) == sizeof q;
  }
  void savePose(mps::HeadType h, const mps::Vec3& q) override { prefs_.putBytes(key("pose", h), &q, sizeof q); }
  bool loadJointZero(mps::Vec3& z) override { return prefs_.getBytes("jzero", &z, sizeof z) == sizeof z; }
  void saveJointZero(const mps::Vec3& z) override { prefs_.putBytes("jzero", &z, sizeof z); }

  // SimpleFOC alignment results, so the motors do not twitch through alignment at every boot.
  // Returns false when nothing valid is stored (dir == 0 is the "redo alignment" marker written
  // by the 'a' serial command), so the caller leaves direction UNKNOWN and SimpleFOC aligns fully.
  bool loadFocAlign(int motor, float& zero_elec, int& dir) {
    float v[2];
    if (prefs_.getBytes(key("foc", motor), v, sizeof v) != sizeof v) return false;
    if (int(v[1]) == 0) return false;
    zero_elec = v[0]; dir = int(v[1]);
    return true;
  }
  void saveFocAlign(int motor, float zero_elec, int dir) {
    float v[2] = {zero_elec, float(dir)};
    prefs_.putBytes(key("foc", motor), v, sizeof v);
  }
  void clearAll() { prefs_.clear(); }

 private:
  template <typename T>
  const char* key(const char* base, T idx) {
    snprintf(buf_, sizeof buf_, "%s%d", base, int(idx));
    return buf_;
  }
  Preferences prefs_;
  char buf_[16];
};
