// Mahony complementary filter: gyro (rad/s) + accel (any unit) -> handle orientation in world.
// World frame: z up. Only used for gravity direction (level-hold) and telemetry;
// tremor cancellation itself works on the body-frame gyro and does not need yaw.
#pragma once
#include "Math3D.h"

namespace mps {

class OrientationFilter {
 public:
  void setGains(float kp, float ki) { kp_ = kp; ki_ = ki; }
  void reset() { q0_ = 1; q1_ = q2_ = q3_ = 0; ix_ = iy_ = iz_ = 0; }
  void update(const Vec3& gyro, const Vec3& accel, float dt);

  // Rotation handle->world.
  Mat3 rotation() const;
  // Unit "up" vector expressed in the handle frame.
  Vec3 upInBody() const;

 private:
  float q0_ = 1, q1_ = 0, q2_ = 0, q3_ = 0;
  float ix_ = 0, iy_ = 0, iz_ = 0;
  float kp_ = 1.0f, ki_ = 0.0f;
};

}  // namespace mps
