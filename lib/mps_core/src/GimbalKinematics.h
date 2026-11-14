// 3-axis gimbal chain between handle and head.
//   joint 1 (q1): roll  about handle x (along the handle)
//   joint 2 (q2): pitch about y        (MIDDLE joint: keep it away from +/-90 deg)
//   joint 3 (q3): yaw   about z        (head mount; the cup's 90 deg bend lives here)
// R_head_in_handle = Rx(q1) * Ry(q2) * Rz(q3)
//
// The user may pose the head anywhere (POSE mode). Because the axes of joints 2 and 3 move
// with joint 1, a handle roll at q3 = 90 deg needs a different motor mix than at q3 = 0.
// That is why stabilisation goes through IK instead of "IMU axis i -> motor i".
#pragma once
#include "Math3D.h"

namespace mps {

class GimbalKinematics {
 public:
  static Mat3 forward(const Vec3& q) {
    return Mat3::rotX(q.x) * Mat3::rotY(q.y) * Mat3::rotZ(q.z);
  }
  // Inverse kinematics. Every orientation has TWO joint solutions (besides 2*pi wraps):
  //   (q1, q2, q3)  and  (q1 + pi, pi - q2, q3 + pi).
  // asin() always returns |q2| <= 90 deg, so without the second one a target just past the lock
  // made joints 1 and 3 flip by 180 deg and slam into their clamps. Pick whichever solution
  // (each wrapped next to q_ref) is closest to q_ref.
  static Vec3 inverse(const Mat3& r, const Vec3& q_ref) {
    float s2 = clampf(r.m[0][2], -1.0f, 1.0f);
    float q2 = std::asin(s2);
    float q1, q3;
    if (std::fabs(std::cos(q2)) > 1e-4f) {
      q1 = std::atan2(-r.m[1][2], r.m[2][2]);
      q3 = std::atan2(-r.m[0][1], r.m[0][0]);
    } else {  // exactly locked: keep q1, solve q3 (both solutions coincide here)
      q1 = q_ref.x;
      q3 = std::atan2(r.m[1][0], r.m[1][1]) - (s2 > 0 ? q1 : -q1);
      return {wrapNear(q1, q_ref.x), wrapNear(q2, q_ref.y), wrapNear(q3, q_ref.z)};
    }
    const Vec3 a{wrapNear(q1, q_ref.x), wrapNear(q2, q_ref.y), wrapNear(q3, q_ref.z)};
    const Vec3 b{wrapNear(q1 + kPi, q_ref.x), wrapNear(kPi - q2, q_ref.y), wrapNear(q3 + kPi, q_ref.z)};
    const Vec3 da = a - q_ref, db = b - q_ref;
    return db.dot(db) < da.dot(da) ? b : a;
  }
  // cos(q2) close to zero -> joints 1 and 3 align, one rotation direction is lost.
  static bool nearGimbalLock(const Vec3& q, float margin_rad = kLockMargin) {
    return std::fabs(std::cos(q.y)) < std::sin(margin_rad);
  }
  // A pose is accepted only if the middle joint stays kLockMargin away from 90 deg even after
  // the stabiliser moves it by the head's full joint limit.
  static bool poseTooCloseToLock(const Vec3& q_home, float joint_limit_rad) {
    float m = kLockMargin + (joint_limit_rad > 0 ? joint_limit_rad : 0);
    if (m > 89.0f * kDeg) m = 89.0f * kDeg;
    return nearGimbalLock(q_home, m);
  }
  static constexpr float kLockMargin = 15.0f * kDeg;
  static Vec3 clampAround(const Vec3& q, const Vec3& home, float lim) {
    return {clampf(q.x, home.x - lim, home.x + lim),
            clampf(q.y, home.y - lim, home.y + lim),
            clampf(q.z, home.z - lim, home.z + lim)};
  }
};

}  // namespace mps
