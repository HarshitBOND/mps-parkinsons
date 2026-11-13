#include "OrientationFilter.h"

#include <cmath>

namespace mps {

void OrientationFilter::update(const Vec3& g, const Vec3& a, float dt) {
  float gx = g.x, gy = g.y, gz = g.z;
  float an = a.norm();
  if (an > 1e-6f) {
    float ax = a.x / an, ay = a.y / an, az = a.z / an;
    // Estimated up direction in body frame.
    float vx = 2 * (q1_ * q3_ - q0_ * q2_);
    float vy = 2 * (q0_ * q1_ + q2_ * q3_);
    float vz = q0_ * q0_ - q1_ * q1_ - q2_ * q2_ + q3_ * q3_;
    float ex = ay * vz - az * vy, ey = az * vx - ax * vz, ez = ax * vy - ay * vx;
    if (ki_ > 0) { ix_ += ki_ * ex * dt; iy_ += ki_ * ey * dt; iz_ += ki_ * ez * dt; }
    gx += kp_ * ex + ix_; gy += kp_ * ey + iy_; gz += kp_ * ez + iz_;
  }
  float hd = 0.5f * dt;
  float qa = q0_, qb = q1_, qc = q2_;
  q0_ += (-qb * gx - qc * gy - q3_ * gz) * hd;
  q1_ += (qa * gx + qc * gz - q3_ * gy) * hd;
  q2_ += (qa * gy - qb * gz + q3_ * gx) * hd;
  q3_ += (qa * gz + qb * gy - qc * gx) * hd;
  float n = std::sqrt(q0_ * q0_ + q1_ * q1_ + q2_ * q2_ + q3_ * q3_);
  q0_ /= n; q1_ /= n; q2_ /= n; q3_ /= n;
}

Mat3 OrientationFilter::rotation() const {
  Mat3 r;
  float w = q0_, x = q1_, y = q2_, z = q3_;
  r.m[0][0] = 1 - 2 * (y * y + z * z); r.m[0][1] = 2 * (x * y - w * z);     r.m[0][2] = 2 * (x * z + w * y);
  r.m[1][0] = 2 * (x * y + w * z);     r.m[1][1] = 1 - 2 * (x * x + z * z); r.m[1][2] = 2 * (y * z - w * x);
  r.m[2][0] = 2 * (x * z - w * y);     r.m[2][1] = 2 * (y * z + w * x);     r.m[2][2] = 1 - 2 * (x * x + y * y);
  return r;
}

Vec3 OrientationFilter::upInBody() const {
  Mat3 r = rotation();
  return {r.m[2][0], r.m[2][1], r.m[2][2]};  // R^T * (0,0,1)
}

}  // namespace mps
