// Small 3D math helpers (no Arduino, no heap). SI units: rad, rad/s, m, s.
#pragma once
#include <cmath>

namespace mps {

constexpr float kPi = 3.14159265358979f;
constexpr float kDeg = kPi / 180.0f;

struct Vec3 {
  float x = 0, y = 0, z = 0;
  Vec3() = default;
  Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
  float& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
  float operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
  Vec3 operator-() const { return {-x, -y, -z}; }
  float dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  Vec3 cross(const Vec3& o) const {
    return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
  }
  float norm() const { return std::sqrt(dot(*this)); }
  Vec3 normalized() const {
    float n = norm();
    return n > 1e-9f ? (*this) * (1.0f / n) : Vec3{};
  }
};

// Row-major 3x3 rotation matrix.
struct Mat3 {
  float m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

  static Mat3 identity() { return Mat3{}; }
  static Mat3 rotX(float a) {
    Mat3 r; float c = std::cos(a), s = std::sin(a);
    r.m[1][1] = c; r.m[1][2] = -s; r.m[2][1] = s; r.m[2][2] = c;
    return r;
  }
  static Mat3 rotY(float a) {
    Mat3 r; float c = std::cos(a), s = std::sin(a);
    r.m[0][0] = c; r.m[0][2] = s; r.m[2][0] = -s; r.m[2][2] = c;
    return r;
  }
  static Mat3 rotZ(float a) {
    Mat3 r; float c = std::cos(a), s = std::sin(a);
    r.m[0][0] = c; r.m[0][1] = -s; r.m[1][0] = s; r.m[1][1] = c;
    return r;
  }
  // Rodrigues: rotation by |v| around v/|v|.
  static Mat3 expMap(const Vec3& v) {
    float th = v.norm();
    if (th < 1e-9f) return Mat3{};
    Vec3 k = v * (1.0f / th);
    float c = std::cos(th), s = std::sin(th), t = 1 - c;
    Mat3 r;
    r.m[0][0] = c + k.x * k.x * t;       r.m[0][1] = k.x * k.y * t - k.z * s; r.m[0][2] = k.x * k.z * t + k.y * s;
    r.m[1][0] = k.y * k.x * t + k.z * s; r.m[1][1] = c + k.y * k.y * t;       r.m[1][2] = k.y * k.z * t - k.x * s;
    r.m[2][0] = k.z * k.x * t - k.y * s; r.m[2][1] = k.z * k.y * t + k.x * s; r.m[2][2] = c + k.z * k.z * t;
    return r;
  }
  // Smallest rotation taking unit vector a onto unit vector b.
  static Mat3 fromTo(const Vec3& a, const Vec3& b) {
    Vec3 axis = a.cross(b);
    float s = axis.norm();
    float c = a.dot(b);
    if (s < 1e-9f) return Mat3{};  // parallel (anti-parallel ignored: never happens in our small-correction use)
    return expMap(axis * (std::atan2(s, c) / s));
  }

  Mat3 operator*(const Mat3& o) const {
    Mat3 r;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        r.m[i][j] = m[i][0] * o.m[0][j] + m[i][1] * o.m[1][j] + m[i][2] * o.m[2][j];
    return r;
  }
  Vec3 operator*(const Vec3& v) const {
    return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
  }
  Mat3 transposed() const {
    Mat3 r;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) r.m[i][j] = m[j][i];
    return r;
  }
};

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

inline bool finite3(const Vec3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

// Wrap angle a to the representation closest to ref. O(1): std::remainder instead of a while
// loop, which would spin for ~1e30 iterations on a corrupted (huge) value. NaN in -> NaN out.
inline float wrapNear(float a, float ref) {
  return ref + std::remainder(a - ref, 2 * kPi);
}

}  // namespace mps
