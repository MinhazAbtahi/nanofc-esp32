// Header-only 3-vector / quaternion math used by estimation, control and tests.
// Pure C++ (no Arduino), float-only (no double) — target has no FPU.
#pragma once

#include <stdint.h>
#include <math.h>

namespace fc {

constexpr float PI_F = 3.14159265f;
constexpr float DEG2RAD = PI_F / 180.0f;
constexpr float RAD2DEG = 180.0f / PI_F;

struct Vec3 {
    float x = 0, y = 0, z = 0;

    Vec3() {}
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }

    float dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
    float len() const { return sqrtf(x * x + y * y + z * z); }
    Vec3 normalized() const {
        float l = len();
        return (l > 1e-9f) ? Vec3{x / l, y / l, z / l} : Vec3{0, 0, 0};
    }
    void zero() { x = y = z = 0; }
};

struct Quat {
    float w = 1, x = 0, y = 0, z = 0;

    Quat() {}
    Quat(float w_, float x_, float y_, float z_) : w(w_), x(x_), y(y_), z(z_) {}

    Quat operator*(const Quat& o) const {
        return {w * o.w - x * o.x - y * o.y - z * o.z,
                w * o.x + x * o.w + y * o.z - z * o.y,
                w * o.y - x * o.z + y * o.w + z * o.x,
                w * o.z + x * o.y - y * o.x + z * o.w};
    }
    Quat conj() const { return {w, -x, -y, -z}; }
    Quat normalized() const {
        float l = sqrtf(w * w + x * x + y * y + z * z);
        return (l > 1e-9f) ? Quat{w / l, x / l, y / l, z / l} : Quat{1, 0, 0, 0};
    }
    void normalize() { *this = normalized(); }
};

inline Quat quatFromAxisAngle(const Vec3& axisUnit, float rad) {
    float h = rad * 0.5f, s = sinf(h);
    return {cosf(h), axisUnit.x * s, axisUnit.y * s, axisUnit.z * s};
}

// Rotation vector (axis*angle) -> quaternion; exact for any angle.
inline Quat quatFromRotVec(const Vec3& rv) {
    float a = rv.len();
    if (a < 1e-10f) return {1, rv.x * 0.5f, rv.y * 0.5f, rv.z * 0.5f};  // small-angle
    return quatFromAxisAngle(rv * (1.0f / a), a);
}

// Rotate v from body frame into world frame (q is body->world).
inline Vec3 quatRotate(const Quat& q, const Vec3& v) {
    // v' = q * v * q*  (optimized form)
    Vec3 u{q.x, q.y, q.z};
    Vec3 t = u.cross(v) * 2.0f;
    return v + t * q.w + u.cross(t);
}

// Rotate v from world into body frame.
inline Vec3 quatRotateInv(const Quat& q, const Vec3& v) {
    return quatRotate(q.conj(), v);
}

// Euler angles (roll about X, pitch about Y, yaw about Z), NED convention.
// Order matches quatFromEuler: q = qz(yaw) * qy(pitch) * qx(roll).
inline Quat quatFromEuler(float roll, float pitch, float yaw) {
    float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    float cy = cosf(yaw * 0.5f), sy = sinf(yaw * 0.5f);
    return {cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy};
}

inline void quatToEuler(const Quat& q, float& roll, float& pitch, float& yaw) {
    roll = atan2f(2.0f * (q.w * q.x + q.y * q.z), 1.0f - 2.0f * (q.x * q.x + q.y * q.y));
    float s = 2.0f * (q.w * q.y - q.z * q.x);
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    pitch = asinf(s);
    yaw = atan2f(2.0f * (q.w * q.z + q.x * q.y), 1.0f - 2.0f * (q.y * q.y + q.z * q.z));
}

// Wrap angle to (-pi, pi].
inline float wrapPi(float a) {
    a = fmodf(a + PI_F, 2.0f * PI_F);
    if (a <= 0) a += 2.0f * PI_F;
    return a - PI_F;
}

inline float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

}  // namespace fc
