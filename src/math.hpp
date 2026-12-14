// small double-precision vector, quaternion and 3x3 matrix helpers for the vehicle model.
// Frames follow ISO 8855: x forward, y left, z up (world and body alike).
#pragma once
#include <algorithm>
#include <cmath>

namespace cs {

constexpr double PI = 3.14159265358979323846;
constexpr double G = 9.80665;
constexpr double DEG = PI / 180.0;
constexpr double KMH = 1.0 / 3.6;                     // km/h -> m/s
constexpr double RPM = 2.0 * PI / 60.0;               // rpm -> rad/s

inline double sq(double x) { return x * x; }
inline double sgn(double x) { return x > 0.0 ? 1.0 : (x < 0.0 ? -1.0 : 0.0); }
inline double clampd(double x, double lo, double hi) { return std::min(std::max(x, lo), hi); }
inline double lerp(double a, double b, double t) { return a + (b - a) * t; }

struct vec3 {
    double x = 0, y = 0, z = 0;
    constexpr vec3() = default;
    constexpr vec3(double X, double Y, double Z) : x(X), y(Y), z(Z) {}
    vec3 operator+(const vec3 &o) const { return {x + o.x, y + o.y, z + o.z}; }
    vec3 operator-(const vec3 &o) const { return {x - o.x, y - o.y, z - o.z}; }
    vec3 operator-() const { return {-x, -y, -z}; }
    vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    vec3 operator/(double s) const { return {x / s, y / s, z / s}; }
    vec3 &operator+=(const vec3 &o) { x += o.x; y += o.y; z += o.z; return *this; }
    vec3 &operator-=(const vec3 &o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    vec3 &operator*=(double s) { x *= s; y *= s; z *= s; return *this; }
};
inline vec3 operator*(double s, const vec3 &v) { return v * s; }
inline double dot(const vec3 &a, const vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline vec3 cross(const vec3 &a, const vec3 &b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double len(const vec3 &v) { return std::sqrt(dot(v, v)); }
inline vec3 normalize(const vec3 &v) {
    double l = len(v);
    return l > 1e-12 ? v / l : vec3{0, 0, 0};
}

struct mat3 {
    double m[3][3]{};
    static mat3 identity() {
        mat3 r;
        r.m[0][0] = r.m[1][1] = r.m[2][2] = 1.0;
        return r;
    }
    vec3 operator*(const vec3 &v) const {
        return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z, m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
    }
    mat3 transposed() const {
        mat3 r;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) r.m[i][j] = m[j][i];
        return r;
    }
    vec3 col(int j) const { return {m[0][j], m[1][j], m[2][j]}; }
};

// unit quaternion: rotation from the body frame to the world frame
struct quat {
    double w = 1, x = 0, y = 0, z = 0;
    quat operator*(const quat &o) const {
        return {w * o.w - x * o.x - y * o.y - z * o.z, w * o.x + x * o.w + y * o.z - z * o.y,
                w * o.y - x * o.z + y * o.w + z * o.x, w * o.z + x * o.y - y * o.x + z * o.w};
    }
    void normalize() {
        double n = std::sqrt(w * w + x * x + y * y + z * z);
        w /= n; x /= n; y /= n; z /= n;
    }
    static quat axisAngle(const vec3 &axis, double a) {
        vec3 n = cs::normalize(axis);
        double s = std::sin(0.5 * a);
        return {std::cos(0.5 * a), n.x * s, n.y * s, n.z * s};
    }
    mat3 matrix() const {
        mat3 r;
        r.m[0][0] = 1 - 2 * (y * y + z * z); r.m[0][1] = 2 * (x * y - w * z);     r.m[0][2] = 2 * (x * z + w * y);
        r.m[1][0] = 2 * (x * y + w * z);     r.m[1][1] = 1 - 2 * (x * x + z * z); r.m[1][2] = 2 * (y * z - w * x);
        r.m[2][0] = 2 * (x * z - w * y);     r.m[2][1] = 2 * (y * z + w * x);     r.m[2][2] = 1 - 2 * (x * x + y * y);
        return r;
    }
    // integrate a body-frame angular velocity over dt (exact for constant omega)
    void integrateBody(const vec3 &omegaBody, double dt) {
        double a = len(omegaBody) * dt;
        if (a < 1e-15) return;
        *this = *this * axisAngle(omegaBody, a);
        normalize();
    }
    // yaw (about world z), pitch, roll (ZYX Tait-Bryan), radians
    void euler(double &roll, double &pitch, double &yaw) const {
        roll = std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
        pitch = std::asin(clampd(2 * (w * y - z * x), -1.0, 1.0));
        yaw = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
    }
};

}  // namespace cs
