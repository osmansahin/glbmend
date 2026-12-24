// Small dependency-free linear algebra used across the library.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace mk {

template <class T> struct Vec2 {
    T x{}, y{};
    Vec2() = default;
    Vec2(T a, T b) : x(a), y(b) {}
    Vec2 operator+(Vec2 o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(Vec2 o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(T s) const { return {x * s, y * s}; }
};

template <class T> struct Vec3 {
    T x{}, y{}, z{};
    Vec3() = default;
    Vec3(T a, T b, T c) : x(a), y(b), z(c) {}
    template <class U> explicit Vec3(const Vec3<U>& o) : x(T(o.x)), y(T(o.y)), z(T(o.z)) {}
    T& operator[](int i) { return (&x)[i]; }
    T operator[](int i) const { return (&x)[i]; }
    Vec3 operator+(Vec3 o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(Vec3 o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(Vec3 o) const { return {x * o.x, y * o.y, z * o.z}; }
    Vec3 operator*(T s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(T s) const { return {x / s, y / s, z / s}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3& operator+=(Vec3 o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(Vec3 o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    Vec3& operator*=(T s) { x *= s; y *= s; z *= s; return *this; }
};

template <class T> struct Vec4 {
    T x{}, y{}, z{}, w{};
    Vec4() = default;
    Vec4(T a, T b, T c, T d) : x(a), y(b), z(c), w(d) {}
    Vec4(Vec3<T> v, T d) : x(v.x), y(v.y), z(v.z), w(d) {}
    Vec3<T> xyz() const { return {x, y, z}; }
    Vec4 operator+(Vec4 o) const { return {x + o.x, y + o.y, z + o.z, w + o.w}; }
    Vec4 operator-(Vec4 o) const { return {x - o.x, y - o.y, z - o.z, w - o.w}; }
    Vec4 operator*(T s) const { return {x * s, y * s, z * s, w * s}; }
};

using V2 = Vec2<float>;
using V3 = Vec3<float>;
using V4 = Vec4<float>;
using D3 = Vec3<double>;

template <class T> inline T dot(Vec2<T> a, Vec2<T> b) { return a.x * b.x + a.y * b.y; }
template <class T> inline T dot(Vec3<T> a, Vec3<T> b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
template <class T> inline Vec3<T> cross(Vec3<T> a, Vec3<T> b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
template <class T> inline T length(Vec3<T> a) { return std::sqrt(dot(a, a)); }
template <class T> inline T length2(Vec3<T> a) { return dot(a, a); }
template <class T> inline Vec3<T> normalize(Vec3<T> a) {
    T l = length(a);
    return l > T(1e-20) ? a / l : Vec3<T>{0, 0, 0};
}
template <class T> inline Vec3<T> vmin(Vec3<T> a, Vec3<T> b) { return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)}; }
template <class T> inline Vec3<T> vmax(Vec3<T> a, Vec3<T> b) { return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)}; }
inline float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
inline float saturate(float v) { return clampf(v, 0.f, 1.f); }
template <class T> inline T lerp(T a, T b, float t) { return a + (b - a) * t; }
inline float smoothstep(float a, float b, float x) {
    float t = saturate((x - a) / (b - a));
    return t * t * (3 - 2 * t);
}

// Column-major 4x4 matrix, column vectors: p' = M * p.
struct Mat4 {
    double m[16]{};
    double& at(int r, int c) { return m[c * 4 + r]; }
    double at(int r, int c) const { return m[c * 4 + r]; }
    static Mat4 identity() {
        Mat4 r;
        for (int i = 0; i < 4; i++) r.at(i, i) = 1;
        return r;
    }
    Mat4 operator*(const Mat4& o) const {
        Mat4 r;
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++) {
                double s = 0;
                for (int k = 0; k < 4; k++) s += at(i, k) * o.at(k, j);
                r.at(i, j) = s;
            }
        return r;
    }
    V4 mul(V3 p, double w = 1) const {
        return {float(at(0, 0) * p.x + at(0, 1) * p.y + at(0, 2) * p.z + at(0, 3) * w),
                float(at(1, 0) * p.x + at(1, 1) * p.y + at(1, 2) * p.z + at(1, 3) * w),
                float(at(2, 0) * p.x + at(2, 1) * p.y + at(2, 2) * p.z + at(2, 3) * w),
                float(at(3, 0) * p.x + at(3, 1) * p.y + at(3, 2) * p.z + at(3, 3) * w)};
    }
};

inline Mat4 lookAt(D3 eye, D3 target, D3 up) {
    D3 f = normalize(target - eye), r = normalize(cross(f, up)), u = cross(r, f);
    Mat4 m = Mat4::identity();
    for (int i = 0; i < 3; i++) {
        m.at(0, i) = r[i];
        m.at(1, i) = u[i];
        m.at(2, i) = -f[i];
    }
    m.at(0, 3) = -dot(r, eye);
    m.at(1, 3) = -dot(u, eye);
    m.at(2, 3) = dot(f, eye);
    return m;
}
inline Mat4 perspective(double fovy, double aspect, double zn, double zf) {
    Mat4 m;
    double t = 1 / std::tan(fovy / 2);
    m.at(0, 0) = t / aspect;
    m.at(1, 1) = t;
    m.at(2, 2) = (zf + zn) / (zn - zf);
    m.at(2, 3) = 2 * zf * zn / (zn - zf);
    m.at(3, 2) = -1;
    return m;
}
inline Mat4 orthographic(double halfW, double halfH, double zn, double zf) {
    Mat4 m;
    m.at(0, 0) = 1 / halfW;
    m.at(1, 1) = 1 / halfH;
    m.at(2, 2) = 2 / (zn - zf);
    m.at(2, 3) = (zf + zn) / (zn - zf);
    m.at(3, 3) = 1;
    return m;
}

constexpr double kPi = 3.14159265358979323846;

// Solve a dense symmetric positive definite system in place (Cholesky). Returns false if singular.
inline bool solveSPD(std::vector<double>& A, std::vector<double>& b, int n) {
    for (int j = 0; j < n; j++) {
        double d = A[j * n + j];
        for (int k = 0; k < j; k++) d -= A[j * n + k] * A[j * n + k];
        if (d <= 1e-30) return false;
        d = std::sqrt(d);
        A[j * n + j] = d;
        for (int i = j + 1; i < n; i++) {
            double s = A[i * n + j];
            for (int k = 0; k < j; k++) s -= A[i * n + k] * A[j * n + k];
            A[i * n + j] = s / d;
        }
    }
    for (int i = 0; i < n; i++) {
        double s = b[i];
        for (int k = 0; k < i; k++) s -= A[i * n + k] * b[k];
        b[i] = s / A[i * n + i];
    }
    for (int i = n - 1; i >= 0; i--) {
        double s = b[i];
        for (int k = i + 1; k < n; k++) s -= A[k * n + i] * b[k];
        b[i] = s / A[i * n + i];
    }
    return true;
}

} // namespace mk
