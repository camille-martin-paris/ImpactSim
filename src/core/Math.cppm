// SPDX-License-Identifier: Apache-2.0
// Small linear algebra for the solvers (double precision) and the renderer (single precision).
// Axes follow ISO 8855: X forward, Y to the left, Z up. Units are SI throughout.
export module impactsim.core:math;

import std;

export namespace impactsim {

inline constexpr double pi = std::numbers::pi;
inline constexpr double standardGravity = 9.80665;

template <std::floating_point T>
struct Vector3 {
    T x{}, y{}, z{};

    constexpr Vector3() = default;
    constexpr Vector3(T x_, T y_, T z_) : x(x_), y(y_), z(z_) {}
    template <std::floating_point U>
    constexpr explicit Vector3(const Vector3<U>& other) : x(static_cast<T>(other.x)), y(static_cast<T>(other.y)), z(static_cast<T>(other.z)) {}

    constexpr T& operator[](std::size_t i) { return i == 0 ? x : i == 1 ? y : z; }
    constexpr const T& operator[](std::size_t i) const { return i == 0 ? x : i == 1 ? y : z; }

    constexpr Vector3& operator+=(const Vector3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    constexpr Vector3& operator-=(const Vector3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    constexpr Vector3& operator*=(T s) { x *= s; y *= s; z *= s; return *this; }
    constexpr Vector3& operator/=(T s) { x /= s; y /= s; z /= s; return *this; }

    friend constexpr Vector3 operator+(Vector3 a, const Vector3& b) { return a += b; }
    friend constexpr Vector3 operator-(Vector3 a, const Vector3& b) { return a -= b; }
    friend constexpr Vector3 operator-(const Vector3& a) { return {-a.x, -a.y, -a.z}; }
    friend constexpr Vector3 operator*(Vector3 a, T s) { return a *= s; }
    friend constexpr Vector3 operator*(T s, Vector3 a) { return a *= s; }
    friend constexpr Vector3 operator/(Vector3 a, T s) { return a /= s; }
    friend constexpr bool operator==(const Vector3&, const Vector3&) = default;
};

using Vec3 = Vector3<double>;
using Vec3f = Vector3<float>;

template <std::floating_point T>
constexpr T dot(const Vector3<T>& a, const Vector3<T>& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

template <std::floating_point T>
constexpr Vector3<T> cross(const Vector3<T>& a, const Vector3<T>& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

template <std::floating_point T>
constexpr T lengthSquared(const Vector3<T>& a) { return dot(a, a); }

template <std::floating_point T>
T length(const Vector3<T>& a) { return std::sqrt(dot(a, a)); }

/// The unit vector of `a`, or `fallback` when `a` is too short to have a direction.
template <std::floating_point T>
Vector3<T> normalized(const Vector3<T>& a, const Vector3<T>& fallback = {T(1), T(0), T(0)}) {
    const T l = length(a);
    return l > T(1e-30) ? a / l : fallback;
}

template <std::floating_point T>
constexpr Vector3<T> lerp(const Vector3<T>& a, const Vector3<T>& b, T t) { return a + (b - a) * t; }

template <std::floating_point T>
constexpr Vector3<T> componentMin(const Vector3<T>& a, const Vector3<T>& b) {
    return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
}
template <std::floating_point T>
constexpr Vector3<T> componentMax(const Vector3<T>& a, const Vector3<T>& b) {
    return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};
}

/// 3x3 matrix, row-major, double precision.
struct Mat3 {
    std::array<double, 9> m{1, 0, 0, 0, 1, 0, 0, 0, 1};

    constexpr double& operator()(std::size_t r, std::size_t c) { return m[r * 3 + c]; }
    constexpr double operator()(std::size_t r, std::size_t c) const { return m[r * 3 + c]; }

    static constexpr Mat3 zero() { Mat3 r; r.m.fill(0.0); return r; }
    static constexpr Mat3 diagonal(const Vec3& d) { Mat3 r; r(0, 0) = d.x; r(1, 1) = d.y; r(2, 2) = d.z; return r; }
    static constexpr Mat3 fromColumns(const Vec3& a, const Vec3& b, const Vec3& c) {
        Mat3 r;
        r.m = {a.x, b.x, c.x, a.y, b.y, c.y, a.z, b.z, c.z};
        return r;
    }
    constexpr Vec3 column(std::size_t c) const { return {m[c], m[3 + c], m[6 + c]}; }
    constexpr Vec3 row(std::size_t r) const { return {m[r * 3], m[r * 3 + 1], m[r * 3 + 2]}; }

    friend constexpr Vec3 operator*(const Mat3& a, const Vec3& v) { return {dot(a.row(0), v), dot(a.row(1), v), dot(a.row(2), v)}; }
    friend constexpr Mat3 operator*(const Mat3& a, const Mat3& b) {
        Mat3 r;
        for (std::size_t i = 0; i < 3; ++i)
            for (std::size_t j = 0; j < 3; ++j)
                r(i, j) = a(i, 0) * b(0, j) + a(i, 1) * b(1, j) + a(i, 2) * b(2, j);
        return r;
    }
    friend constexpr Mat3 operator+(Mat3 a, const Mat3& b) {
        for (std::size_t i = 0; i < 9; ++i)
            a.m[i] += b.m[i];
        return a;
    }
    friend constexpr Mat3 operator*(Mat3 a, double s) {
        for (auto& v : a.m)
            v *= s;
        return a;
    }
};

constexpr Mat3 transpose(const Mat3& a) {
    Mat3 r;
    for (std::size_t i = 0; i < 3; ++i)
        for (std::size_t j = 0; j < 3; ++j)
            r(i, j) = a(j, i);
    return r;
}

constexpr Mat3 outer(const Vec3& a, const Vec3& b) {
    Mat3 r;
    r.m = {a.x * b.x, a.x * b.y, a.x * b.z, a.y * b.x, a.y * b.y, a.y * b.z, a.z * b.x, a.z * b.y, a.z * b.z};
    return r;
}

constexpr double determinant(const Mat3& a) { return dot(a.column(0), cross(a.column(1), a.column(2))); }

/// Unit quaternion of a rotation: w + xi + yj + zk.
struct Quat {
    double w{1}, x{}, y{}, z{};

    static Quat fromAxisAngle(const Vec3& axis, double angle) {
        const Vec3 n = normalized(axis);
        const double s = std::sin(angle / 2);
        return {std::cos(angle / 2), n.x * s, n.y * s, n.z * s};
    }
    /// The rotation whose rotation vector (axis times angle) is `v`.
    static Quat fromRotationVector(const Vec3& v) {
        const double angle = length(v);
        return angle < 1e-12 ? Quat{1, v.x / 2, v.y / 2, v.z / 2}.unit() : fromAxisAngle(v, angle);
    }
    /// Rotations about X (roll), then Y (pitch), then Z (yaw), applied in that order to a vector.
    static Quat fromEuler(double roll, double pitch, double yaw) {
        return fromAxisAngle({0, 0, 1}, yaw) * fromAxisAngle({0, 1, 0}, pitch) * fromAxisAngle({1, 0, 0}, roll);
    }

    constexpr Quat conjugate() const { return {w, -x, -y, -z}; }
    Quat unit() const {
        const double n = std::sqrt(w * w + x * x + y * y + z * z);
        return n > 0 ? Quat{w / n, x / n, y / n, z / n} : Quat{};
    }
    constexpr Vec3 rotate(const Vec3& v) const {
        const Vec3 u{x, y, z};
        const Vec3 t = cross(u, v) * 2.0;
        return v + t * w + cross(u, t);
    }
    constexpr Vec3 inverseRotate(const Vec3& v) const { return conjugate().rotate(v); }
    /// Axis times angle, the angle in (-pi, pi].
    Vec3 rotationVector() const {
        const Quat q = w < 0 ? Quat{-w, -x, -y, -z} : *this;
        const Vec3 u{q.x, q.y, q.z};
        const double s = length(u);
        if (s < 1e-12)
            return u * 2.0;
        return u * (2.0 * std::atan2(s, q.w) / s);
    }
    constexpr Mat3 matrix() const {
        Mat3 r;
        r.m = {1 - 2 * (y * y + z * z), 2 * (x * y - w * z),     2 * (x * z + w * y),
               2 * (x * y + w * z),     1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
               2 * (x * z - w * y),     2 * (y * z + w * x),     1 - 2 * (x * x + y * y)};
        return r;
    }

    friend constexpr Quat operator*(const Quat& a, const Quat& b) {
        return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
    }
};

/// Normalised linear interpolation along the shorter arc: enough between two recorded frames.
Quat nlerp(const Quat& a, const Quat& b, double t) {
    const double sign = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z < 0 ? -1.0 : 1.0;
    return Quat{a.w + (sign * b.w - a.w) * t, a.x + (sign * b.x - a.x) * t, a.y + (sign * b.y - a.y) * t, a.z + (sign * b.z - a.z) * t}.unit();
}

/// The rotation nearest to the linear map `a` (its polar factor), by the iteration of Müller et al. 2016, started from `guess`.
Quat extractRotation(const Mat3& a, Quat guess = {}, int iterations = 12) {
    Quat q = guess;
    for (int i = 0; i < iterations; ++i) {
        const Mat3 r = q.matrix();
        const Vec3 numerator = cross(r.column(0), a.column(0)) + cross(r.column(1), a.column(1)) + cross(r.column(2), a.column(2));
        const double denominator = std::abs(dot(r.column(0), a.column(0)) + dot(r.column(1), a.column(1)) + dot(r.column(2), a.column(2))) + 1e-12;
        const Vec3 omega = numerator / denominator;
        const double angle = length(omega);
        if (angle < 1e-10)
            break;
        q = (Quat::fromAxisAngle(omega, angle) * q).unit();
    }
    return q;
}

/// 4x4 matrix in column-major order, as GLSL reads it.
struct Mat4f {
    std::array<float, 16> m{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

    constexpr float& operator()(std::size_t r, std::size_t c) { return m[c * 4 + r]; }
    constexpr float operator()(std::size_t r, std::size_t c) const { return m[c * 4 + r]; }

    friend constexpr Mat4f operator*(const Mat4f& a, const Mat4f& b) {
        Mat4f r;
        for (std::size_t i = 0; i < 4; ++i)
            for (std::size_t j = 0; j < 4; ++j)
                r(i, j) = a(i, 0) * b(0, j) + a(i, 1) * b(1, j) + a(i, 2) * b(2, j) + a(i, 3) * b(3, j);
        return r;
    }

    constexpr Vec3f transformPoint(const Vec3f& p) const {
        const auto& a = *this;
        const float w = a(3, 0) * p.x + a(3, 1) * p.y + a(3, 2) * p.z + a(3, 3);
        return Vec3f{a(0, 0) * p.x + a(0, 1) * p.y + a(0, 2) * p.z + a(0, 3), a(1, 0) * p.x + a(1, 1) * p.y + a(1, 2) * p.z + a(1, 3),
                     a(2, 0) * p.x + a(2, 1) * p.y + a(2, 2) * p.z + a(2, 3)} / w;
    }

    static Mat4f lookAt(const Vec3f& eye, const Vec3f& target, const Vec3f& up) {
        const Vec3f f = normalized(target - eye);
        const Vec3f s = normalized(cross(f, up), Vec3f{0, 1, 0});
        const Vec3f u = cross(s, f);
        Mat4f r;
        r(0, 0) = s.x; r(0, 1) = s.y; r(0, 2) = s.z; r(0, 3) = -dot(s, eye);
        r(1, 0) = u.x; r(1, 1) = u.y; r(1, 2) = u.z; r(1, 3) = -dot(u, eye);
        r(2, 0) = -f.x; r(2, 1) = -f.y; r(2, 2) = -f.z; r(2, 3) = dot(f, eye);
        return r;
    }
    /// Perspective projection to Vulkan clip space: Y down, depth from 0 (near) to 1 (far).
    static Mat4f perspective(float verticalFov, float aspect, float nearPlane, float farPlane) {
        const float f = 1.0f / std::tan(verticalFov / 2);
        Mat4f r;
        r.m.fill(0.0f);
        r(0, 0) = f / aspect;
        r(1, 1) = -f;
        r(2, 2) = farPlane / (nearPlane - farPlane);
        r(2, 3) = nearPlane * farPlane / (nearPlane - farPlane);
        r(3, 2) = -1.0f;
        return r;
    }
    /// Orthographic projection to Vulkan clip space.
    static Mat4f orthographic(float left, float right, float bottom, float top, float nearPlane, float farPlane) {
        Mat4f r;
        r(0, 0) = 2.0f / (right - left);
        r(1, 1) = -2.0f / (top - bottom);
        r(2, 2) = 1.0f / (nearPlane - farPlane);
        r(0, 3) = -(right + left) / (right - left);
        r(1, 3) = (top + bottom) / (top - bottom);
        r(2, 3) = nearPlane / (nearPlane - farPlane);
        return r;
    }
    static Mat4f fromRigid(const Quat& rotation, const Vec3& translation) {
        const Mat3 a = rotation.matrix();
        Mat4f r;
        for (std::size_t i = 0; i < 3; ++i)
            for (std::size_t j = 0; j < 3; ++j)
                r(i, j) = static_cast<float>(a(i, j));
        r(0, 3) = static_cast<float>(translation.x);
        r(1, 3) = static_cast<float>(translation.y);
        r(2, 3) = static_cast<float>(translation.z);
        return r;
    }
};

constexpr double kilometresPerHour(double v) { return v / 3.6; }
constexpr double toKilometresPerHour(double metresPerSecond) { return metresPerSecond * 3.6; }
constexpr double degrees(double v) { return v * pi / 180.0; }

/// Smooth step from 0 at `a` to 1 at `b`.
constexpr double smoothstep(double a, double b, double x) {
    const double t = std::clamp((x - a) / (b - a), 0.0, 1.0);
    return t * t * (3 - 2 * t);
}

/// A reproducible pseudo-random stream (SplitMix64): the same scenario always gives the same model.
class Random {
public:
    constexpr explicit Random(std::uint64_t seed) : state(seed) {}
    constexpr std::uint64_t next() {
        std::uint64_t z = (state += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    /// Uniform in [0, 1).
    constexpr double uniform() { return static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0); }
    constexpr double uniform(double low, double high) { return low + (high - low) * uniform(); }

private:
    std::uint64_t state;
};

}  // namespace impactsim
