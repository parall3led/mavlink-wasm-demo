// eskf.hpp — header-only 15-state error-state Kalman filter for an IMU with
//            position fixes. C++17, no dependencies.
//
// Nominal state: position p and velocity v in the world frame (Z up), attitude
// q (body to world), gyro bias bg and accelerometer bias ba. The error state is
// [dp dv dtheta dbg dba] with dtheta a local (body-frame) rotation error, as in
// J. Solà, "Quaternion kinematics for the error-state Kalman filter", 2017.
//
// Noise uses Kalibr continuous-time densities, the same four numbers that
// ovss-imu-cal writes. Positions in metres, time in seconds.

#pragma once

#include <array>
#include <cmath>
#include <cstddef>

namespace eskf {

using Vec3 = std::array<double, 3>;
template <size_t R, size_t C> using Mat = std::array<std::array<double, C>, R>;
using Mat3 = Mat<3, 3>;
using Cov = Mat<15, 15>;

struct Quat { double w = 1, x = 0, y = 0, z = 0; };

inline Vec3 add(Vec3 a, Vec3 b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
inline Vec3 sub(Vec3 a, Vec3 b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline Vec3 scale(Vec3 a, double s) { return {a[0] * s, a[1] * s, a[2] * s}; }
inline double norm(Vec3 a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

inline Quat mul(Quat a, Quat b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
inline Quat conj(Quat q) { return {q.w, -q.x, -q.y, -q.z}; }
inline Quat normalized(Quat q) {
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}
// Rotation vector to quaternion.
inline Quat exp(Vec3 r) {
    const double angle = norm(r);
    if (angle < 1e-12) return normalized({1, r[0] / 2, r[1] / 2, r[2] / 2});
    const double s = std::sin(angle / 2) / angle;
    return {std::cos(angle / 2), r[0] * s, r[1] * s, r[2] * s};
}
// Quaternion to rotation vector, shortest path.
inline Vec3 log(Quat q) {
    if (q.w < 0) q = {-q.w, -q.x, -q.y, -q.z};
    const double s = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    const double k = s < 1e-12 ? 2.0 : 2 * std::atan2(s, q.w) / s;
    return {q.x * k, q.y * k, q.z * k};
}
inline Mat3 rotation(Quat q) {
    const double w = q.w, x = q.x, y = q.y, z = q.z;
    return {{{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
             {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
             {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}}};
}
inline Vec3 mat_vec(const Mat3& m, Vec3 v) {
    return {m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2]};
}
inline Vec3 rotate(Quat q, Vec3 v) { return mat_vec(rotation(q), v); }
inline Vec3 unrotate(Quat q, Vec3 v) { return mat_vec(rotation(conj(q)), v); }

// Kalibr continuous-time noise densities.
struct Noise {
    double accel = 2.057220e-02;       // m/s²/√Hz
    double accel_walk = 3.641831e-04;  // m/s³/√Hz
    double gyro = 5.277385e-03;        // rad/s/√Hz
    double gyro_walk = 9.441613e-05;   // rad/s²/√Hz
};

struct State {
    Vec3 p{}, v{};
    Quat q{};
    Vec3 bg{}, ba{};
};

class Filter {
public:
    static constexpr double gravity = 9.80665;

    Filter(State x, const std::array<double, 15>& sigma0, Noise noise) : x_(x), noise_(noise) {
        for (size_t i = 0; i < 15; i++) P_[i][i] = sigma0[i] * sigma0[i];
    }

    const State& state() const { return x_; }
    const Cov& covariance() const { return P_; }

    // Propagate with one IMU sample held over dt: body rate (rad/s) and
    // specific force (m/s²), both as measured.
    void propagate(Vec3 gyro, Vec3 accel, double dt) {
        const Cov F = transition(x_, gyro, accel, dt);
        x_ = step(x_, gyro, accel, dt);
        P_ = multiply_transpose(multiply(F, P_), F);
        add_process_noise(P_, noise_, dt);
    }

    // Nominal state after holding one IMU sample over dt.
    static State step(State x, Vec3 gyro, Vec3 accel, double dt) {
        const Vec3 w = sub(gyro, x.bg), a = sub(accel, x.ba);
        const Vec3 world = add(mat_vec(rotation(x.q), a), {0, 0, -gravity});
        x.p = add(x.p, add(scale(x.v, dt), scale(world, dt * dt / 2)));
        x.v = add(x.v, scale(world, dt));
        x.q = normalized(mul(x.q, exp(scale(w, dt))));
        return x;
    }

    // Error-state transition F = I + A dt, Solà eq. 269, for the error
    // [dp dv dtheta dbg dba] with dtheta in the body frame. It drops the
    // dt² terms of the position update, so it matches the exact discrete map
    // to first order in dt; tests/eskf_test.cpp checks that the mismatch
    // shrinks as dt².
    static Cov transition(const State& x, Vec3 gyro, Vec3 accel, double dt) {
        const Vec3 w = sub(gyro, x.bg), a = sub(accel, x.ba);
        const Mat3 R = rotation(x.q);
        Cov F{};
        for (size_t i = 0; i < 15; i++) F[i][i] = 1;
        for (size_t i = 0; i < 3; i++) F[i][3 + i] = dt;               // dp/dv
        const Mat3 Ra = times(R, skew(a));
        for (size_t i = 0; i < 3; i++)
            for (size_t j = 0; j < 3; j++) {
                F[3 + i][6 + j] = -Ra[i][j] * dt;                       // dv/dtheta
                F[3 + i][12 + j] = -R[i][j] * dt;                       // dv/dba
            }
        const Mat3 Rw = transpose(rotation(exp(scale(w, dt))));
        for (size_t i = 0; i < 3; i++) {
            for (size_t j = 0; j < 3; j++) F[6 + i][6 + j] = Rw[i][j];   // dtheta/dtheta
            F[6 + i][9 + i] = -dt;                                      // dtheta/dbg
        }
        return F;
    }

    // Discrete process noise for Kalibr continuous-time densities over dt.
    static void add_process_noise(Cov& P, const Noise& n, double dt) {
        const double q[4] = {n.accel * n.accel * dt, n.gyro * n.gyro * dt,
                             n.gyro_walk * n.gyro_walk * dt, n.accel_walk * n.accel_walk * dt};
        for (size_t i = 0; i < 3; i++) {
            P[3 + i][3 + i] += q[0];
            P[6 + i][6 + i] += q[1];
            P[9 + i][9 + i] += q[2];
            P[12 + i][12 + i] += q[3];
        }
    }

    // Error-state difference b ⊖ a, the inverse of perturbing a by dx.
    static std::array<double, 15> difference(const State& b, const State& a) {
        const Vec3 dp = sub(b.p, a.p), dv = sub(b.v, a.v), dq = log(mul(conj(a.q), b.q)),
                   dbg = sub(b.bg, a.bg), dba = sub(b.ba, a.ba);
        return {dp[0], dp[1], dp[2], dv[0], dv[1], dv[2], dq[0], dq[1], dq[2],
                dbg[0], dbg[1], dbg[2], dba[0], dba[1], dba[2]};
    }
    static State perturb(State x, const std::array<double, 15>& d) {
        x.p = add(x.p, {d[0], d[1], d[2]});
        x.v = add(x.v, {d[3], d[4], d[5]});
        x.q = normalized(mul(x.q, exp({d[6], d[7], d[8]})));
        x.bg = add(x.bg, {d[9], d[10], d[11]});
        x.ba = add(x.ba, {d[12], d[13], d[14]});
        return x;
    }

    static Cov multiply(const Cov& a, const Cov& b) {
        Cov c{};
        for (size_t i = 0; i < 15; i++)
            for (size_t k = 0; k < 15; k++) {
                const double v = a[i][k];
                if (v == 0) continue;
                for (size_t j = 0; j < 15; j++) c[i][j] += v * b[k][j];
            }
        return c;
    }
    // a · bᵀ
    static Cov multiply_transpose(const Cov& a, const Cov& b) {
        Cov c{};
        for (size_t i = 0; i < 15; i++)
            for (size_t j = 0; j < 15; j++) {
                double s = 0;
                for (size_t k = 0; k < 15; k++) s += a[i][k] * b[j][k];
                c[i][j] = s;
            }
        return c;
    }

    // Fuse a world-frame position fix with independent per-axis noise sigma.
    // Returns the normalized innovation squared (3 degrees of freedom).
    double update_position(Vec3 z, double sigma) {
        const Vec3 r = sub(z, x_.p);
        Mat3 Si;
        const Mat<15, 3> K = gain(P_, sigma, Si);
        std::array<double, 15> dx{};
        for (size_t i = 0; i < 15; i++) dx[i] = K[i][0] * r[0] + K[i][1] * r[1] + K[i][2] * r[2];
        joseph(P_, K, sigma);
        x_ = perturb(x_, dx);
        const Vec3 y = mat_vec(Si, r);
        return r[0] * y[0] + r[1] * y[1] + r[2] * y[2];
    }

    // Kalman gain for a position fix, H = [I 0 0 0 0], R = sigma² I. Also
    // returns the inverse innovation covariance.
    static Mat<15, 3> gain(const Cov& P, double sigma, Mat3& Si) {
        Mat3 S{};
        for (size_t i = 0; i < 3; i++) {
            for (size_t j = 0; j < 3; j++) S[i][j] = P[i][j];
            S[i][i] += sigma * sigma;
        }
        Si = inverse(S);
        Mat<15, 3> K{};
        for (size_t i = 0; i < 15; i++)
            for (size_t j = 0; j < 3; j++)
                for (size_t k = 0; k < 3; k++) K[i][j] += P[i][k] * Si[k][j];
        return K;
    }

    // Joseph-form covariance update, which keeps P symmetric and positive definite.
    static void joseph(Cov& P, const Mat<15, 3>& K, double sigma) {
        Cov IKH{};
        for (size_t i = 0; i < 15; i++) {
            IKH[i][i] = 1;
            for (size_t j = 0; j < 3; j++) IKH[i][j] -= K[i][j];
        }
        Cov next = multiply_transpose(multiply(IKH, P), IKH);
        for (size_t i = 0; i < 15; i++)
            for (size_t j = 0; j < 15; j++)
                for (size_t k = 0; k < 3; k++) next[i][j] += K[i][k] * K[j][k] * sigma * sigma;
        P = next;
    }

    static Mat3 inverse(const Mat3& m) {
        const double a = m[0][0], b = m[0][1], c = m[0][2], d = m[1][0], e = m[1][1], f = m[1][2],
                     g = m[2][0], h = m[2][1], i = m[2][2];
        const double A = e * i - f * h, B = -(d * i - f * g), C = d * h - e * g;
        const double det = a * A + b * B + c * C;
        return {{{A / det, -(b * i - c * h) / det, (b * f - c * e) / det},
                 {B / det, (a * i - c * g) / det, -(a * f - c * d) / det},
                 {C / det, -(a * h - b * g) / det, (a * e - b * d) / det}}};
    }

private:
    static Mat3 skew(Vec3 v) { return {{{0, -v[2], v[1]}, {v[2], 0, -v[0]}, {-v[1], v[0], 0}}}; }
    static Mat3 transpose(const Mat3& m) {
        Mat3 t{};
        for (size_t i = 0; i < 3; i++)
            for (size_t j = 0; j < 3; j++) t[i][j] = m[j][i];
        return t;
    }
    static Mat3 times(const Mat3& a, const Mat3& b) {
        Mat3 c{};
        for (size_t i = 0; i < 3; i++)
            for (size_t j = 0; j < 3; j++)
                for (size_t k = 0; k < 3; k++) c[i][j] += a[i][k] * b[k][j];
        return c;
    }
    State x_;
    Noise noise_;
    Cov P_{};
};

}  // namespace eskf
