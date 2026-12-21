// eskf_sim.hpp — simulate an IMU and position fixes along the Trajectory Lab
//                figure eight and run eskf::Filter on them.
//
// Truth follows the lab's demo path. Attitude points along the velocity,
// nose up with the climb. The IMU measures body rate and specific force with
// white noise and random-walk biases at the filter's own Kalibr densities, so
// a consistent filter should average NEES 3. Position fixes arrive at a fixed
// rate with independent Gaussian noise, except inside an optional outage.
//
// Alongside the filter it propagates the posterior Cramér-Rao bound (PCRB):
// the same error-state recursion, but linearized at the true state with
// noise-free inputs and the true noise densities. No unbiased estimator of
// this linearized problem can have a smaller error covariance, so the
// filter's mean squared error divided by the bound's trace measures its
// efficiency (Tichavský, Muravchik and Nehorai, IEEE TSP 46(5), 1998).
// Jacobians at the truth do not depend on the random biases here, because
// the true rate and specific force are what remain after removing them, so
// the bound is the same for every seed.

#pragma once

#include "eskf.hpp"

#include <cmath>
#include <functional>
#include <random>

namespace eskf {

struct Truth {
    Vec3 p, v, a;
    Quat q;
    Vec3 w;  // body rate
};

inline Truth truth_at(double t) {
    constexpr double pi = 3.14159265358979323846;
    const double k = pi / 20;
    auto position = [&](double s) -> Vec3 {
        const double u = s * k;
        return {9 * std::cos(u) + 1.1 * std::sin(3 * u), 3.3 * std::sin(2 * u) + 1.55 * std::cos(u),
                0.8 * std::sin(3 * u)};
    };
    auto velocity = [&](double s) -> Vec3 {
        const double u = s * k;
        return {k * (-9 * std::sin(u) + 3.3 * std::cos(3 * u)), k * (6.6 * std::cos(2 * u) - 1.55 * std::sin(u)),
                k * 2.4 * std::cos(3 * u)};
    };
    auto attitude = [&](double s) -> Quat {
        const Vec3 d = velocity(s);
        const double yaw = std::atan2(d[1], d[0]), pitch = std::atan2(d[2], std::hypot(d[0], d[1]));
        return mul(Quat{std::cos(yaw / 2), 0, 0, std::sin(yaw / 2)}, Quat{std::cos(pitch / 2), 0, -std::sin(pitch / 2), 0});
    };
    const double u = t * k, h = 1e-4;
    Truth out;
    out.p = position(t);
    out.v = velocity(t);
    out.a = {-k * k * (9 * std::cos(u) + 9.9 * std::sin(3 * u)), -k * k * (13.2 * std::sin(2 * u) + 1.55 * std::cos(u)),
             -k * k * 7.2 * std::sin(3 * u)};
    out.q = attitude(t);
    out.w = scale(log(mul(conj(attitude(t - h)), attitude(t + h))), 1 / (2 * h));
    return out;
}

struct SimOptions {
    double duration = 40, imu_rate = 200, fix_rate = 10, fix_sigma = 0.03;
    double outage_start = 0, outage_end = 0;  // no fixes in [start, end)
    Noise noise{};
    double tuning = 1;     // the filter assumes noise densities scaled by this
    int output_every = 4;  // IMU steps per output row (50 Hz)
};

struct Row {
    double t;
    Truth truth;
    State estimate;
    Cov covariance;
    Cov bound;   // posterior Cramér-Rao bound on the error covariance
    bool fixed;  // a fix was fused at this step
};

// Run one seeded simulation. Calls `row` every output_every IMU steps.
// Returns the mean normalized innovation squared of the fused fixes.
inline double simulate(unsigned seed, const SimOptions& o, const std::function<void(const Row&)>& row) {
    // mt19937_64 is specified bit for bit; std::normal_distribution is not, so
    // Box-Muller keeps runs identical across standard libraries.
    std::mt19937_64 rng(seed);
    auto uniform = [&] { return (static_cast<double>(rng() >> 11) + 0.5) * 0x1.0p-53; };
    auto n = [&] { return std::sqrt(-2 * std::log(uniform())) * std::cos(2 * 3.14159265358979323846 * uniform()); };
    auto vec = [&](double s) { return Vec3{s * n(), s * n(), s * n()}; };
    const std::array<double, 15> sigma0 = {0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.01, 0.01, 0.01,
                                            0.003, 0.003, 0.003, 0.03, 0.03, 0.03};
    // True biases drawn from the filter's prior, then wandering.
    Vec3 bg = vec(sigma0[9]), ba = vec(sigma0[12]);
    const Truth t0 = truth_at(0);
    State x;
    x.p = add(t0.p, vec(sigma0[0]));
    x.v = add(t0.v, vec(sigma0[3]));
    x.q = normalized(mul(t0.q, exp(vec(sigma0[6]))));
    const Noise assumed{o.noise.accel * o.tuning, o.noise.accel_walk * o.tuning,
                        o.noise.gyro * o.tuning, o.noise.gyro_walk * o.tuning};
    Filter filter(x, sigma0, assumed);
    Cov bound{};
    for (size_t i = 0; i < 15; i++) bound[i][i] = sigma0[i] * sigma0[i];

    const double dt = 1 / o.imu_rate;
    const int steps = static_cast<int>(std::round(o.duration * o.imu_rate));
    const int fix_every = static_cast<int>(std::round(o.imu_rate / o.fix_rate));
    double nis = 0;
    int fixes = 0;
    for (int i = 0; i <= steps; i++) {
        const double t = i * dt;
        const Truth tr = truth_at(t);
        bool fixed = false;
        if (i > 0 && i % fix_every == 0 && !(t >= o.outage_start && t < o.outage_end)) {
            nis += filter.update_position(add(tr.p, vec(o.fix_sigma)), o.fix_sigma);
            fixes++;
            fixed = true;
            Mat3 unused;
            Filter::joseph(bound, Filter::gain(bound, o.fix_sigma, unused), o.fix_sigma);
        }
        if (i % o.output_every == 0) row({t, tr, filter.state(), filter.covariance(), bound, fixed});
        if (i == steps) break;
        // IMU sample at t, held over [t, t + dt).
        const Vec3 force = unrotate(tr.q, add(tr.a, {0, 0, Filter::gravity}));
        State truth{tr.p, tr.v, tr.q, bg, ba};
        const Cov F = Filter::transition(truth, add(tr.w, bg), add(force, ba), dt);
        bound = Filter::multiply_transpose(Filter::multiply(F, bound), F);
        Filter::add_process_noise(bound, o.noise, dt);
        const Vec3 gyro = add(add(tr.w, bg), vec(o.noise.gyro / std::sqrt(dt)));
        const Vec3 accel = add(add(force, ba), vec(o.noise.accel / std::sqrt(dt)));
        filter.propagate(gyro, accel, dt);
        bg = add(bg, vec(o.noise.gyro_walk * std::sqrt(dt)));
        ba = add(ba, vec(o.noise.accel_walk * std::sqrt(dt)));
    }
    return fixes ? nis / fixes : 0;
}

// Position and attitude NEES of one row, 3 degrees of freedom each.
inline std::array<double, 2> nees(const Row& r) {
    const Vec3 dp = sub(r.truth.p, r.estimate.p);
    const Vec3 dq = log(mul(conj(r.estimate.q), r.truth.q));  // local error
    std::array<double, 2> out{};
    for (int block = 0; block < 2; block++) {
        const size_t o = block ? 6 : 0;
        Mat3 P{};
        for (size_t i = 0; i < 3; i++)
            for (size_t j = 0; j < 3; j++) P[i][j] = r.covariance[o + i][o + j];
        const Vec3 e = block ? dq : dp, y = mat_vec(Filter::inverse(P), e);
        out[block] = e[0] * y[0] + e[1] * y[1] + e[2] * y[2];
    }
    return out;
}

}  // namespace eskf
