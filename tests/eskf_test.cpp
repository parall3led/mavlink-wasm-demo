// Monte Carlo consistency check for eskf::Filter (Bar-Shalom, Li and
// Kirubarajan, "Estimation with Applications to Tracking and Navigation",
// sec. 5.4). Over N seeded runs, the average NEES at each time should stay
// inside the two-sided 95% chi-square interval for 3N degrees of freedom,
// divided by N. The filter is told the true noise densities, so it should be
// consistent; a wrong Jacobian or noise term shows up here as drift outside
// the interval. Also checks that a fix outage lets error and covariance grow
// together and that the innovations average 3.

#include "../src/eskf_sim.hpp"
#include "../src/eskf_observability.hpp"

#include <cmath>
#include <cstdio>
#include <vector>

using namespace eskf;

// Wilson-Hilferty approximation to the chi-square quantile for k dof.
static double chi2(double p, double k) {
    // Inverse standard normal by bisection on erfc.
    double lo = -10, hi = 10;
    for (int i = 0; i < 200; i++) {
        const double mid = (lo + hi) / 2;
        (0.5 * std::erfc(-mid / std::sqrt(2)) < p ? lo : hi) = mid;
    }
    const double z = (lo + hi) / 2, c = 2 / (9 * k);
    return k * std::pow(1 - c + z * std::sqrt(c), 3);
}

struct Summary { double mean_p, mean_q, inside_p, inside_q, nis, peak_error, peak_sigma, efficiency_p, efficiency_q; };

static double trace3(const Cov& P, size_t o) { return P[o][o] + P[o + 1][o + 1] + P[o + 2][o + 2]; }

static Summary monte_carlo(const SimOptions& o, int runs) {
    std::vector<double> sum_p, sum_q, mse_p, mse_q, bound_p, bound_q;
    double nis = 0, peak_error = 0, peak_sigma = 0;
    for (int r = 0; r < runs; r++) {
        size_t k = 0;
        nis += simulate(1000 + r, o, [&](const Row& row) {
            const auto e = nees(row);
            if (sum_p.size() <= k) {
                for (auto* v : {&sum_p, &sum_q, &mse_p, &mse_q}) v->push_back(0);
                bound_p.push_back(trace3(row.bound, 0));
                bound_q.push_back(trace3(row.bound, 6));
            }
            sum_p[k] += e[0];
            sum_q[k] += e[1];
            const Vec3 dp = sub(row.truth.p, row.estimate.p), dq = log(mul(conj(row.estimate.q), row.truth.q));
            mse_p[k] += dp[0] * dp[0] + dp[1] * dp[1] + dp[2] * dp[2];
            mse_q[k] += dq[0] * dq[0] + dq[1] * dq[1] + dq[2] * dq[2];
            if (r == 0) {
                peak_error = std::max(peak_error, norm(sub(row.truth.p, row.estimate.p)));
                peak_sigma = std::max(peak_sigma, std::sqrt(row.covariance[0][0] + row.covariance[1][1] + row.covariance[2][2]));
            }
            k++;
        }) / runs;
    }
    const double lo = chi2(0.025, 3.0 * runs) / runs, hi = chi2(0.975, 3.0 * runs) / runs;
    Summary s{0, 0, 0, 0, nis, peak_error, peak_sigma, 0, 0};
    // Skip the first second while the prior washes out.
    size_t first = 50 / o.output_every, count = 0;
    for (size_t k = first; k < sum_p.size(); k++, count++) {
        const double p = sum_p[k] / runs, q = sum_q[k] / runs;
        s.mean_p += p; s.mean_q += q;
        s.inside_p += (p >= lo && p <= hi); s.inside_q += (q >= lo && q <= hi);
        s.efficiency_p += mse_p[k] / runs / bound_p[k];
        s.efficiency_q += mse_q[k] / runs / bound_q[k];
    }
    s.mean_p /= count; s.mean_q /= count; s.inside_p /= count; s.inside_q /= count;
    s.efficiency_p /= count; s.efficiency_q /= count;
    std::printf("  average NEES position %.2f, attitude %.2f (expect 3); inside [%.2f, %.2f]: %.0f%%, %.0f%%; NIS %.2f\n",
                s.mean_p, s.mean_q, lo, hi, 100 * s.inside_p, 100 * s.inside_q, s.nis);
    std::printf("  mean squared error / Cramer-Rao bound: position %.3f, attitude %.3f (1 is efficient)\n",
                s.efficiency_p, s.efficiency_q);
    return s;
}

static int failures = 0;
static void expect(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    failures += !ok;
}

// Largest gap between the analytic transition F and a central-difference
// Jacobian of the exact discrete step, over all 15x15 entries. The error
// state is perturbed with the filter's own ⊕ and ⊖, so this checks the
// Jacobians, the error convention and the attitude sign together.
static double jacobian_gap(double dt, bool corrupt = false) {
    const Truth t = truth_at(7.3);
    State x;
    x.p = t.p;
    x.v = t.v;
    x.q = t.q;
    x.bg = {0.002, -0.001, 0.003};
    x.ba = {0.02, -0.03, 0.01};
    // A brisk rotation and a lateral push make every block of F matter.
    const Vec3 gyro = add(add(t.w, {0.6, -0.4, 0.9}), x.bg);
    const Vec3 accel = add(add(unrotate(t.q, add(t.a, {0, 0, Filter::gravity})), {1.5, -0.8, 0.4}), x.ba);
    Cov F = Filter::transition(x, gyro, accel, dt);
    if (corrupt) F[3][7] = -F[3][7];  // negative control: one wrong sign in dv/dtheta
    const State base = Filter::step(x, gyro, accel, dt);
    const double eps = 1e-6;
    double worst = 0;
    for (size_t j = 0; j < 15; j++) {
        std::array<double, 15> d{};
        d[j] = eps;
        const auto plus = Filter::difference(Filter::step(Filter::perturb(x, d), gyro, accel, dt), base);
        d[j] = -eps;
        const auto minus = Filter::difference(Filter::step(Filter::perturb(x, d), gyro, accel, dt), base);
        for (size_t i = 0; i < 15; i++) worst = std::max(worst, std::abs((plus[i] - minus[i]) / (2 * eps) - F[i][j]));
    }
    return worst;
}

// Observability of position fixes over 4 s along a motion.
template <class Motion> static Eigen15 observe(Motion motion, Cov* G = nullptr) {
    const double dt = 0.005;
    std::vector<Step> steps;
    for (int k = 0; k < 800; k++) steps.push_back(motion(k * dt));
    const Cov g = gramian(steps, dt, 20);
    if (G) *G = g;
    return symmetric_eigen(g);
}
static Step at_rest(double) {
    Step s;
    s.gyro = {0, 0, 0};
    s.accel = {0, 0, Filter::gravity};
    return s;
}
static Step straight(double t) {
    Step s = at_rest(t);
    s.x.p = {t, 0, 0};
    s.x.v = {1, 0, 0};
    return s;
}
static Step level_turn(double t) {
    const double w = 0.5, r = 2, a = w * t;
    Step s;
    s.x.p = {r * std::cos(a), r * std::sin(a), 0};
    s.x.v = {-r * w * std::sin(a), r * w * std::cos(a), 0};
    s.x.q = exp({0, 0, a + 1.5707963267948966});
    s.gyro = {0, 0, w};
    s.accel = unrotate(s.x.q, {-r * w * w * std::cos(a), -r * w * w * std::sin(a), Filter::gravity});
    return s;
}
static Step figure_eight(double t) {
    const Truth tr = truth_at(t);
    Step s;
    s.x = {tr.p, tr.v, tr.q, {0, 0, 0}, {0, 0, 0}};
    s.gyro = tr.w;
    s.accel = unrotate(tr.q, add(tr.a, {0, 0, Filter::gravity}));
    return s;
}
// |G v| relative to |G| |v|.
static double leak(const Cov& G, const std::array<double, 15>& v) {
    double gv = 0, vv = 0, gg = 0;
    for (size_t i = 0; i < 15; i++) {
        double row = 0;
        for (size_t j = 0; j < 15; j++) { row += G[i][j] * v[j]; gg += G[i][j] * G[i][j]; }
        gv += row * row;
        vv += v[i] * v[i];
    }
    return std::sqrt(gv / (gg * vv));
}

int main() {
    // Geometry checks.
    const Quat q = exp({0.3, -0.2, 0.5});
    const Vec3 r = log(q);
    expect(std::abs(r[0] - 0.3) < 1e-12 && std::abs(r[1] + 0.2) < 1e-12 && std::abs(r[2] - 0.5) < 1e-12, "exp and log invert");
    const Vec3 v = rotate(q, unrotate(q, {1, 2, 3}));
    expect(std::abs(v[0] - 1) + std::abs(v[1] - 2) + std::abs(v[2] - 3) < 1e-12, "rotate and unrotate invert");
    const Truth a = truth_at(3.0), b = truth_at(3.0 + 1e-5);
    const Vec3 dv = scale(sub(b.v, a.v), 1e5), dp = scale(sub(b.p, a.p), 1e5);
    expect(norm(sub(dv, a.a)) < 1e-3 && norm(sub(dp, a.v)) < 1e-3, "truth derivatives agree");

    // F is first order in dt: the gap to the exact map must shrink as dt².
    const double full = jacobian_gap(0.01), half = jacobian_gap(0.005), quarter = jacobian_gap(0.0025);
    std::printf("  Jacobian gap %.2e at 10 ms, %.2e at 5 ms, %.2e at 2.5 ms (ratios %.2f, %.2f)\n",
                full, half, quarter, full / half, half / quarter);
    expect(full < 1e-3 && full / half > 3.6 && full / half < 4.4 && half / quarter > 3.6 && half / quarter < 4.4,
           "analytic Jacobian matches the discrete step to first order (gap ~ dt²)");
    const double wrong = jacobian_gap(0.01, true) / jacobian_gap(0.005, true);
    std::printf("  with one flipped sign the gap ratio is %.2f\n", wrong);
    expect(wrong > 1.8 && wrong < 2.2, "the check catches a sign error (gap ~ dt)");

    // Observability: which error directions position fixes can pin down.
    Cov rest;
    const Eigen15 r0 = observe(at_rest, &rest), r1 = observe(straight), r2 = observe(level_turn), r3 = observe(figure_eight);
    std::printf("  observable directions of 15: at rest %d, straight %d, level turn %d, figure eight %d "
                "(weakest %.1e of strongest)\n", rank(r0), rank(r1), rank(r2), rank(r3), r3.values[14] / r3.values[0]);
    expect(rank(r0) == 11 && rank(r1) == 11, "at rest or at constant velocity, 4 directions are unobservable");
    // The predicted null space: heading, the gyro's z bias, and tilt traded
    // against accelerometer bias so the specific force is unchanged
    // (dba = -a x dtheta with a = g z).
    const double gravity = Filter::gravity;
    std::array<double, 15> yaw{}, bias_z{}, tilt_x{}, tilt_y{};
    yaw[8] = 1;
    bias_z[11] = 1;
    tilt_x[6] = 1; tilt_x[13] = -gravity;
    tilt_y[7] = 1; tilt_y[12] = gravity;
    double worst = 0;
    for (const auto& v : {yaw, bias_z, tilt_x, tilt_y}) worst = std::max(worst, leak(rest, v));
    expect(worst < 1e-14, "the four unobservable directions are heading, gyro bias z and two tilt-bias pairs");
    Cov turn;
    observe(level_turn, &turn);
    expect(rank(r2) == 12 && leak(turn, yaw) > 1e-6, "horizontal acceleration in a turn makes heading observable");
    expect(rank(r3) == 15, "the figure eight observes all 15 directions");

    std::printf("40 runs, 40 s, fixes at 10 Hz:\n");
    const SimOptions steady;
    const Summary s = monte_carlo(steady, 40);
    expect(s.mean_p > 2.4 && s.mean_p < 3.6 && s.mean_q > 2.4 && s.mean_q < 3.6, "average NEES near 3");
    expect(s.inside_p > 0.85 && s.inside_q > 0.85, "average NEES inside the 95% interval most of the time");
    expect(s.nis > 2.7 && s.nis < 3.3, "innovations average 3");
    expect(s.efficiency_p > 0.85 && s.efficiency_p < 1.15 && s.efficiency_q > 0.85 && s.efficiency_q < 1.15,
           "the filter attains the Cramer-Rao bound (efficiency within 15%)");

    std::printf("40 runs with a 5 s fix outage:\n");
    SimOptions gap;
    gap.outage_start = 17.5;
    gap.outage_end = 22.5;
    const Summary g = monte_carlo(gap, 40);
    expect(g.mean_p > 2.4 && g.mean_p < 3.6, "still consistent through the outage");
    expect(g.efficiency_p > 0.85 && g.efficiency_p < 1.15, "and still at the bound through the outage");
    expect(g.peak_sigma > 5 * s.peak_sigma && g.peak_error > 3 * s.peak_error, "error and covariance grow together without fixes");

    std::printf("20 runs of a filter that assumes a quarter of the true IMU noise:\n");
    SimOptions over = gap;
    over.tuning = 0.25;
    const Summary m = monte_carlo(over, 20);
    expect(m.mean_p > 6, "an overconfident filter shows NEES well above 3");
    expect(m.efficiency_p > 1.15, "and its error sits above the Cramer-Rao bound");
    return failures ? 1 : 0;
}
