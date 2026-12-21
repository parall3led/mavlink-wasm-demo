// eskf_sim.cpp — run the error-state Kalman filter on a simulated IMU and
//                position fixes, and write files Trajectory Lab can score.
//
// Usage:
//   eskf_sim [--seed N] [--outage START:END] [--fix-rate HZ] [--fix-sigma M]
//            [--duration S] [--rate HZ] [--tuning K] truth.tum estimate.txt
//
// --tuning K makes the filter assume K times the true IMU noise densities.
// Below 1 it is overconfident and NEES rises above 3; above 1 it is cautious.
//
// truth.tum gets `t x y z qx qy qz qw` rows. estimate.txt uses the 20-column
// OpenVINS ov_eval form with the filter's orientation and position covariance,
// so the lab reports attitude error and NEES. Defaults: seed 1, 40 s, fixes at
// 10 Hz with 3 cm noise, no outage, output at 20 Hz.

#include "eskf_sim.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

int main(int argc, char** argv) {
    eskf::SimOptions o;
    o.output_every = 10;
    unsigned seed = 1;
    const char* paths[2] = {nullptr, nullptr};
    int found = 0;
    for (int i = 1; i < argc; i++) {
        const std::string arg = argv[i];
        const bool more = i + 1 < argc;
        if (arg == "--seed" && more) seed = static_cast<unsigned>(std::strtoul(argv[++i], nullptr, 10));
        else if (arg == "--outage" && more) {
            if (std::sscanf(argv[++i], "%lf:%lf", &o.outage_start, &o.outage_end) != 2 || o.outage_end <= o.outage_start) {
                std::fprintf(stderr, "--outage needs START:END seconds\n");
                return 2;
            }
        } else if (arg == "--fix-rate" && more) o.fix_rate = std::atof(argv[++i]);
        else if (arg == "--fix-sigma" && more) o.fix_sigma = std::atof(argv[++i]);
        else if (arg == "--duration" && more) o.duration = std::atof(argv[++i]);
        else if (arg == "--tuning" && more) o.tuning = std::atof(argv[++i]);
        else if (arg == "--rate" && more) o.output_every = std::max(1, static_cast<int>(o.imu_rate / std::atof(argv[++i])));
        else if (found < 2 && arg.rfind("--", 0) != 0) paths[found++] = argv[i];
        else { found = -1; break; }
    }
    if (found != 2 || !(o.fix_rate > 0 && o.fix_rate <= o.imu_rate) || !(o.fix_sigma > 0) || !(o.duration > 1) ||
        !(o.tuning > 0)) {
        std::fprintf(stderr, "usage: %s [--seed N] [--outage START:END] [--fix-rate HZ] [--fix-sigma M] "
                             "[--duration S] [--rate HZ] [--tuning K] truth.tum estimate.txt\n", argv[0]);
        return 2;
    }
    FILE* truth = std::fopen(paths[0], "w");
    FILE* estimate = std::fopen(paths[1], "w");
    if (!truth || !estimate) { std::fprintf(stderr, "cannot open output files\n"); return 1; }
    std::fprintf(truth, "# eskf_sim truth, seed %u\n# t x y z qx qy qz qw\n", seed);
    std::fprintf(estimate, "# eskf_sim estimate, seed %u, fixes %.3g Hz sigma %.3g m, outage %.3g-%.3g s\n"
                           "# t x y z qx qy qz qw Pr11 Pr12 Pr13 Pr22 Pr23 Pr33 Pt11 Pt12 Pt13 Pt22 Pt23 Pt33\n",
                 seed, o.fix_rate, o.fix_sigma, o.outage_start, o.outage_end);
    double sum_p = 0, sum_q = 0, squared = 0, bound = 0;
    int rows = 0;
    const double nis = eskf::simulate(seed, o, [&](const eskf::Row& r) {
        const auto& t = r.truth;
        const auto& x = r.estimate;
        const auto& P = r.covariance;
        std::fprintf(truth, "%.4f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n", r.t, t.p[0], t.p[1], t.p[2], t.q.x, t.q.y, t.q.z, t.q.w);
        std::fprintf(estimate, "%.4f %.6f %.6f %.6f %.9f %.9f %.9f %.9f", r.t, x.p[0], x.p[1], x.p[2], x.q.x, x.q.y, x.q.z, x.q.w);
        for (size_t o : {6u, 0u})
            for (size_t i = 0; i < 3; i++)
                for (size_t j = i; j < 3; j++) std::fprintf(estimate, " %.6e", P[o + i][o + j]);
        std::fprintf(estimate, "\n");
        const auto e = eskf::nees(r);
        const eskf::Vec3 d = eskf::sub(t.p, x.p);
        squared += d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        bound += r.bound[0][0] + r.bound[1][1] + r.bound[2][2];
        sum_p += e[0];
        sum_q += e[1];
        rows++;
    });
    std::fclose(truth);
    std::fclose(estimate);
    std::fprintf(stderr, "wrote %d rows; mean NEES position %.2f, attitude %.2f; mean NIS %.2f (each 3 if consistent)\n"
                         "position MSE / Cramer-Rao bound %.2f (1 is the best any estimator can do on average)\n",
                 rows, sum_p / rows, sum_q / rows, nis, squared / bound);
    return 0;
}
