// eskf_wasm.cpp — Emscripten binding for the error-state Kalman filter
//                 simulation, so Trajectory Lab can run it in the browser.
//
// eskf_run returns a malloc'd array of rows, 28 doubles each:
//   t, truth x y z qx qy qz qw, estimate x y z qx qy qz qw,
//   orientation covariance 11 12 13 22 23 33, position covariance 11 12 13 22 23 33,
//   RMS position error allowed by the posterior Cramér-Rao bound (m)
// The caller frees it with eskf_free. Same rows as the eskf_sim CLI.

#include "eskf_sim.hpp"

#include <emscripten/emscripten.h>
#include <cmath>
#include <cstdlib>
#include <vector>

extern "C" {

EMSCRIPTEN_KEEPALIVE double* eskf_run(unsigned seed, double duration, double fix_rate, double fix_sigma,
                                      double outage_start, double outage_end, double accel, double accel_walk,
                                      double gyro, double gyro_walk, double tuning, double rate, int* rows) {
    eskf::SimOptions o;
    o.duration = duration;
    o.fix_rate = fix_rate;
    o.fix_sigma = fix_sigma;
    o.outage_start = outage_start;
    o.outage_end = outage_end;
    o.noise = {accel, accel_walk, gyro, gyro_walk};
    o.tuning = tuning > 0 ? tuning : 1;
    o.output_every = rate > 0 ? std::max(1, static_cast<int>(o.imu_rate / rate)) : 10;
    std::vector<double> out;
    eskf::simulate(seed, o, [&](const eskf::Row& r) {
        const auto& t = r.truth;
        const auto& x = r.estimate;
        out.insert(out.end(), {r.t, t.p[0], t.p[1], t.p[2], t.q.x, t.q.y, t.q.z, t.q.w,
                               x.p[0], x.p[1], x.p[2], x.q.x, x.q.y, x.q.z, x.q.w});
        for (size_t block : {6u, 0u})
            for (size_t i = 0; i < 3; i++)
                for (size_t j = i; j < 3; j++) out.push_back(r.covariance[block + i][block + j]);
        out.push_back(std::sqrt(r.bound[0][0] + r.bound[1][1] + r.bound[2][2]));
    });
    *rows = static_cast<int>(out.size() / 28);
    double* buffer = static_cast<double*>(std::malloc(out.size() * sizeof(double)));
    if (buffer) std::copy(out.begin(), out.end(), buffer);
    return buffer;
}

EMSCRIPTEN_KEEPALIVE void eskf_free(double* buffer) { std::free(buffer); }

}  // extern "C"
