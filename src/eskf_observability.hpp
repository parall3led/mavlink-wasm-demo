// eskf_observability.hpp — which error states position fixes can determine.
//
// For the linearized error state, a direction d is unobservable over a window
// when no fix ever sees it: H Phi_k d = 0 for every fix k, where Phi_k is the
// product of transitions F since the window began. Equivalently d is in the
// null space of the observability Gramian G = sum_k Phi_k^T H^T H Phi_k.
// The rank of G counts the observable directions. Noise-free, so this is a
// property of the motion, not of any estimator.

#pragma once

#include "eskf.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace eskf {

struct Eigen15 {
    std::array<double, 15> values;  // largest first
    Cov vectors;                    // column j belongs to values[j]
};

// Cyclic Jacobi eigen-decomposition of a symmetric 15x15 matrix.
inline Eigen15 symmetric_eigen(Cov A) {
    Cov V{};
    for (size_t i = 0; i < 15; i++) V[i][i] = 1;
    for (int sweep = 0; sweep < 100; sweep++) {
        double off = 0, size = 0;
        for (size_t i = 0; i < 15; i++)
            for (size_t j = 0; j < 15; j++) (i == j ? size : off) += A[i][j] * A[i][j];
        if (off <= 1e-32 * (size + off)) break;
        for (size_t p = 0; p < 14; p++)
            for (size_t q = p + 1; q < 15; q++) {
                if (A[p][q] == 0) continue;
                const double theta = (A[q][q] - A[p][p]) / (2 * A[p][q]);
                const double t = (theta >= 0 ? 1.0 : -1.0) / (std::abs(theta) + std::hypot(theta, 1.0));
                const double c = 1 / std::hypot(t, 1.0), s = t * c;
                for (size_t k = 0; k < 15; k++) {
                    const double akp = A[k][p], akq = A[k][q];
                    A[k][p] = c * akp - s * akq;
                    A[k][q] = s * akp + c * akq;
                }
                for (size_t k = 0; k < 15; k++) {
                    const double apk = A[p][k], aqk = A[q][k];
                    A[p][k] = c * apk - s * aqk;
                    A[q][k] = s * apk + c * aqk;
                }
                for (size_t k = 0; k < 15; k++) {
                    const double vkp = V[k][p], vkq = V[k][q];
                    V[k][p] = c * vkp - s * vkq;
                    V[k][q] = s * vkp + c * vkq;
                }
            }
    }
    std::array<size_t, 15> order;
    for (size_t i = 0; i < 15; i++) order[i] = i;
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return A[a][a] > A[b][b]; });
    Eigen15 e{};
    for (size_t j = 0; j < 15; j++) {
        e.values[j] = A[order[j]][order[j]];
        for (size_t i = 0; i < 15; i++) e.vectors[i][j] = V[i][order[j]];
    }
    return e;
}

// One IMU step along a reference motion: the true state and noise-free inputs.
struct Step {
    State x;
    Vec3 gyro, accel;
};

// Observability Gramian of position fixes every `fix_every` steps, for the
// error state at the first step.
inline Cov gramian(const std::vector<Step>& steps, double dt, int fix_every) {
    Cov G{}, Phi{};
    for (size_t i = 0; i < 15; i++) Phi[i][i] = 1;
    for (size_t k = 0; k < steps.size(); k++) {
        if (k > 0 && k % fix_every == 0)
            for (size_t i = 0; i < 15; i++)
                for (size_t j = 0; j < 15; j++)
                    for (size_t r = 0; r < 3; r++) G[i][j] += Phi[r][i] * Phi[r][j];
        Phi = Filter::multiply(Filter::transition(steps[k].x, steps[k].gyro, steps[k].accel, dt), Phi);
    }
    return G;
}

// Count of eigenvalues above `tolerance` times the largest.
inline int rank(const Eigen15& e, double tolerance = 1e-12) {
    int r = 0;
    for (double v : e.values) r += v > tolerance * e.values[0];
    return r;
}

}  // namespace eskf
