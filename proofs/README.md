# Proofs

Symbolic proofs, checked by sympy, of the formulas the code relies on. Each
script reads the formulas out of the source where it can, so a change to the
code that breaks a formula breaks its proof.

```sh
pip install sympy==1.14.0
make proofs            # or: python3 proofs/run.py
```

| Script | Claim | Code |
| --- | --- | --- |
| `yaw_alignment.py` | The yaw-and-translation fit, psi = atan2(C, D) and t = q̄ − R p̄, is the unique global least-squares minimizer of the 4-DOF alignment cost when hypot(C, D) > 0. | `fit()` in `evaluation.mjs` |
| `rigid_alignment.py` | Horn's method: Σ qᵢ·R pᵢ = quatᵀ N quat with N as coded, so the best rotation is N's top eigenvector; the quaternion rotation is proper (det +1, never a reflection); the best rotation does not depend on scale, and the best scale is the top eigenvalue over Σ\|pᵢ\|². | `fitRigid()` in `evaluation.mjs`; `tests/alignment.mjs` checks the implementation |
| `covariance.py` | The rotated covariance entries are R C Rᵀ, the Cholesky formulas recover L from C = L Lᵀ, the forward substitution gives eᵀC⁻¹e, and the plotted bound is the 95% ellipsoid radius along the error. | `nees()` in `evaluation.mjs` |
| `inertial_drift.py` | From a perfect start, inertial-only position error per horizontal axis has variance g²σ_g²t⁵/20 + g²σ_bg²t⁷/252 + σ_a²t³/3 + σ_ba²t⁵/20, and the vertical axis σ_a²t³/3 + σ_ba²t⁵/20. The 95% horizontal radius is 2.4477 σ_h. | `outageLaw()`, `outageRadius()` and `outageHold()` in `trajectory-lab/model.mjs`; `tests/metrics.mjs` checks them against 1,500 simulated outages |
| `observability.py` | At rest, the observability matrix of position fixes has rank 11 of 15. Its null space is heading, the gyro's z bias, and two tilt/accelerometer-bias pairs that leave the specific force unchanged. | `src/eskf_observability.hpp`; `tests/eskf_test.cpp` checks the same directions on the coded transition |
| `constants.py` | `CHI2_3DOF_95` is the 95% quantile of chi-square with 3 degrees of freedom to 1e-14. | `evaluation.mjs` |

Two numerical checks complement them in `tests/eskf_test.cpp`:

- **Jacobian.** The filter's analytic transition F is compared with a
  central-difference Jacobian of the exact discrete step, using the filter's
  own ⊕ and ⊖. The gap shrinks by 4.00× each time dt halves, which proves F
  is exact to first order. As a negative control, one flipped sign makes the
  gap shrink by only 2×.
- **Consistency.** Monte Carlo NEES and NIS average 3 and stay inside the
  95% chi-square interval.
- **Observability.** The Gramian of position fixes over 4 s has rank 11 at
  rest and at constant velocity, 12 in a level turn (heading becomes
  observable) and 15 on the figure eight. The four predicted null directions
  leak less than 1e-14 at rest.
- **Efficiency.** Monte Carlo mean squared error equals the posterior
  Cramér–Rao bound to within 1% (0.999× position, 0.993× attitude), and a
  filter given a quarter of the true IMU noise sits at 1.93×.

What a proof here does not cover: the inertial drift law assumes small angles,
specific force g along Z and a perfect state when vision drops. The tests
compare it with the lab's simulation, which drops those assumptions.
