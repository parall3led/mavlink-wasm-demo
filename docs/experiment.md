# VIN-ONE position evaluation protocol

## Evidence to collect

1. Record the D455 profile, device firmware, camera intrinsics, IMU noise model,
   camera-to-IMU transform, clock convention and calibration provenance. Save
   the actual OpenVINS configuration and software revisions with the run.
   Mark factory or example values explicitly. A stationary smoke test cannot
   establish extrinsics or timing calibration.
2. Capture a timestamped OVSS camera and IMU stream. Keep the original bytes
   and a manifest of SHA-256 hashes. Inspect clock overlap, monotonicity,
   cadence, dropped samples and image variation before replay. The tripod test
   discards its recording and is only a readiness check.
3. Record independent ground truth for the same physical point, for example
   a calibrated motion-capture rigid body transformed to the IMU origin.
   Measure the clock offset independently. Log synchronization uncertainty.
   Keep the reference out of estimation. For a static run report stationary
   drift separately. A stationary run cannot establish accuracy in motion.
4. Replay the same bytes with a frozen configuration. Save replay logs,
   initialization time, resets, failed intervals and the original trajectory.

```sh
ov_msckf_replay config/rs_d455/estimator_config.yaml --tum estimate.tum < run.ovss > results.bin
./build/tum_to_mavlink estimate.tum estimate.bin
```

5. Evaluate both estimate files against the same reference. Compare their
   errors and coverage to isolate transport rounding. Archive the inputs,
   manifests and both reports. Publish imagery only with permission.

## Metric definition

TUM rows contain seconds, XYZ in metres, and quaternion XYZW. This version
evaluates translation only. Convert both inputs to the same axis convention,
handedness and vertical direction first. The MAVLink converter preserves XYZ
and resets time to zero at the earliest estimate. For .bin, add that original
start time to the independently measured offset. The decoder accepts full
28-byte LOCAL_POSITION_NED payloads from one system/component. Time is
quantized to milliseconds and positions to float32. Duplicate or decreasing
timestamps are rejected. Use a single uninterrupted run.

For each estimate, add the specified offset and linearly interpolate the
reference at that instant. Exact matches are accepted. No extrapolation is
performed. Reference intervals longer than the selected gap (default 0.1 s)
are excluded from interpolation. Coverage is matched estimates divided by
all decoded estimates. It cannot reveal time missing from the estimate itself.
Report reference duration and tracking outages independently.

Use **None** for an already registered frame, **First position** to subtract
a constant origin difference, or **Yaw + translation** to minimize squared
position residuals over all matched pairs with a rotation about Z and a
3D translation. Scale stays fixed. The fitted transform uses the full run
and can hide a constant heading or origin error. Report the unaligned result
alongside any aligned result. Do not compare runs with different evaluation
settings without explaining the difference.

With estimator resets, from a `# reset` line, a CSV `reset` column or an
ODOMETRY reset counter, each segment between resets is fitted separately.
Report the number of segments with the result.

For each matched point the error is the Euclidean distance in metres.
RMSE is the square root of the sample mean squared distance. P95 uses the
nearest rank rounded up. Maximum error is the largest distance. Samples
are weighted equally. No outlier rejection or automatic time search is used.
The chart shows horizontal projections, while metrics include all three axes.

When both inputs carry attitude, the attitude error is the angle of the
relative rotation between the fitted estimate attitude and the slerp-interpolated
reference, in degrees. When the estimate carries a position covariance, NEES is
eᵀ(R C Rᵀ)⁻¹e for the 3D error e, the covariance C and the fitted yaw rotation R.
Matrices that are not positive definite are skipped. The lab reports the mean
and the fraction at or below the chi-square 95% value for three degrees of
freedom, 7.81.

## Reproducible software baseline

Run `make test`. The converter test compares a two-pose TUM fixture to its
decoded MAVLink positions with a known 10 s clock offset. The expected result
is two matched poses and zero RMSE. Another test injects a 5 m error into
one of three samples and expects RMSE sqrt(25/3) m. These tests verify the
calculation and transport. No physical navigation accuracy is claimed.
