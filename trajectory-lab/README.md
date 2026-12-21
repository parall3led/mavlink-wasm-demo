# Trajectory Lab

A local, MIT-licensed position error workbench for visual-inertial odometry,
wheel odometry, SLAM and motion capture. Works without a device, ROS runtime,
web service, camera model or specific estimator.

## Start

From the project root, run `make lab-offline` with Node.js installed.
Open `build/trajectory-lab.html` in a browser. Alternatively serve the root
with `python3 -m http.server 8080 --bind 127.0.0.1` and visit
`http://127.0.0.1:8080/trajectory-lab/index.html`. The built-in path is a
synthetic 40-second figure eight with 1,201 poses at 30 Hz.

Select an experiment name to isolate it. Move sliders to combine effects.
Change projection, click the error trace, scrub time or play at recorded
speed. The two markers use the nearest matched pair. Spatial plots may
decimate large files. Each metric uses all matched points.

## Exchange format

Import one reference to synthesize an estimate, or a reference and an
independent estimate to compare two sources. Each must contain 3–50,000
poses and be no larger than 16 MiB. Files stay in the browser.

```csv
timestamp,x,y,z
0.000,0,0,0
0.050,0.12,0,0.01
0.100,0.25,0,0.02
```

Use unquoted numeric CSV, one pose per row, with a header. Optional columns
are `qx,qy,qz,qw` for attitude, `pxx,pxy,pxz,pyy,pyz,pzz` for the position
covariance in m², and `reset` for an estimator reset counter. Other columns
are ignored. TUM input uses `t x y z qx qy qz qw` rows. The 20-column
OpenVINS `ov_eval` form, which appends the upper triangles of the orientation
and position covariances, is also accepted. A comment line `# reset` marks an
estimator reset before the next pose.

MAVLink recordings (`.bin`, `.tlog`) may hold LOCAL_POSITION_NED or ODOMETRY
(331) from one system and component. ODOMETRY carries the original
microsecond time, attitude, pose covariance, reset counter and quality. It is
preferred when both messages are present. Poses with quality −1 (failed) are
excluded and counted, and each reset counter change starts a new segment.
Payloads shortened by MAVLink 2 trailing-zero truncation are zero-filled.

Use strictly increasing seconds on one clock, metres, the same physical
point, and compatible axes. Transform frames before export. Split at frame
changes. For high-resolution stamps subtract a **shared** epoch before
converting to double. Independently zeroing the two recordings erases
relative delays.

The result stream that the ROS-free OpenVINS replay (`ov_msckf_replay`,
zauberflote1/open_vins) writes on stdout can be imported as it is, up to
256 MiB: save it with `ov_msckf_replay config.yaml --tum run.tum < run.ovss >
run.ovvr`. It holds more than the `--tum` file: the position standard
deviations (used for NEES; the stream has no off-diagonal terms), the
initialized flag, so re-initializations become resets without editing
anything, zero-velocity updates, and how many features each update used.
The lab names the total zero-velocity time and the IMU-only time (updates
that used fewer than three features) under the run. [openvins.mjs](../openvins.mjs) reads it
and the replay's OVSS input; `resultsToTum` writes the 20-column form.

To produce ODOMETRY from a TUM or OpenVINS file, run
`./build/tum_to_mavlink --odometry estimate.txt estimate.bin`. Axes are copied
unchanged; the frame IDs label them LOCAL_FRD and BODY_FRD.

## C++ and ROS 2

The [C++17 header](../adapters/trajectory_csv.hpp) has no middleware dependencies.
Give the writer one stream and one fixed frame. Use one of these call patterns
per file inside your existing logger. Persist the writer across callbacks.

```cpp
#include "adapters/trajectory_csv.hpp"
#include <fstream>

std::ofstream file("estimate.csv");
trajectory_lab::CsvWriter log_writer(file);
// Plain C++ from a synchronized state update
log_writer.append(seconds, x_m, y_m, z_m);
// Alternatively, for a nav_msgs::msg::Odometry callback
log_writer.odometry(*odom_msg);
// Or for a geometry_msgs::msg::PoseStamped callback
log_writer.pose_stamped(*pose_msg);
```

The ROS helpers read header time and position. They do not subscribe, transform
frames or estimate clock offsets. Serialize writes outside time-critical code.
Catch invalid timestamps and stream errors at the logging boundary. The
integration test uses representative message layouts, not a running ROS graph.

## Experiments and interpretation

| Preset | Effect | Check |
| --- | --- | --- |
| Clock offset | Adds milliseconds to estimate timestamps | A constant-speed track at 2 m/s shifted 500 ms has 1 m error on overlapping times. |
| Sensor noise | Independent Gaussian XYZ position noise, standard deviation in cm per axis | Expected 3D RMS approaches √3 times the per-axis deviation. |
| Dropped samples | Independent per-pose removal probability | A perfect path still has zero matched error after loss. Report retention too. |
| Accumulated drift | Constant velocity bias along X in cm/s | 5 cm/s over 40 s produces 2 m final error. |
| Yaw misalignment | Rotation around the first estimate about Z | Yaw fitting removes a rigid rotation while preserving scale error. |
| Scale error | Every displacement from the first pose stretched by this percentage | Rigid fits leave most of it; Sim(3) removes it exactly and reports scale 1/(1 + k). |
| Vision outage | Inertial-only propagation for this many seconds in the middle of the run | With the ovss-imu-cal example noise, a 5 s outage ends about 0.8 m off (median), 1 s only a few centimetres. |
| Claimed uncertainty | The estimate reports this per-axis standard deviation as its covariance | 4 cm claimed against 12 cm of noise gives mean NEES near 27 instead of 3. |

## Attitude and consistency

When the estimate and reference both carry quaternions, the lab reports the
RMS rotation angle between them after the yaw fit. The reference attitude is
slerp-interpolated. When the estimate carries a position covariance, the lab
reports NEES, the squared Mahalanobis distance of each 3D error, rotated into
the fitted frame. An honest covariance averages 3 and keeps about 95% of
errors inside its own 95% ellipsoid. The dashed line on the error trace is
that ellipsoid's radius along the error direction. Error above the line means
the estimator claimed more certainty than it had.

VIO covariance for global position grows without bound in its unobservable
directions, so read NEES against the alignment used. The samples are
correlated in time, so the 95% figure is descriptive, not a hypothesis test.

## Scoring without motion capture

Two numbers need no external ground truth. The
[bench protocol](../docs/no-mocap-protocol.md) turns them into a repeatable
D455 and OpenVINS test with a taped mark and a tape measure, scored by
`tools/bench.mjs` and [rehearsed](../docs/rehearsal.md) on synthetic
recordings through the real replay.

- **End-to-start gap.** Start and end a run on the same taped mark. The
  distance between the estimate's last and first positions is accumulated
  drift, also shown as a share of the path length. Import the estimate alone;
  the lab uses it as its own reference.
- **Drift per distance.** The mean relative position error over windows of
  travelled distance, as a share of that distance. It ignores where the run
  began and reflects how fast error grows. With a reference it is a
  translation-only relative error; the lab picks up to three standard window
  lengths that fit twice into the run.

## Vision outages from measured IMU noise

**Vision outage** asks what a camera dropout costs with your IMU. The state is
perfect when vision drops, so the result is a best case. Tilt, velocity and
position errors then grow from the four Kalibr noise densities:

```
dθ' = n_g + b_g    dv' = dθ × f + n_a + b_a    dp' = dv
```

`f` is the specific force from the reference motion plus gravity. Tilt
couples gravity into horizontal error, so error grows roughly as t^2.5.

Under the model's own assumptions (small angles, specific force g along Z),
the error has a closed form, proved in
[proofs/inertial_drift.py](../proofs/inertial_drift.py). Per horizontal axis
the variance is g²σ_g²t⁵/20 + g²σ_bg²t⁷/252 + σ_a²t³/3 + σ_ba²t⁵/20, and
along Z σ_a²t³/3 + σ_ba²t⁵/20. The 3D error radius that holds 95% of
outcomes follows from a Rayleigh horizontal part and a Gaussian vertical
part. The lab draws that radius during an outage as a dashed purple line,
and under the IMU name shows how long IMU-only navigation keeps 95% of error
within 10 cm and 1 m. With the default noise that is 1.5 s and 4.1 s. Over
1,500 simulated outages at rest, the simulated spread matches the law to
0.3% horizontally and 2% vertically, and 94.6% of outcomes fall inside the
95% radius. When vision returns,
the position and heading errors remain and later motion turns with the
heading error. Load the YAML that
[ovss-imu-cal](https://github.com/parall3led/ovss-imu-cal) writes from a
stationary capture, or any Kalibr `imu.yaml`, with **Load YAML**. The
default, the ovss-imu-cal README example, is much noisier than typical MEMS
datasheet values, so measured numbers matter.

## A filter to check the checker

`src/eskf.hpp` is a header-only, 15-state error-state Kalman filter in the
form of Solà's quaternion ESKF notes: position, velocity, attitude and both
IMU biases, propagated with a gyro and accelerometer and corrected with
position fixes. `src/eskf_sim.hpp` drives it with a simulated IMU along the
lab's figure eight, using the same Kalibr densities the filter assumes.

`make lab-test` runs `tests/eskf_test.cpp`, a 40-run Monte Carlo consistency
check in the style of Bar-Shalom: average position and attitude NEES stay
near 3 and inside the 95% chi-square interval about 95% of the time, the
innovations average 3, and a 5 s gap in the fixes lets error and covariance
grow together. A wrong Jacobian or noise term fails it.

```sh
make tools
./build/eskf_sim --outage 17.5:22.5 truth.tum estimate.txt   # OpenVINS 20-column output
./build/eskf_sim --tuning 0.25 truth.tum greedy.txt           # assumes a quarter of the IMU noise
```

The same filter is compiled to WebAssembly (`eskf_wasm.js`, about 41 KB).
**Run the filter here** in the import dialog runs it in the browser with the
IMU noise loaded in the lab, a fix rate, fix noise, an outage, a seed and a
tuning factor. With the defaults, the error rises during the 5 s gap, the
filter's own 95% bound rises ahead of it, and NEES stays near 3. Set the
assumed noise below 1× and NEES climbs: the filter is overconfident, which
is the failure the consistency metrics exist to catch. With position-only
fixes the heading is weakly observable, so the attitude covariance and error
grow slowly too. A test checks the WebAssembly build against the native one
row by row.

### What the fixes can and cannot see: observability

`src/eskf_observability.hpp` computes the observability Gramian of position
fixes along a motion. At rest or at constant velocity, 4 of the 15 error
directions are invisible to any estimator: heading, the gyro's z bias, and
two pairs where a tilt and an accelerometer bias cancel in the measured
specific force. A level turn adds horizontal acceleration and makes heading
observable (rank 12); the figure eight makes all 15 observable. Its weakest
direction is still only 1.6e-10 of the strongest, which is why heading
converges slowly in the filter runs. The null space at rest is proved in
[proofs/observability.py](../proofs/observability.py) and checked on the
coded transition in `tests/eskf_test.cpp`. For VIO testing, the takeaway is
that a run needs turns and accelerations, not only straight walking, before
heading and biases can be judged.

### How close to optimal: the Cramér–Rao bound

Beside the filter, the simulator propagates the posterior Cramér–Rao bound
(Tichavský, Muravchik and Nehorai, 1998): the same error-state recursion,
linearized at the true state with noise-free inputs and the true noise
densities. No unbiased estimator of that problem can have a smaller error
covariance on average. **Efficiency** is the mean of squared position error
divided by the bound's mean square error at the same time: 1 means the
filter is as accurate as any estimator can be, above 1 is accuracy left on
the table.

| 40-run Monte Carlo (`tests/eskf_test.cpp`) | Position | Attitude |
| --- | ---: | ---: |
| Filter told the true IMU noise | 0.999× | 0.993× |
| Same, 5 s gap in fixes | 1.03× | 1.08× |
| Filter told a quarter of the IMU noise | 1.93× | 1.81× |

In the lab, filter runs show the bound as a dotted green line (RMS) and the
efficiency of the run on screen plus its 16-seed average. One run of an
efficient filter typically lands between about 0.9 and 1.3, so trust the
seed average. Efficiency is hidden under a fit, which removes error the
bound counts.

## Clock suggestion

When the two speed profiles line up better at another clock shift, the lab
offers it with the peak correlation and an **Apply** button. Speed is
unaffected by rotation and translation, so the search works before any
alignment. It smooths speed over one second, searches ±1 s and is never
applied silently. Large drift or an outage distorts speed and can bias it.

## Rigid and similarity fits

Besides yaw and translation, the lab fits a full rotation and translation
(SE3) or a rotation, translation and scale (Sim3), the standard choices for
stereo or VIO and for monocular runs. Both use Horn's closed form with unit
quaternions: the rotation is the top eigenvector of a 4×4 symmetric matrix
built from the cross-covariance, found by Jacobi rotations, and the scale is
that eigenvalue over the estimate's spread. Unlike an SVD solution, it can
never return a reflection.
[proofs/rigid_alignment.py](../proofs/rigid_alignment.py) proves the method,
and `tests/alignment.mjs` checks the code. It recovers random transforms to
1e-9, no perturbation among 2,000 lowers the fitted cost, and the nested
fits order as Sim3 ≤ SE3 ≤ yaw ≤ origin. A mirrored run still gets a proper
rotation, and collinear runs are reported as unobservable.

## Held-out alignment and intervals

A yaw and translation fit over the whole run sees the errors it is then
scored on, and it can bend a drifting path toward the reference. **Fit on
first N s** fits each segment on its opening seconds only, the way a filter
fixes its frame after initialization, and scores the remaining poses. The
note reports what a whole-run fit would have claimed. On the demo with 6 cm/s
drift and a 10° yaw offset, the whole-run fit reports about 0.69 m and the
5-second fit 1.7 m.

A single seed is a single draw. With noise or loss on, the range under RMSE
comes from rerunning the experiment on up to 32 seeds. Otherwise it is a
moving-block bootstrap with 2-second blocks. Consecutive errors are strongly
correlated, so resampling single poses would give a range several times too
narrow. Either range describes variability, not systematic error.

These are output perturbations. They do not model raw IMU noise propagation or
run the VIO filter again. The simulator rotates first, adds drift and noise,
shifts timestamps and discards poses using a separate random sequence.
The seed is fixed for comparable runs. Reset removes effects and alignment.

Ground truth is interpolated between samples up to 100 ms apart. Exact matches
are kept and no extrapolation occurs. Coverage among retained points and
the fraction of all original estimates matched are separate report fields.
Clock gaps that predate import cannot be counted as simulated drops.
See the [experiment protocol](../docs/experiment.md) for the fitting method,
RMSE and percentile definitions. JSON exports include original tracks,
settings and matched samples. Treat exports as potentially private.

## Test and contribute

Run `make lab-test` for the offline build, the C++ writer roundtrip, the
pymavlink ODOMETRY fixtures, the filter's Monte Carlo consistency check, the
WebAssembly filter parity check and the seeded numerical tests. With the
repository's Playwright dependencies installed, run `npm run test:browser`
for desktop, offline and narrow-screen smoke checks. Set `CHROME_PATH` to use
an installed Chrome instead of Playwright's download. `tools/odometry_fixture.py`
regenerates the MAVLink fixtures with pymavlink.
When contributing another format, include a small redistributable fixture,
a unit conversion test and the clock and frame conventions.
