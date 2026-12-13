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

Use unquoted numeric CSV, one pose per row, with a header. Additional
columns are ignored. TUM input uses `t x y z qx qy qz qw` rows. Orientation
is not scored. Use strictly increasing seconds on one clock, metres, the
same physical point, and compatible axes. Transform frames before export.
Split at time resets, estimator reinitializations and frame changes. For
high-resolution stamps subtract a **shared** epoch before converting to
double. Independently zeroing the two recordings erases relative delays.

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

Run `make lab-test` for the offline build, C++ writer roundtrip and seeded
numerical tests. With the repository's Playwright dependencies installed,
run `npm run test:browser` for desktop, offline and narrow-screen smoke checks.
When contributing another format, include a small redistributable fixture,
a unit conversion test and the clock and frame conventions.
