# Scoring a VIO setup without motion capture

A bench protocol for a D455 (or Board Rev 1) running OpenVINS when no
motion-capture system is available. It uses the End-to-start gap in
Trajectory Lab, which needs no reference, and a tape measure for scale.
Every number it gives is a property of this unit, calibration, configuration
and route, so keep all four fixed when comparing.

## Prepare once

1. **A repeatable start pose.** Tape an X on the floor and build a simple
   cradle (cardboard, a 3D-printed block) that holds the camera at the same
   height and heading each time. A repeatable heading matters as much as the
   position, because yaw is unobservable to VIO.
2. **Routes.** Mark a closed loop of about 20 m and another of about 50 m that
   both end back on the X, plus a straight 10 m line along a tape measure.
   Prefer textured walls and steady lighting for the baseline; add hard
   conditions later as separate runs.
3. **Frozen software.** Record the OpenVINS revision, estimator config, the
   IMU noise YAML from [ovss-imu-cal](https://github.com/parall3led/ovss-imu-cal)
   and the camera-IMU calibration file with every session. Change one of them
   at a time.

## Runs

| Run | How | What it measures |
| --- | --- | --- |
| Stationary | 60 s in the cradle, no motion | Drift while still. Compare `try_zupt` on and off. |
| Loop 20 m × 3 | Walk the loop at a steady pace, back into the cradle | End-to-start gap as % of path |
| Loop 50 m × 3 | Same, longer | Whether the % holds with distance |
| Line 10 m × 3 | Start on the tape's zero, stop at 10 m | Scale: gap ÷ 10 m − 1 |
| Outage | A loop with the lens covered for 2 s halfway | Real dropout cost versus the lab's outage model |

Repeat each run three times and report the median and the spread. One run is
one draw.

## Export and import

```sh
ov_msckf_replay config/rs_d455/estimator_config.yaml --tum loop20_a.tum < loop20_a.ovss > /dev/null
```

If the estimator reinitializes during a run, add a `# reset` line before the
first pose after the restart. Then open Trajectory Lab, choose **Import**,
and select the `.tum` file as the reference with no estimate. The lab scores
the recording against itself, so position errors read zero and the
quality row carries the result:

- **End-to-start gap** for loops: metres and % of path length.
- For the 10 m line, the gap is the measured length. 9.85 m means −1.5% scale.
- **Vision outage** with your YAML loaded predicts the cost of the 2 s
  dropout. Compare it with the real covered-lens run.

To keep attitude, covariance and resets in one file, convert first with
`./build/tum_to_mavlink --odometry loop20_a.tum loop20_a.bin` and import the
`.bin`.

## Reading the numbers

- [openvins-d455-macos](https://github.com/parall3led/openvins-d455-macos/blob/main/NEXT_STEPS.md)
  expects under 10 cm over 50 m, about 0.2%, once the unit has its own Kalibr
  calibration. Treat a gap of several percent as a calibration problem first:
  camera-IMU extrinsics, time offset or IMU noise.
- The gap measures the end point only. A route can wander and still close.
  When a reference becomes available, drift per distance and the held-out
  fit describe the whole path.
- Scale errors show up on the line, not on loops: a loop closes at any scale.
- Report the median gap of three repeats, the spread, the configuration and
  calibration files, and the date. Keep the `.ovss` recordings so every
  number can be replayed after a change.

## Session record

| Date | Unit | Calibration | Config rev | Run | Gap (m) | % of path | Notes |
| --- | --- | --- | --- | --- | ---: | ---: | --- |
| | | | | | | | |
