# Scoring a VIO setup without motion capture

A bench protocol for a D455 (or Board Rev 1) running OpenVINS when no
motion-capture system is available. Loops back onto a taped mark give a score
that needs no reference, a tape or laser measure gives scale, and the
estimator's own online calibration says how far the camera-IMU calibration is
off. Every number is a property of this unit, calibration, configuration and
route, so keep all four fixed when comparing.

Every step below was rehearsed with synthetic recordings run through the real
replay; [rehearsal.md](rehearsal.md) has the results and the numbers a
healthy setup should reach.

## Prepare once

1. **A repeatable start pose.** Tape an X on the floor and build a simple
   cradle (cardboard, a 3D-printed block) that holds the camera at the same
   height and heading each time. A repeatable heading matters as much as the
   position, because yaw is unobservable to VIO.
2. **Routes.** Mark a closed loop of about 20 m and another of about 50 m that
   both end back on the X, plus a straight 10 m line along a tape measure. On
   the 50 m loop, tape a second mark halfway round, roughly straight across
   from the X, and measure the distance between the two marks with a laser or
   tape: the loop's stop there measures scale, which a loop that closes
   cannot show. Prefer textured walls and steady lighting for the baseline;
   add hard conditions later as separate runs.
3. **Frozen software.** Record the OpenVINS revision, estimator config, the
   IMU noise YAML from [ovss-imu-cal](https://github.com/parall3led/ovss-imu-cal)
   and the camera-IMU calibration file with every session. Change one of them
   at a time.
4. **An estimator that can start upright.** At the OpenVINS revision that
   [openvins-d455-macos](https://github.com/parall3led/openvins-d455-macos)
   pins, the static initializer has its own tilt gate,
   `init_static_gravity_max_angle` (default 5°), measured from the IMU's −z
   axis. The D455 IMU has y down, so an upright camera reads about 83–90° off
   and static initialization is refused every time; `init_gravity_max_angle:
   45` no longer controls this check. Set
   `init_static_gravity_max_angle: 180.0` in `estimator_config.yaml`
   ([openvins-d455-macos#4](https://github.com/parall3led/openvins-d455-macos/pull/4)
   adds it to the config patch). The initializer builds its gravity-aligned
   frame for any attitude; the gate only encodes a drone's mounting.
5. **A dry run, if OpenVINS builds on the machine.**
   [`tools/rehearse.sh`](../tools/rehearse.sh) renders every route below with
   [`synth_d455`](../src/synth_d455.cpp), runs it through the same
   `ov_msckf_replay` and config, and scores it with and without the known
   truth. If the rehearsal does not initialize or score, the bench will not
   either.

## Runs

**Every run starts the same way:** at least 3 s still in the cradle, then a
firm one-to-two-second shake (lift a few centimetres and wobble), set it back,
1 s still, then go. OpenVINS's static initializer waits for a jolt after a
still window: the accelerometer's spread over the newest second must exceed
`init_imu_thresh` (1.5 m/s²) while the image says the camera was still
before. A smooth walk-off reached 0.9–1.5 m/s² in the rehearsal and never
initialized. The scorer measures from the first settled pose after the shake,
so the shake itself is not counted.

| Run | Name | How | What it measures |
| --- | --- | --- | --- |
| Stationary × 3 | `still_a` | Shake, set back, 60 s with no motion, `try_zupt: false` | Drift while still on the IMU alone |
| Stationary × 3 | `still_zupt_a` | The same with `try_zupt: true` | Drift held by zero-velocity updates |
| Loop 20 m × 3 | `loop20_a` | Walk the loop at a steady pace, back into the cradle | End-to-start gap as % of path; online calibration |
| Loop 50 m × 3 | `loop50_a` | The same, stopping 3 s on the halfway mark | Whether the % holds with distance; scale from the mark |
| Line 10 m × 3 | `line10_a` | Start on the tape's zero, stop at 10 m | Scale: gap ÷ 10 m − 1 |
| Outage × 3 | `outage20_a` | A 20 m loop with the lens covered halfway, for the time below | Real dropout cost versus the inertial law |

Keep `try_zupt: false` for every moving run. In the rehearsal,
zero-velocity updates froze the state while a walk was starting, and the 20 m
loops closed to 1.7% instead of 0.37% with 2–3% of scale error. Without them a
camera that does not move gives no parallax, so the stationary run drifts by
metres to tens of metres on the IMU alone (54–114 m in 60 s in the
rehearsal). That is the estimator, not the hardware; the scorer shows it as
"IMU only" time.

**How long to cover the lens.** A cover costs about the inertial law's 95%
radius for that duration, at best. If that is smaller than the spread between
plain loops, the outage disappears in it: at the shipped YAML's IMU noise, a
2 s cover costs about 1 cm, and only a 10 s cover (law 0.39 m) stood out in
the rehearsal. The lab's IMU panel turns a YAML into hold times; pick the
cover so the law's radius is several times the gap of the plain 20 m loops.

Repeat each run three times and report the median and the spread. One run is
one draw.

## Record, check, replay, score

Record each run to a file, so it can be replayed after any change, and keep
the replay's stdout: the result stream carries the standard deviations,
re-initializations, zero-velocity updates, feature counts and online
calibration that the `--tum` file drops.

```sh
d455_ovss_producer > loop20_a.ovss                       # walk the run
node tools/preflight.mjs loop20_a.ovss config/rs_d455/estimator_config.yaml
ov_msckf_replay config/rs_d455/estimator_config.yaml --tum loop20_a.tum < loop20_a.ovss > loop20_a.ovvr
```

Run [preflight](../tools/preflight.mjs) on the first recording of a session,
before walking the rest. It reads the recording without its pixels and
fails or warns on what would waste the session: a stream resolution or
factory intrinsics that do not match the calibration, a colour or IR stream
against the other's calibration, dropped frames, long exposures that blur at
walking speed, IMU rate gaps, no jolt after a still window, an accelerometer
in g, the static-init tilt gate, and IMU noise at rest far from the YAML.

Score a whole session at once. The names say what each run was; repeats share
a name up to `_a`, `_b`, `_c`; `--mark` gives the measured distance from the X
to the halfway mark:

```sh
node tools/bench.mjs --imu config/rs_d455/kalibr_imu_chain.yaml --mark loop50=17.16 \
  --unit "D455 #1" --calibration "shipped" --config "$(git -C open_vins rev-parse --short HEAD)" \
  still_*.ovvr loop20_*.ovvr loop50_*.ovvr line10_*.ovvr outage20_*.ovvr
```

It prints the session record below, one row per run, and a summary per group
with the median and range of the three repeats:

- **Gap** for loops: metres and % of path from the first settled pose after
  the shake to the last pose.
- **Scale** for lines: the gap is the measured length, so 9.85 m reads −1.5%.
  Lines without a length in the name use `--line-length` (default 10 m). For
  loops with `--mark`, the out and back legs to the stop on the mark against
  the measured distance.
- **Max drift** and drift per minute for stationary runs.
- **IMU only** for outage runs: the covered window found from updates that
  used fewer than three features, and the inertial law's 95% radius for that
  long without vision, from the IMU YAML.
- **Calibration moved**: how far online calibration took the camera-IMU
  rotation, translation and time offset from the YAML during the run.
- **Notes**: resets, zero-velocity time, IMU-only time and any warning the
  replay printed.

After the table it gives the calibration the loop runs converged to, in
Kalibr form. When the repeats agree, the YAML is off by about that much.
Write it into a copy of the camchain file and replay the same recordings with
it; in the rehearsal a unit 8°, 8 cm and 30 ms off its YAML went from loops
of 0.7–1.7% and diverging lines to 0.35% and −0.02% in one such pass:

```sh
mkdir -p rs_d455_recal && cp config/rs_d455/*.yaml rs_d455_recal/
node tools/bench.mjs --imucam config/rs_d455/kalibr_imucam_chain.yaml \
  --write-imucam rs_d455_recal/kalibr_imucam_chain.yaml loop20_*.ovvr loop50_*.ovvr > /dev/null
for f in *.ovss; do ov_msckf_replay rs_d455_recal/estimator_config.yaml < "$f" > "recal_${f%.ovss}.ovvr"; done
```

The `recal_` prefix keeps the route in the name, so `recal_loop50_a.ovvr`
scores as a 50 m loop (its mark is `--mark recal_loop50=17.16`); score the
second pass with `--calibration "from session"`. A pass whose
calibration moves only fractions of a degree, a centimetre or so and a
fraction of a millisecond says the YAML now fits.

The `.ovvr` (or the `.tum`) also opens in Trajectory Lab with **Import**, as
the reference with no estimate, to look at the path. Resets need no editing:
the lab and the scorer find them from the stream. To keep attitude,
covariance and resets in a MAVLink file instead, convert the `.tum` with
`./build/tum_to_mavlink --odometry loop20_a.tum loop20_a.bin`.

## Reading the numbers

- With perfect calibration and a synthetic room, the rehearsal reached 0.37%
  (0.29–0.47%) on 20 m loops, 0.50% (0.19–0.53%) on 50 m loops, +0.6% to
  +1.0% on the 10 m line, and 3.9 cm of stationary drift with zero-velocity
  updates. Hardware will not beat that; how far it falls short is the
  measurement. `NEXT_STEPS.md` in openvins-d455-macos expects under 10 cm over
  50 m; the rehearsal's 50 m gaps were 10–28 cm.
- A moderately wrong camera-IMU calibration does not show in the gap: with
  online calibration on, 2°, 3 cm, 10 ms and 3% focal errors all scored like
  a perfect unit, and the calibration report recovered each of them. A gap
  several times the rehearsal's with a small calibration move points at what
  online calibration cannot fix: blur, texture, light, timing jitter, or the
  IMU noise model.
- Loops close at any scale: the rehearsal's 50 m loops were 2.6–3.7% large and
  still closed to 0.5%. Scale comes from the line and the mark.
- Healthy loops with a line scale that jumps between repeats point at an IMU
  noisier than its YAML (rehearsed at 5×: loops 0.42%, lines −29% to +0.8%).
  Preflight compares the noise at rest; ovss-imu-cal measures it properly.
- The gap measures the end point only. A route can wander and still close.
  When a reference becomes available, drift per distance and the held-out
  fit describe the whole path.
- Report the median gap of three repeats, the spread, the configuration and
  calibration files, and the date. Keep the `.ovss` recordings so every
  number can be replayed after a change.

## Session record

| Date | Unit | Calibration | Config rev | Run | Gap (m) | % of path | Notes |
| --- | --- | --- | --- | --- | ---: | ---: | --- |
| | | | | | | | |
