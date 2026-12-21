# Rehearsing the bench session

Before the D455 goes on the bench, every run of the
[no-mocap protocol](no-mocap-protocol.md) was rehearsed with synthetic
recordings whose answer is known. [`synth_d455`](../src/synth_d455.cpp)
renders a textured room through the camera described by the D455 Kalibr
files, rigidly attached to an IMU with the noise its YAML states, carried
along each bench route by a walking person. It writes the OVSS v1 stream that
`d455_ovss_producer` writes. The stream went through the real
`ov_msckf_replay`, built at the OpenVINS revision that
[openvins-d455-macos](https://github.com/parall3led/openvins-d455-macos)
pins (zauberflote1/open_vins 420c565) with that repo's patches and its
`rs_d455` configuration. [`tools/bench.mjs`](../tools/bench.mjs) then scored
it exactly as it will score the hardware, and against the truth.

```sh
tools/rehearse.sh open_vins/build open_vins/config/rs_d455 rehearsal/   # all conditions, about an hour on 2 cores
tools/rehearse.sh open_vins/build open_vins/config/rs_d455 rehearsal/ base mark
```

Every condition ran three repeats (seeds 1–3). Numbers are medians with the
range in brackets.

## What the synthetic unit is, and is not

The camera is the `rs_d455` calibration (848×480 colour, pinhole radtan) with
global shutter and a 5 ms exposure; the IMU is 200 Hz with white noise and
bias random walk at exactly the YAML densities. The room is rich in corners,
lit evenly and never moves. There is no motion blur, rolling shutter, auto
exposure, lens dirt, clock jitter, IMU scale error or temperature drift. So
these numbers are a **best case**: the hardware will do worse, and the
interesting question at the bench is by how much and why.

Each route starts with 3 s still, a 1.5 s hand shake (3 cm lift, 1.5 cm and
3° wobble at 3 Hz), 1 s still, the walk (1.2 m/s mean, 1.8 Hz step bob and
sway), and 3 s still at the end. [tests/synth.mjs](../tests/synth.mjs)
integrates noise-free IMU output back to the truth and checks that the error
falls four times per doubling of the IMU rate, so the samples are the
derivatives of the path the camera follows.

## Found before any hardware

**1. An upright D455 never initialized.** At the pinned revision the static
initializer has its own tilt gate, `init_static_gravity_max_angle` (default
5°), measured from the IMU's −z axis; the `init_gravity_max_angle: 45` that
patch 0002 sets no longer reaches it. The D455 IMU is y-down, so the replay
logged `gravity direction check failed! tilt 83.1 deg > static max 5.0 deg`
on every attempt. With `init_static_gravity_max_angle: 180.0` every route
initializes. The fix is
[openvins-d455-macos#4](https://github.com/parall3led/openvins-d455-macos/pull/4),
and [`tools/preflight.mjs`](../tools/preflight.mjs) checks it on any
recording.

**2. A smooth start never initializes.** The static initializer waits for the
accelerometer's spread over the newest second to pass `init_imu_thresh`
(1.5 m/s²) right after a still window. Walking off smoothly reached 0.94–1.48
and the run never initialized. Every protocol run now starts with a shake in
the cradle; preflight reports whether a recording has the jolt.

**3. Standing still without zero-velocity updates drifts tens of metres.**

| Stationary, 60 s | Max drift | IMU only |
| --- | ---: | ---: |
| `try_zupt: false` | 101 m (54 to 114) | 61.7 s, all of it |
| `try_zupt: true` | 0.039 m (0.038 to 0.052) | 62.3 s, held by 64.1 s of zero-velocity updates |

A camera that does not move gives no parallax, so no feature is ever
triangulated and the filter runs on the IMU alone. That is the estimator, not
the hardware. But zero-velocity updates are not free on moving runs:

| 20 m loop | Gap | Scale against truth | Truth RMSE |
| --- | ---: | ---: | ---: |
| `try_zupt: false` | 0.37% (0.29 to 0.47%) | −0.2 to +0.3% | 0.035 m |
| `try_zupt: true` | 1.71% (1.45 to 1.73%) | −2.8 to −2.1% | 0.157 m |

With `try_zupt: true`, updates fired while the walk was starting slowly, froze
the state while the camera was already moving, and left 2–3% of scale error in
all three repeats. Use it for the stationary set only.

**4. A loop closes at any scale.**

| Perfect calibration | Gap | Scale against truth | Truth RMSE |
| --- | ---: | ---: | ---: |
| 20 m loop | 0.076 m, 0.37% (0.29 to 0.47%) | −0.2 to +0.3% | 0.035 m |
| 50 m loop | 0.258 m, 0.50% (0.19 to 0.53%) | **+2.6 to +3.7%** | 0.230 m |
| 10 m line | 10.100 m | +0.61 to +1.00% (scorer); +0.8 to +1.4% (fit) | 0.050 m |
| 50 m loop, 3 s stop on a mark | 0.17 to 0.35% | mark: +1.47, +2.26, +1.44%; truth: +1.63, +2.49, +1.48% | 0.15 to 0.22 m |

The 50 m loops were 2.6–3.7% too large and still closed to half a percent:
the gap cannot see scale. (Probably scale drift over long, steady stretches
with few accelerations; the rehearsal does not isolate the cause.) A stop of a few
seconds on a second mark straight across the loop, at a laser-measured
distance, measures scale on the loop itself: the scorer read the out and back
legs and agreed with the truth within 0.25 points. With perfect calibration,
the gap over 50 m was 10–28 cm, not the "under 10 cm" that
`NEXT_STEPS.md` expects.

**5. Online calibration absorbs a moderately wrong YAML, and reports it.** The
configuration estimates the camera-IMU extrinsics, time offset and intrinsics
online. With the true unit off its YAML by one error at a time:

| Condition | 20 m loop gap | 10 m line scale | Online calibration moved (loops) | Converged vs truth (loops) |
| --- | ---: | ---: | --- | --- |
| Perfect | 0.37% (0.29 to 0.47%) | +1.00% (+0.61 to +1.00%) | ≤ 0.09°, 0.7 cm, 0.14 ms | the same |
| Rotation 2° | 0.38% (0.17 to 0.40%) | −0.23% (−1.31 to +0.25%) | 1.88 to 2.01° | ≤ 0.14°, 1.0 cm, 0.22 ms |
| Translation 3 cm | 0.27% (0.14 to 0.30%) | +0.81% (−0.40 to +1.16%) | 2.9 to 3.7 cm | ≤ 0.15°, 0.7 cm, 0.20 ms |
| Time offset 10 ms | 0.38% (0.30 to 0.39%) | +0.56% (+0.35 to +0.67%) | 9.82 to 9.99 ms | ≤ 0.09°, 0.7 cm, 0.18 ms |
| Focal length 3% | 0.31% (0.31 to 0.46%) | −0.51% (−0.82 to −0.36%) | fx 416.9 → 429.2 (true 429.4) | |

None of these errors shows in the bench numbers. The result stream carries
the calibration in every state, so the scorer reports how far it moved and
writes the converged values in Kalibr form; on loops they landed within
0.15°, 1 cm and 0.22 ms of each run's truth (lines are weaker: 0.44°, 2.3 cm).

**6. A YAML from another unit diverges, and one recalibrated pass fixes it.**
With 8°, 8 cm, 30 ms and 5% focal off at once (the `far` condition draws a
different error direction for each repeat; `twopass` keeps one unit for all):

| 8°, 8 cm, 30 ms, 5% off | Runs |
| --- | --- |
| `far`: 20 m loops | gap 0.99%, 25.97%, 3.19%; one diverged (18.6 m) |
| `far`: 10 m lines | scale +573%, +1.15%, +21.6% |
| `twopass`, first pass: 20 m loops | gap 0.75%, 0.74%, 1.74% |
| Same recordings, YAML from those loops: 20 m loops | 0.35% (0.33 to 0.51%), truth RMSE 0.046 m |
| Same unit, YAML from those loops: 10 m lines | −0.02% (−0.09 to +0.35%), truth RMSE 0.027 m |

Loops that held together converged to the unit's errors: 7.7–8.2° of the 8°
and 29.8–30.2 ms of the 30 ms. `bench.mjs --imucam ... --write-imucam` wrote
the medians of the first pass into a corrected camchain file; it matched the
truth to 0.14°, 2 cm and 0.03 ms. Replayed with
it, the same unit scored like a perfectly calibrated one, and online
calibration then moved only 0.14–0.17°, 1.4–1.6 cm and at most 0.14 ms on the
loops. Record once, calibrate from the session, replay.

**7. An IMU noisier than its YAML breaks the line, not the loop.** With the
true IMU five times noisier than the YAML: 20 m loops 0.42% (0.39 to 0.86%),
10 m lines −11.5% (−29.4 to +0.8%), and the filter's position NEES on lines
4.4 to 354 (3 is honest). Healthy loops with an erratic line scale point at
the IMU noise model: measure it with
[ovss-imu-cal](https://github.com/parall3led/ovss-imu-cal). Preflight
compares the noise at rest with the YAML on every recording.

**8. A 2 s covered lens costs less than the spread between repeats.**

| 20 m loop, lens covered | IMU only (found) | Gap | Law 95%, perfect start | Truth RMSE |
| --- | ---: | ---: | ---: | ---: |
| none | | 0.37% (0.29 to 0.47%) | | 0.035 m |
| 2 s | 2.1 s | 0.26% (0.07 to 0.31%) | 0.012 m | 0.030 m |
| 5 s | 5.1 to 5.2 s | 0.34% (0.19 to 0.62%) | 0.077 m | 0.065 m |
| 10 s | 10.1 to 10.3 s | 0.55 m, 2.58% (2.28 to 10.21%) | 0.39 m | 0.278 m |

The scorer finds the covered window from updates that used fewer than three
features (a covered lens still yields a stray feature now and then). At the
YAML's noise a 2 s cover costs about a centimetre; only the 10 s cover stood
clear of the run-to-run spread, and then by more than the law's best case,
which starts from a perfect state. Pick the cover length so the law's 95%
radius for your measured IMU is several times the plain loop's gap.

## Reading hardware numbers against the rehearsal

| What the bench shows | First suspect |
| --- | --- |
| The run never initializes | the static-init gate or no jolt: run preflight |
| Stationary drift of metres with `try_zupt: false` | nothing: no parallax, the IMU alone |
| Loops near 0.4% at 20 m, lines within about ±1% | as good as the rehearsal: the D455 is behaving |
| Loops a few times worse, calibration moved a lot and consistently | the YAML; write the converged values and replay |
| Calibration moves scattered between repeats, some runs diverging | a YAML far off: replay with the loops that held, then re-score |
| Loops fine, line scale erratic between repeats | IMU noise above the YAML: ovss-imu-cal |
| Loops fine, mark scale off by a few percent | scale drift; compare with the line, try more acceleration |
| Loops a few times worse, calibration barely moved | what online calibration cannot fix: blur (preflight's exposure), texture, light, timing jitter |

The rehearsal's own numbers are the floor these comparisons start from.
