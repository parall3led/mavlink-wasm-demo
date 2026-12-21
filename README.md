# mavlink-wasm-demo

[![CI](https://github.com/parall3led/mavlink-wasm-demo/actions/workflows/ci.yml/badge.svg)](https://github.com/parall3led/mavlink-wasm-demo/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

[![demo screenshot — figure-8 trail with live altitude plot, hex byte ticker, and parsed-message log](docs/screenshot.png)](https://parall3led.github.io/mavlink-wasm-demo/)

A C++17 MAVLink v2 parser, compiled to **WebAssembly**, decoding a live byte
stream in your browser — the same `mavlink_v2.hpp` that runs on an
[STM32U585 firmware](https://github.com/parall3led/mavlink-arduino-unoq) and
through the [unit test suite](https://github.com/parall3led/mavlink-arduino-unoq/blob/main/tests/test_mavlink_v2.cpp).
One header, four targets: the STM32 firmware, its native tests, the host tools
(`gen_stream`, `tum_to_mavlink`) and WASM.

## 🚀 [Live demo →](https://parall3led.github.io/mavlink-wasm-demo/)

Three pre-recorded MAVLink v2 streams toggle in the UI — figure-8 (aggressive,
40 s), indoor waypoints (VIO-like, 60 s), hover + translate (static-init
stress, 25 s). Each is 50 Hz `LOCAL_POSITION_NED` interleaved with 1 Hz
heartbeats and 2 Hz pings. The page feeds every byte through the WASM parser,
plots a rolling trail of up to 6,000 positions and counts CRC-valid frames.
Playback uses a byte budget of 2,000 bytes per second at 1×. The displayed
rates measure playback throughput, so they change with the speed control.

## Trajectory Lab

[Open the lab source and integration guide](trajectory-lab/README.md).
Explore clock offset, noise, dropped measurements, drift and alignment with
a built-in path or local CSV and TUM recordings. Use `make lab-offline` to
create a standalone HTML file. ROS 2 and C++ adapters are included.

## Replay an actual VIO run

The streams above are synthetic. To swap in output from a real
visual-inertial estimator, feed a TUM-format trajectory through the included
converter:

```bash
make tools                                      # builds build/tum_to_mavlink
./build/tum_to_mavlink my_openvins_run.tum stream_openvins.bin
./build/tum_to_mavlink --odometry my_openvins_run.tum odometry.bin   # ODOMETRY (331)
```

`make tools` also builds `build/eskf_sim`, which runs the repository's
error-state Kalman filter ([src/eskf.hpp](src/eskf.hpp)) on a simulated IMU
and position fixes and writes truth and a 20-column estimate with covariance.
A Monte Carlo test checks the filter's consistency. The same filter runs in
Trajectory Lab through `eskf_wasm.js`.

`--odometry` writes ODOMETRY messages with the original microsecond
timestamps, attitude, body-frame velocity and rates, the pose covariance from
20-column OpenVINS `ov_eval` files, and a reset counter. Trajectory Lab scores
attitude error and covariance consistency from these files.

Choose **Open .bin** or drop the converted file onto the demo. Files up to
32 MiB are processed in the browser. The converter preserves the input axes.
The plot interprets X as north, Y as east and Z as down, so transform other
coordinate systems before conversion if geographic orientation matters.

TUM format is what [`ov_msckf_replay`](https://github.com/parall3led/openvins-d455-macos)
emits with `--tum`, and what every EuRoC / TUM-VI benchmark publishes. Its
stdout, the binary result stream, opens in Trajectory Lab directly and keeps
the covariance, resets and online calibration.

## Bench testing a D455 without motion capture

[The no-mocap protocol](docs/no-mocap-protocol.md) scores a D455 running
OpenVINS from loops onto a taped mark, a measured line and a mark halfway round
a long loop. Three tools go with it:

- `build/synth_d455` renders synthetic D455 recordings (OVSS v1) of every
  bench route with exact ground truth; `tools/rehearse.sh` runs them through a
  local `ov_msckf_replay` and scores them. [The rehearsal](docs/rehearsal.md)
  found the static-init gate that refused an upright D455, the start-up shake
  the initializer needs, that loops hide 3% scale errors, and that online
  calibration recovers a wrong camera-IMU calibration to 0.15°, 1 cm and
  0.2 ms.
- `tools/preflight.mjs` checks a recording against the estimator config
  before a session.
- `tools/bench.mjs` scores a session from the replay's result streams, prints
  the session record and writes the calibration the loops converged to.

## Why this exists

A resume bullet that says "wrote a MAVLink parser from scratch" is a claim.
A live link that shows the exact same parser running in a browser, correctly
decoding a stream, with the code one click away, is a receipt.

It also makes a real engineering point: because the encode/decode logic is a
header-only library with no OS dependencies, the same source file is the
single source of truth for the firmware, the host ping program, the Linux
CI test runner, and this page. If a byte layout changes anywhere, every
target breaks at compile time. That's the kind of invariant you want in a
GCS stack.

## Shape of the build

```
mavlink_v2.hpp  ── #include ──┬─► mavlink_pingpong.ino     (firmware, STM32+Zephyr)
                              ├─► mavlink_ping_host.cpp    (host, POSIX)
                              ├─► test_mavlink_v2.cpp      (unit tests, CI)
                              ├─► gen_stream.cpp           (demo stream recorder)
                              └─► mavlink_wasm.cpp         (WASM binding, this repo)
```

The last two live here; the first three live in the
[mavlink-arduino-unoq](https://github.com/parall3led/mavlink-arduino-unoq) repo.
The vendored `src/mavlink_v2.hpp` in this repo is byte-identical to the one there.

## Build

```bash
# deps: a modern C++17 compiler + emscripten (brew install emscripten)
make          # build the parser, sample streams and TUM converter
make test     # replay math, frame counts, CRC recovery and TUM roundtrip
```

Served files are flat at repo root for GitHub Pages:

| File | What |
| --- | --- |
| `index.html` / `style.css` / `main.js` / `replay.js` | UI |
| `stream_figure8.bin` / `stream_waypoints.bin` / `stream_hover.bin` | pre-recorded MAVLink v2 streams (~50-125 KB each) |
| `mavlink_wasm.js` / `mavlink_wasm.wasm` | parser compiled to WASM (~1.6 KB `.wasm`) |
| `eskf_wasm.js` / `eskf_wasm.wasm` | error-state Kalman filter compiled to WASM for Trajectory Lab (~38 KB `.wasm`) |
| `src/tum_to_mavlink.cpp` | converter: TUM trajectory → MAVLink byte stream (LOCAL_POSITION_NED or ODOMETRY) |
| `src/eskf.hpp` / `src/eskf_sim.cpp` | 15-state error-state Kalman filter and its simulator |
| `examples/` | filter runs (truth, steady, 5 s fix outage) for Trajectory Lab |

## Docker on macOS

Start your Docker runtime once with `colima start` if you use Colima.
From this directory, run `make docker-test` to build the native TUM converter
and test the checked-in WASM bundle with Node and Chromium. The container
uses its own Linux dependencies. It does not need a camera or a host Node
installation. The Emscripten rebuild remains a separate CI check.

Run `make docker-preview` and open http://127.0.0.1:8080. Stop the preview
with Ctrl-C. Rebuild after editing the source. The preview image contains
only static site assets.

## Local preview

```bash
python3 -m http.server 8080
# open http://localhost:8080
```

## Browser checks

Run `npm ci`, `npx playwright install chromium` and `npm run test:browser`.
CI exercises the checked-in Pages assets before rebuilding them from scratch and repeating the parser and browser checks.

## License

MIT — see [LICENSE](LICENSE).

## Evaluate a recording

Open **Compare a trajectory with ground truth** on localhost or HTTPS.
Select the estimate (.tum or a converted .bin) and independent reference (.tum).
The evaluation uses the full recording independently of playback. Download
the JSON report for input SHA-256 hashes, alignment, coverage and sample errors.

See [the experiment protocol](docs/experiment.md) for clock conventions,
alignment, reproducibility checks and limitations.

## Telemetry diagnostics

The browser now includes an optional diagnostics panel alongside the original
trajectory replay:

- **Read-only Web Serial:** connect to a MAVLink telemetry UART from a
  supported Chromium browser on HTTPS or localhost. The page requests a port
  only after a user click and never sends bytes to the vehicle.
- **Frame inspector:** inspect source IDs, sequence, message ID, payload length,
  decoded fields for HEARTBEAT / PING / LOCAL_POSITION_NED, and raw payload hex.
- **Fault injection:** replay a bundled stream while deterministically flipping
  bits and/or dropping bytes, then compare valid frames recovered against a
  clean baseline.

The diagnostics panel uses a separate instance of the same WASM parser, so
live input and fault tests do not disturb the animated demo replay. The parser
currently validates the four message IDs listed in `src/mavlink_v2.hpp`;
it is not a full generated MAVLink dialect parser. Unknown message IDs use no
CRC_EXTRA in this minimal implementation and therefore should not be treated
as independently validated MAVLink traffic. Signed frames are not supported.
Web Serial is receive-only; UDP input requires a local bridge and is not
implemented in this browser-only build.
