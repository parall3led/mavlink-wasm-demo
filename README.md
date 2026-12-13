# mavlink-wasm-demo

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

A C++17 MAVLink v2 parser, compiled to **WebAssembly**, decoding a live byte
stream in your browser — the same `mavlink_v2.hpp` that runs on an
[STM32U585 firmware](https://github.com/parall3led/mavlink-arduino-unoq) and
through the [unit test suite](https://github.com/parall3led/mavlink-arduino-unoq/blob/main/tests/test_mavlink_v2.cpp).
One header, three targets: embedded, native tests, and WASM.

## 🚀 [Live demo →](https://parall3led.github.io/mavlink-wasm-demo/)

The page loads an 83 KB pre-recorded stream (a drone flying a figure-8 at
~2 m altitude for 40 s, 50 Hz position updates interleaved with 1 Hz
heartbeats and 2 Hz pings), feeds it byte-by-byte into the WASM parser, and
plots every `LOCAL_POSITION_NED` frame it recovers. If any CRC fails the
"CRC fail" counter ticks up.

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
make          # produces stream.bin + mavlink_wasm.js + mavlink_wasm.wasm
```

Served files are flat at repo root for GitHub Pages:

| File | What |
| --- | --- |
| `index.html` / `style.css` / `main.js` | UI |
| `stream.bin` | pre-recorded MAVLink v2 byte stream (~82 KB) |
| `mavlink_wasm.js` / `mavlink_wasm.wasm` | parser compiled to WASM (~1.6 KB `.wasm`) |

## Local preview

```bash
python3 -m http.server 8080
# open http://localhost:8080
```

## License

MIT — see [LICENSE](LICENSE).
