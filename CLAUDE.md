# Working on this repo

A C++17 MAVLink v2 parser compiled to WebAssembly, with a live demo and Trajectory Lab, a workbench for scoring
visual-inertial odometry. Start with [README.md](README.md) and [trajectory-lab/README.md](trajectory-lab/README.md).

**Pushing to `main` publishes the live demo.** Run every check first.

## Checks
```bash
pip install sympy==1.14.0 && make proofs              # the math, checked symbolically
make lab-test                                         # filter, converter and Trajectory Lab, about half a minute
node --test tests/replay.mjs tests/evaluation.mjs
npm run test:smoke
npm ci && npm run test:browser                        # set CHROME_PATH to use an installed Chrome
```

## Rules
- `src/mavlink_v2.hpp` started as a copy of the one in [mavlink-arduino-unoq](https://github.com/parall3led/mavlink-arduino-unoq)
  and now adds ODOMETRY. Fix the framing, CRC and parser in both repos, and compare them with `diff` before calling them the same.
  The board's sketch has its own copy of the protocol code and doesn't include this header.
- The `.wasm` files and their `.js` loaders are generated. Change the C++ and run `make wasm` with Emscripten 3.1.70. Never edit them.
- The demo runs entirely in the browser. Recordings a visitor opens never leave their computer.
- If you change the filter or a metric, update its proof in `proofs/` and its known-answer test with it.
- The converter keeps the input's axes. State the frame (north-east-down or other) wherever a position is shown.

## What counts as done
- The built-in streams and rehearsals are synthetic. Don't describe their scores as results from a real D455.
- End with what changed, which checks ran, and what was not tested.
- Commits are authored by the person you're working for, under their own GitHub account. Only Mark's go under parall3led.
  Before your first commit, `gh api user --jq .login` shows whose session this is. Set `git config user.name` and `user.email` to match.
  If you can't tell, ask. No co-author trailers.
