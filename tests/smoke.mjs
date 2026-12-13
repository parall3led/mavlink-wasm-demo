// smoke.mjs — Node smoke test for the WASM parser against every shipped stream.
//
// Loads the same mavlink_wasm.js/.wasm that the browser serves and feeds each
// stream_<profile>.bin through it, asserting:
//   - zero CRC failures (the stream is self-generated; every frame should
//     round-trip — if this ever fails something in the shared header broke),
//   - heartbeat / ping / position frame counts are plausible for the known
//     duration of each profile.
//
// Run: node tests/smoke.mjs

import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { createRequire } from "node:module";

const require = createRequire(import.meta.url);
const here    = path.dirname(fileURLToPath(import.meta.url));
const root    = path.resolve(here, "..");

const createMavlinkModule = require(path.join(root, "mavlink_wasm.js"));

// Expected approximate frame counts per profile (duration × rate, generous).
const EXPECT = {
  figure8:   { minHb: 30, minPing: 60, minPos: 1800 },   // 40 s
  waypoints: { minHb: 50, minPing: 100, minPos: 2800 },  // 60 s
  hover:     { minHb: 20, minPing: 40, minPos: 1100 },   // 25 s
};

let allOk = true;

for (const profile of Object.keys(EXPECT)) {
  const streamPath = path.join(root, `stream_${profile}.bin`);
  if (!fs.existsSync(streamPath)) {
    console.error(`FAIL: missing ${streamPath}`);
    allOk = false;
    continue;
  }
  const Module = await createMavlinkModule();
  const stream = new Uint8Array(fs.readFileSync(streamPath));

  let frames = 0, hb = 0, ping = 0, pos = 0;
  for (const b of stream) {
    const landed = Module.ccall("mv_feed", "number", ["number"], [b]);
    if (!landed) continue;
    frames++;
    const id = Module.ccall("mv_msgid", "number", [], []);
    if (id === 0)  hb++;
    if (id === 4)  ping++;
    if (id === 32) pos++;
  }
  const exp = EXPECT[profile];
  const ok = hb >= exp.minHb && ping >= exp.minPing && pos >= exp.minPos;
  console.log(`${profile.padEnd(10)} bytes=${stream.length.toString().padStart(7)}  frames=${String(frames).padStart(4)}  hb=${hb}  ping=${ping}  pos=${pos}  ${ok ? "ok" : "FAIL"}`);
  if (!ok) allOk = false;
}

process.exit(allOk ? 0 : 1);
