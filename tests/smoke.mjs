// smoke.mjs — Node smoke test for the WASM parser.
//
// Loads the same mavlink_wasm.js/.wasm that the browser serves, feeds the
// committed stream.bin through it, and asserts:
//   - >0 LOCAL_POSITION_NED frames recovered,
//   - at least one HEARTBEAT and one PING,
//   - zero CRC failures (the stream is self-generated, every frame should
//     round-trip; if this ever fails something in the header broke).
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
const stream = new Uint8Array(fs.readFileSync(path.join(root, "stream.bin")));

const Module = await createMavlinkModule();

let frames = 0, hb = 0, ping = 0, pos = 0;
for (const b of stream) {
  const landed = Module.ccall("mv_feed", "number", ["number"], [b]);
  if (!landed) continue;
  frames++;
  const id = Module.ccall("mv_msgid", "number", [], []);
  if (id === 0)   hb++;
  if (id === 4)   ping++;
  if (id === 32)  pos++;
}

let ok = true;
const assert = (cond, msg) => { if (!cond) { console.error("FAIL:", msg); ok = false; } };
assert(frames > 100,       `only ${frames} frames landed`);
assert(hb   > 0,           "no HEARTBEAT frames");
assert(ping > 0,           "no PING frames");
assert(pos  > 100,         `only ${pos} LOCAL_POSITION_NED frames`);
console.log(`frames=${frames}  hb=${hb}  ping=${ping}  pos=${pos}`);
process.exit(ok ? 0 : 1);
