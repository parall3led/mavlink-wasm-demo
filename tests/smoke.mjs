// Run the same parser against the Pages assets and a clean Emscripten build.
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { createRequire } from "node:module";

const require = createRequire(import.meta.url);
const here    = path.dirname(fileURLToPath(import.meta.url));
const root    = path.resolve(here, "..");

const glue = require(path.join(root, "mavlink_wasm.js"));
const createModule = [glue, glue.default, glue.createMavlinkModule]
  .find(candidate => typeof candidate === "function");
assert.ok(createModule, "Expected a modularized Emscripten factory");

const wasm = await createModule();
assert.ok(wasm.HEAPU8 instanceof Uint8Array, "Viewer needs access to decoded positions");
const counts = { figure8: [40, 79, 2000], waypoints: [60, 119, 3000], hover: [25, 49, 1251] };

for (const [profile, expected] of Object.entries(counts)) {
  const stream = fs.readFileSync(path.join(root, `stream_${profile}.bin`));
  wasm._mv_reset();
  const frames = { 0: 0, 4: 0, 32: 0 };
  let firstEnd = 0;
  for (const [index, byte] of stream.entries()) {
    if (!wasm._mv_feed(byte)) continue;
    firstEnd ||= index + 1;
    const id = wasm._mv_msgid();
    assert.ok(Object.hasOwn(frames, id), `Unexpected message ${id}`);
    frames[id]++;
  }
  assert.deepEqual(Object.values(frames), expected, profile);
  const first = stream.subarray(0, firstEnd);
  const damaged = Buffer.from(first);
  damaged[damaged.length - 1] ^= 1;
  wasm._mv_reset();
  assert.equal(damaged.some(byte => wasm._mv_feed(byte)), false, "Bad CRC accepted");
  assert.equal(first.findIndex(byte => wasm._mv_feed(byte)), firstEnd - 1, "Parser failed to recover");
  console.log(profile, frames);
}
