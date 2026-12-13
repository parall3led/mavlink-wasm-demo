import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import { mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { decodePositions, evaluate } from "../evaluation.mjs";
import createModule from "../mavlink_wasm.js";

const converter = fileURLToPath(new URL("../build/tum_to_mavlink", import.meta.url));
const dir = mkdtempSync(path.join(tmpdir(), "tum-test-"));
try {
  const input = path.join(dir, "track.tum");
  const output = path.join(dir, "track.bin");
  writeFileSync(input, "# time x y z qx qy qz qw\n10.25 4 -2 1 0 0 0 1\n10 3 -2 0 0 0 0 1\n");
  execFileSync(converter, [input, output]);
  const wasm = await createModule();
  const positions = [];
  for (const byte of readFileSync(output)) {
    if (!wasm._mv_feed(byte) || wasm._mv_msgid() !== 32) continue;
    const payload = new DataView(wasm.HEAPU8.buffer, wasm._mv_payload_ptr(), wasm._mv_payload_len());
    positions.push([payload.getUint32(0, true), ...[4, 8, 12, 16, 20, 24].map(i => payload.getFloat32(i, true))]);
  }
  assert.deepEqual(positions, [[0, 3, -2, 0, 0, 0, 0], [250, 4, -2, 1, 4, 0, 4]]);
  const decoded = decodePositions(readFileSync(output), wasm);
  const reference = [[10, 3, -2, 0], [10.25, 4, -2, 1]];
  const report = evaluate(decoded, reference, {offset: 10});
  assert.equal(report.coverage, 1);
  assert.equal(report.rmse, 0);
  console.log("TUM to WASM positions and velocities passed");
} finally {
  rmSync(dir, { recursive: true, force: true });
}
