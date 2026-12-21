import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import createEskfModule from "../eskf_wasm.js";
import { runFilter, defaultImu } from "../trajectory-lab/model.mjs";
import { evaluate, readTum } from "../evaluation.mjs";

const module = await createEskfModule();
const example = name => readTum(readFileSync(new URL("../examples/" + name, import.meta.url), "utf8")).points;

test("the WebAssembly filter matches the native eskf_sim run", () => {
  const { truth, estimate, outage } = runFilter(module, { outage: 5, imu: defaultImu });
  assert.deepEqual(outage, [17.5, 22.5]);
  const native = example("eskf_outage.txt"), nativeTruth = example("eskf_truth.tum");
  assert.equal(estimate.length, native.length);
  estimate.forEach((p, i) => {
    for (let k = 0; k < 4; k++) assert.ok(Math.abs(p[k] - native[i][k]) < 2e-5, `row ${i} column ${k}`);
    for (let k = 0; k < 4; k++) assert.ok(Math.abs(p[4][k] - native[i][4][k]) < 2e-7, `row ${i} attitude`);
    for (let k = 0; k < 6; k++)
      assert.ok(Math.abs(p[5][k] - native[i][5][k]) <= 1e-5 * Math.abs(native[i][5][k]) + 1e-12, `row ${i} covariance`);
    for (let k = 1; k < 4; k++) assert.ok(Math.abs(truth[i][k] - nativeTruth[i][k]) < 2e-6);
  });
});

test("a filter assuming too little IMU noise is overconfident", () => {
  const honest = runFilter(module, { outage: 5, seed: 3 });
  const greedy = runFilter(module, { outage: 5, seed: 3, tuning: 0.25 });
  const nees = run => evaluate(run.estimate, run.truth).consistency.mean;
  assert.ok(nees(honest) < 6, `honest ${nees(honest)}`);
  assert.ok(nees(greedy) > 2 * nees(honest), `greedy ${nees(greedy)}`);
});

test("over many seeds the WebAssembly filter attains the Cramér–Rao bound", async () => {
  const { filterEfficiency } = await import("../trajectory-lab/model.mjs");
  const runs = tuning => Array.from({ length: 16 }, (_, k) => runFilter(module, { outage: 5, seed: 1 + k, tuning }));
  const honest = filterEfficiency(runs(1)), greedy = filterEfficiency(runs(0.25));
  assert.ok(honest > 0.85 && honest < 1.2, `honest ${honest}`);
  assert.ok(greedy > 1.4, `greedy ${greedy}`);
  const one = evaluate(runs(1)[0].estimate, runs(1)[0].truth);
  assert.ok(one.bound.efficiency > 0.7 && one.bound.efficiency < 2, `single run ${one.bound.efficiency}`);
  assert.equal(evaluate(runs(1)[0].estimate, runs(1)[0].truth, { alignment: "yaw" }).bound, undefined);
});
