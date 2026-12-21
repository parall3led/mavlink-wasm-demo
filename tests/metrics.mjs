import { test } from "node:test";
import assert from "node:assert/strict";
import { closure, relativeDrift, rmseInterval, pathLength } from "../trajectory-lab/metrics.mjs";
import { demo, neutral, run, sweep } from "../trajectory-lab/model.mjs";
import { evaluate } from "../evaluation.mjs";

const track = demo();
const straight = Array.from({length: 401}, (_, i) => [i / 10, i / 10, 0, 0]);

test("end-to-start gap measures drift on a closed loop without a reference", () => {
  assert.ok(closure(track, track).gap < 1e-9, "the demo loop closes");
  const result = run(track, track, {...neutral, drift: 5});
  assert.ok(Math.abs(result.closure.gap - 2) < 1e-9, "5 cm/s for 40 s");
  assert.ok(Math.abs(result.closure.share - 2 / pathLength(track)) < 1e-12);
});

test("drift per distance recovers a constant velocity bias", () => {
  // 1 m/s of travel with 3 cm/s of drift is 3% of distance.
  const drifted = straight.map(([t, x, y, z]) => [t, x + 0.03 * t, y, z]);
  const rows = relativeDrift(evaluate(drifted, straight).samples);
  assert.deepEqual(rows.map(r => r.distance), [5, 10, 20]);
  for (const row of rows) assert.ok(Math.abs(row.share - 0.03) < 1e-9);
  // A constant offset is not drift.
  const shifted = straight.map(([t, x, y, z]) => [t, x + 4, y - 2, z]);
  for (const row of relativeDrift(evaluate(shifted, straight).samples)) assert.ok(row.share < 1e-12);
});

test("a fit over the whole run absorbs drift that a fit window exposes", () => {
  const settings = {...neutral, drift: 6, yaw: 10, alignment: "yaw"};
  const whole = run(track, track, settings);
  const held = run(track, track, {...settings, fitWindow: 5});
  assert.ok(held.rmse > 2 * whole.rmse, `${held.rmse} vs ${whole.rmse}`);
  assert.equal(held.wholeRun, whole.rmse);
  assert.equal(held.scored + held.samples.filter(s => s.fitted).length, held.matched);
  assert.throws(() => run(track, track, {...settings, fitWindow: 60}), /No poses remain/);
});

test("seed sweep brackets the single-seed RMSE and is skipped without randomness", () => {
  assert.equal(sweep(track, track, {...neutral, drift: 6}), null);
  const settings = {...neutral, noise: 10};
  const range = sweep(track, track, settings, [], 32);
  assert.equal(range.count, 32);
  const single = run(track, track, settings).rmse;
  assert.ok(range.low < single && single < range.high);
  assert.ok(Math.abs(range.median - Math.sqrt(3) * 0.1) < 0.005);
});

test("block bootstrap interval is wider than the naive one for correlated error", () => {
  // A slow sinusoid: neighbouring errors are nearly identical.
  const samples = Array.from({length: 3000}, (_, i) => ({time: i / 30, error: 1 + 0.5 * Math.sin(i / 60)}));
  const blocked = rmseInterval(samples, {block: 10});
  const naive = rmseInterval(samples, {block: 1 / 30});
  const truth = Math.sqrt(samples.reduce((s, x) => s + x.error ** 2, 0) / samples.length);
  assert.ok(blocked.low < truth && truth < blocked.high);
  assert.ok(blocked.high - blocked.low > 3 * (naive.high - naive.low));
  assert.equal(rmseInterval(samples.slice(0, 3)), null);
});
