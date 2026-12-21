import { test } from "node:test";
import assert from "node:assert/strict";
import { closure, relativeDrift, rmseInterval, pathLength, suggestOffset } from "../trajectory-lab/metrics.mjs";
import { demo, neutral, run, sweep, simulate, parseImu, locate } from "../trajectory-lab/model.mjs";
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

test("clock suggestion recovers a shift from speed profiles, even with noise", () => {
  for (const [clock, noise] of [[400, 0], [-250, 12]]) {
    const found = suggestOffset(simulate(track, {...neutral, clock, noise}), track);
    assert.ok(Math.abs(found.offset * 1000 + clock) < 40, `${clock} ms → ${found.offset}`);
    assert.ok(found.correlation > 0.9);
  }
  assert.equal(suggestOffset(straight.slice(0, 20), straight.slice(0, 20)), null);
});

test("vision outage error grows like tilt-driven dead reckoning", () => {
  // Tilt random walk from gyro white noise gives a horizontal position error
  // per axis of g·σ_g·t^2.5/√20. Its 2D median is that times √(2 ln 2).
  const imu = parseImu(`# ovss-imu-cal output
accelerometer_noise_density: 2.057220e-02
accelerometer_random_walk:   3.641831e-04
gyroscope_noise_density:     5.277385e-03
gyroscope_random_walk:       9.441613e-05`, "test");
  const atEnd = settings => {
    const report = run(track, track, settings);
    return report.samples[locate(report.samples, report.outage[1])].error;
  };
  const outage = 5;
  const gaps = Array.from({length: 300}, (_, seed) => atEnd({...neutral, outage, seed, imu})).sort((a, b) => a - b);
  const axis = 9.80665 * imu.gyroscope_noise_density * outage ** 2.5 / Math.sqrt(20);
  const median = axis * Math.sqrt(2 * Math.log(2));
  assert.ok(Math.abs(gaps[150] / median - 1) < 0.2, `median ${gaps[150]} vs ${median}`);
  assert.ok(atEnd({...neutral, outage: 1, imu}) < 0.1, "one second of IMU-only is centimetres");
  // Heading error keeps turning later motion, so the loop no longer closes.
  assert.ok(run(track, track, {...neutral, outage, imu}).closure.gap > 0.1);
  assert.throws(() => parseImu("gyroscope_noise_density: 1e-3"), /accelerometer_noise_density/);
  assert.equal(run(track, track, {...neutral, outage, imu}).rmse > 0, true);
});

test("the closed-form outage law matches the simulation under its own assumptions", async () => {
  const { outageLaw, outageRadius, outageCoverage, outageHold, defaultImu: imu } = await import("../trajectory-lab/model.mjs");
  // At rest, so specific force is g along Z, the law's exact setting.
  const still = Array.from({length: 1201}, (_, i) => [i / 30, 0, 0, 0]);
  const outage = 5, seeds = 1500;
  let horizontal = 0, vertical = 0, inside = 0;
  const law = outageLaw(imu, outage), radius = outageRadius(imu, outage);
  for (let seed = 0; seed < seeds; seed++) {
    const points = simulate(still, {...neutral, outage, seed, imu});
    const [, x, y, z] = points[Math.round(22.5 * 30)];  // the last IMU-only pose
    horizontal += (x * x + y * y) / 2;
    vertical += z * z;
    inside += Math.hypot(x, y, z) <= radius;
  }
  assert.ok(Math.abs(Math.sqrt(horizontal / seeds) / law.horizontal - 1) < 0.05, `horizontal ${Math.sqrt(horizontal / seeds)} vs ${law.horizontal}`);
  assert.ok(Math.abs(Math.sqrt(vertical / seeds) / law.vertical - 1) < 0.06, `vertical ${Math.sqrt(vertical / seeds)} vs ${law.vertical}`);
  assert.ok(Math.abs(inside / seeds - 0.95) < 0.018, `coverage ${inside / seeds}`);
  // The quantile machinery is self-consistent.
  assert.ok(Math.abs(outageCoverage(imu, outage, radius) - 0.95) < 1e-9);
  const hold = outageHold(imu, 0.1);
  assert.ok(Math.abs(outageRadius(imu, hold) - 0.1) < 1e-6);
  // Horizontal-only limit: with no accelerometer noise the radius is Rayleigh, 2.4477 sigma.
  const gyroOnly = {...imu, accelerometer_noise_density: 1e-30, accelerometer_random_walk: 1e-30};
  const ratio = outageRadius(gyroOnly, outage) / outageLaw(gyroOnly, outage).horizontal;
  assert.ok(Math.abs(ratio - Math.sqrt(-2 * Math.log(0.05))) < 1e-6, `Rayleigh ${ratio}`);
});

test("the offline build's inlined module parses", async () => {
  const { readFileSync, writeFileSync, mkdtempSync, rmSync } = await import("node:fs");
  const { execFileSync } = await import("node:child_process");
  const { tmpdir } = await import("node:os");
  const html = readFileSync(new URL("../build/trajectory-lab.html", import.meta.url), "utf8");
  const module = html.match(/<script type="module">\n([\s\S]*?)\n<\/script>/)[1];
  assert.doesNotMatch(module, /^import\b/m, "imports must be stripped when inlining");
  const dir = mkdtempSync(tmpdir() + "/offline-");
  try {
    writeFileSync(dir + "/lab.mjs", module);
    execFileSync(process.execPath, ["--check", dir + "/lab.mjs"], { stdio: "pipe" });
  } finally { rmSync(dir, { recursive: true, force: true }); }
});
