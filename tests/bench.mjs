// The bench scorer for no-mocap runs: names, the settled start after the
// initialization shake, the per-route numbers and the session record.
import { test } from "node:test";
import assert from "node:assert/strict";
import { spawnSync } from "node:child_process";
import { copyFileSync, mkdtempSync, readFileSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { bench, describe, report, scoreRun, settledStart } from "../tools/bench.mjs";
import { outageRadius, defaultImu } from "../trajectory-lab/model.mjs";

const q = [0, 0, 0, 1];
// Shake for 1 s, rest for 1 s, then follow `path` (a function of time) for `seconds`.
function track(path, seconds, rate = 30) {
  const points = [];
  for (let k = 0; k <= 2 * rate; k++) {
    const t = k / rate, shake = t < 1 ? 0.02 * Math.sin(2 * Math.PI * 3 * t) : 0;
    points.push([t, shake, 0, shake, q]);
  }
  const start = path(0);
  for (let k = 1; k <= seconds * rate; k++) points.push([2 + k / rate, ...path(k / rate).map((v, i) => v - start[i]), q]);
  return { points, resets: [] };
}

test("run names give the route, the length and the repeat group", () => {
  assert.deepEqual(describe("/x/loop20_a.ovvr"), { stem: "loop20_a", group: "loop20", kind: "loop", length: 20 });
  assert.deepEqual(describe("line10-2.tum"), { stem: "line10-2", group: "line10", kind: "line", length: 10 });
  assert.deepEqual(describe("still_zupt_c.ovvr"), { stem: "still_zupt_c", group: "still_zupt", kind: "still", length: null });
  assert.deepEqual(describe("outage_loop20_b.ovvr").kind, "outage");
  assert.equal(describe("covered20_a.ovvr").length, 20);
  assert.equal(describe("hallway.ovvr").kind, null);
});

test("the start is the first settled pose after the shake", () => {
  const { points } = track(t => [t, 0, 0], 5);
  const i = settledStart(points);
  assert.ok(points[i][0] >= 1 && points[i][0] <= 1.05, `settled at ${points[i][0]}`);
  // A run that never rests starts at its first pose.
  assert.equal(settledStart(points.slice(0, 20).map((p, k) => [k / 30, k * 0.01, 0, 0, q])), 0);
});

test("loop: end-to-start gap as a share of the path after the settled start", () => {
  const r = 20 / (2 * Math.PI);
  const run = track(t => { const a = 2 * Math.PI * t / 20; return [r * Math.sin(a) + 0.002 * t, r * (1 - Math.cos(a)), 0]; }, 20);
  const s = scoreRun(run, { kind: "loop" });
  assert.ok(Math.abs(s.gap - 0.04) < 1e-6, `gap ${s.gap}`);
  assert.ok(Math.abs(s.path - 20) < 0.01, `path ${s.path}`);
  assert.ok(Math.abs(s.share - 0.002) < 1e-5);
});

test("line: the gap is the measured length and gives the scale error", () => {
  const s = scoreRun(track(t => [1.02 * t, 0, 0], 10), { kind: "line", length: 10 });
  assert.ok(Math.abs(s.gap - 10.2) < 1e-9);
  assert.ok(Math.abs(s.scale - 0.02) < 1e-9);
});

test("still: drift from the settled pose and its rate", () => {
  const s = scoreRun(track(t => [0.001 * t * t, 0, 0], 60), { kind: "still" });
  assert.ok(Math.abs(s.drift - 3.6) < 1e-9);
  assert.ok(Math.abs(s.perMinute - 3.6 * 60 / 61) < 1e-6);
});

test("outage: the covered window from IMU-only spans, against the inertial law", () => {
  const run = track(t => [t, 0, 0], 20);
  const t0 = run.points[0][0];
  run.summary = { unaided: [[t0, t0 + 2.4], [t0 + 10, t0 + 11.2], [t0 + 11.27, t0 + 12.1], [t0 + 15, t0 + 15.3]], zupt: [], warnings: [] };
  const s = scoreRun(run, { kind: "outage", imu: defaultImu });
  // Start-up IMU-only time inside the 3 s grace is not counted; spans 70 ms apart merge.
  assert.ok(Math.abs(s.outage - 2.1) < 1e-9);
  assert.ok(Math.abs(s.unaided - 2.4) < 1e-9);
  assert.equal(s.law95, outageRadius(defaultImu, s.outage));
});

test("the session record and CLI on a real OpenVINS result stream", () => {
  const dir = mkdtempSync(join(tmpdir(), "bench-"));
  copyFileSync(new URL("fixtures/openvins_results.ovvr", import.meta.url), join(dir, "still_zupt_a.ovvr"));
  writeFileSync(join(dir, "loop20_a.ovvr"), "OVSS\x01\x00\x00\x00");
  const { runs, summary } = bench([join(dir, "still_zupt_a.ovvr"), join(dir, "loop20_a.ovvr")]);
  assert.equal(runs[0].kind, "still");
  assert.ok(runs[0].score.zupt > 0);
  assert.match(runs[1].error, /sensor stream/);
  const text = report(runs, summary, { unit: "D455 #1", calibration: "kalibr", config: "abc123", date: "2026-12-22" });
  assert.match(text, /\| 2026-12-22 \| D455 #1 \| kalibr \| abc123 \| still_zupt_a \| \d+\.\d{3} \|  \| max drift/);
  assert.match(text, /\| loop20_a \| \| \| loop20_a\.ovvr is a sensor stream/);
  const cli = spawnSync(process.execPath, [new URL("../tools/bench.mjs", import.meta.url).pathname, "--json", join(dir, "still_zupt_a.ovvr")], { encoding: "utf8" });
  assert.equal(cli.status, 0, cli.stderr);
  assert.equal(JSON.parse(cli.stdout).summary[0].group, "still_zupt");
  const failing = spawnSync(process.execPath, [new URL("../tools/bench.mjs", import.meta.url).pathname, join(dir, "loop20_a.ovvr")], { encoding: "utf8" });
  assert.equal(failing.status, 1);
});

test("loop with a stop on a measured mark: scale from the out and back legs", () => {
  // A 3% long estimate of a loop whose halfway mark is 10 m straight across.
  const r = 10 / 2, D = 10, s = 1.03;
  const run = track(t => {
    const u = t < 15 ? Math.PI * t / 15 : t < 18 ? Math.PI : t < 33 ? Math.PI * (1 + (t - 18) / 15) : 2 * Math.PI;
    return [s * r * (1 - Math.cos(u)), s * r * Math.sin(u), 0];
  }, 34);
  // Walking jitter must not hide the rests.
  run.points.forEach((p, i) => { p[3] += 0.001 * Math.sin(37 * i); });
  const score = scoreRun(run, { kind: "loop", mark: D });
  assert.ok(Math.abs(score.mark.out - s * D) < 0.01 && Math.abs(score.mark.back - s * D) < 0.01, JSON.stringify(score.mark));
  assert.ok(Math.abs(score.scale - 0.03) < 0.001, `scale ${score.scale}`);
  assert.ok(score.mark.at > 16 && score.mark.at < 20);
  // Without a stop there is no mark to find.
  assert.equal(scoreRun(track(t => [t, 0, 0], 20), { kind: "loop", mark: 10 }).mark, null);
});

test("online calibration: the JPL rotation, how far it moved and the Kalibr suggestion", async () => {
  const { jplRotation, calibrationMove, suggestCalibration } = await import("../tools/bench.mjs");
  // JPL q = [0, 0, sin(a/2), cos(a/2)] is the passive rotation [[c, s, 0], [-s, c, 0], [0, 0, 1]].
  const a = 0.3, R = jplRotation([0, 0, Math.sin(a / 2), Math.cos(a / 2)]);
  [[Math.cos(a), Math.sin(a), 0], [-Math.sin(a), Math.cos(a), 0], [0, 0, 1]].forEach((row, i) =>
    row.forEach((v, j) => assert.ok(Math.abs(R[i][j] - v) < 1e-12)));
  // The real replay's first initialized state carries the YAML's T_cam_imu (rs_d455).
  const { readResults, summarizeResults } = await import("../openvins.mjs");
  const { readFileSync } = await import("node:fs");
  const poses = summarizeResults(readResults(readFileSync(new URL("fixtures/openvins_results.ovvr", import.meta.url)))).poses;
  const yaml = [[0.9999654398038452, 0.007342326779113337, -0.003899927610975742],
    [-0.0073452195116216765, 0.9999727585590525, -0.0007279355223411334],
    [0.0038944766308488753, 0.0007565561891287445, 0.9999921303062861]];
  jplRotation(poses[0].calibration[0].q).forEach((row, i) => row.forEach((v, j) => assert.ok(Math.abs(v - yaml[i][j]) < 1e-9, `${i},${j}`)));
  // A run that converged 2 degrees about z, 3 cm along x and 10 ms later.
  const turn = [0, 0, Math.sin(Math.PI / 180), Math.cos(Math.PI / 180)];
  const calib = (q, p, td) => [{ q, p, td }];
  const move = calibrationMove([{ calibration: calib([0, 0, 0, 1], [0, 0, 0], 0.0025) }, { calibration: calib(turn, [0.03, 0, 0], 0.0125) }]);
  assert.ok(Math.abs(move.rotation - 2) < 1e-9 && Math.abs(move.translation - 0.03) < 1e-12 && Math.abs(move.time - 0.01) < 1e-12);
  const runs = [1, 2, 3].map(k => ({ kind: "loop", score: { calibration: { ...move, final: { q: k === 2 ? turn.map(v => -v) : turn, p: [0.03 + 0.001 * (k - 2), 0, 0], td: 0.0125 } } } }));
  const s = suggestCalibration(runs);
  assert.equal(s.runs, 3);
  assert.ok(Math.abs(s.T_cam_imu[0][1] - Math.sin(2 * Math.PI / 180)) < 1e-12, "a sign-flipped quaternion is the same rotation");
  assert.ok(Math.abs(s.T_cam_imu[0][3] - 0.03) < 1e-12 && Math.abs(s.timeshift - 0.0125) < 1e-12);
  assert.match(report(runs.map((r, i) => ({ ...r, stem: "loop20_" + "abc"[i], group: "loop20", score: { ...r.score, gap: 0.1, share: 0.005 } })), []),
    /moved from the YAML by 2\.00°, 3\.0 cm and 10\.00 ms[^]*timeshift_cam_imu: 0\.012500/);
});

test("the converged calibration is written into a Kalibr camchain file, the rest untouched", async () => {
  const { applyCalibration } = await import("../tools/bench.mjs");
  const text = readFileSync(new URL("fixtures/kalibr_imucam_d455.yaml", import.meta.url), "utf8");
  const T = [[1, 0, 0, 0.01], [0, 1, 0, 0.02], [0, 0, 1, 0.03]];
  const out = applyCalibration(text, { T_cam_imu: T, timeshift: 0.0125 });
  assert.match(out, /T_cam_imu:\n {4}- \[1\.000000000, 0\.000000000, 0\.000000000, 0\.010000000\]\n {4}- \[0\.000000000, 1\.000000000, 0\.000000000, 0\.020000000\]\n {4}- \[0\.000000000, 0\.000000000, 1\.000000000, 0\.030000000\]\n {4}- \[0\.0, 0\.0, 0\.0, 1\.0\]/);
  assert.match(out, /timeshift_cam_imu: 0\.012500000/);
  const same = l => !/^\s*-\s*\[|timeshift/.test(l);
  assert.deepEqual(out.split("\n").filter(same), text.split("\n").filter(same));
  assert.throws(() => applyCalibration("cam0:\n  intrinsics: [1, 2, 3, 4]\n", { T_cam_imu: T, timeshift: 0 }), /no T_cam_imu/);
});

test("a run that never settles after the shake starts at its first pose, not at its far end", () => {
  // Jitter of 10 cm/s through the start, then a 10 m line that stops for 3 s.
  const points = [];
  for (let k = 0; k <= 300; k++) {
    const t = k / 30, x = t < 2 ? 0.003 * (k % 2) : Math.min(10, (t - 2) * 2), y = t < 2 ? 0.003 * (k % 3) : 0;
    points.push([t, x, y, 0, q]);
  }
  assert.equal(settledStart(points), 0);
  assert.ok(Math.abs(scoreRun({ points, resets: [] }, { kind: "line", length: 10 }).gap - 10) < 0.01);
});
