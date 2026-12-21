// The synthetic D455 recording generator: its IMU signals must integrate back
// to its own truth, its frames must carry the stated clock offset, and the
// stream must follow OVSS v1.
import { test } from "node:test";
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdtempSync, readFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { readSensorStream } from "../openvins.mjs";
import { readTum } from "../evaluation.mjs";

const bin = new URL("../build/synth_d455", import.meta.url).pathname;
const fixture = name => new URL("fixtures/" + name, import.meta.url).pathname;
const dir = mkdtempSync(join(tmpdir(), "synth-"));
function synth(args) {
  const out = join(dir, "run.ovss"), truth = join(dir, "truth.tum");
  const run = spawnSync(bin, ["--imucam", fixture("kalibr_imucam_d455.yaml"), "--imu", fixture("kalibr_imu_d455.yaml"),
    "--out", out, "--truth", truth, ...args], { encoding: "utf8" });
  assert.equal(run.status, 0, run.stderr);
  return { stream: readSensorStream(readFileSync(out)), truth: readTum(readFileSync(truth, "utf8")).points, info: JSON.parse(run.stderr) };
}

// Rotation helpers (Hamilton, x y z w).
const mul = (a, b) => [a[3]*b[0] + a[0]*b[3] + a[1]*b[2] - a[2]*b[1], a[3]*b[1] - a[0]*b[2] + a[1]*b[3] + a[2]*b[0],
  a[3]*b[2] + a[0]*b[1] - a[1]*b[0] + a[2]*b[3], a[3]*b[3] - a[0]*b[0] - a[1]*b[1] - a[2]*b[2]];
const exp = w => { const a = Math.hypot(...w), s = a > 1e-12 ? Math.sin(a / 2) / a : 0.5; return [w[0]*s, w[1]*s, w[2]*s, Math.cos(a / 2)]; };
const rotate = (q, v) => { const r = mul(mul(q, [...v, 0]), [-q[0], -q[1], -q[2], q[3]]); return r.slice(0, 3); };
const angle = (a, b) => {
  const d = mul([-a[0], -a[1], -a[2], a[3]], b);
  return 2 * Math.atan2(Math.hypot(d[0], d[1], d[2]), Math.abs(d[3]));
};

// Strapdown integration of noise-free IMU samples from the true start pose at
// rest (trapezoidal rule); returns the end position and attitude errors.
function integrate(stream, truth) {
  const imu = stream.imu;
    // Start from the true pose at rest and integrate with the trapezoidal rule.
    let q = truth[0][4], p = truth[0].slice(1, 4), v = [0, 0, 0];
    const g = [0, 0, -9.81];
    for (let i = 1; i < imu.length; i++) {
      const dt = imu[i][0] - imu[i-1][0];
      const w = [0, 1, 2].map(k => (imu[i-1][1+k] + imu[i][1+k]) / 2 * dt);
      const a0 = rotate(q, imu[i-1].slice(4, 7));
      q = mul(q, exp(w));
      const a1 = rotate(q, imu[i].slice(4, 7));
      const acc = [0, 1, 2].map(k => (a0[k] + a1[k]) / 2 + g[k]);
      p = p.map((x, k) => x + v[k] * dt + acc[k] * dt * dt / 2);
      v = v.map((x, k) => x + acc[k] * dt);
    }
  const end = truth.findLast(row => row[0] <= imu.at(-1)[0] + 1e-9);
  return { position: Math.hypot(...p.map((x, k) => x - end[1 + k])), attitude: angle(q, end[4]) };
}

// A second-order integrator's error must fall about four times per doubling of
// the IMU rate when the samples are the true derivatives of the truth; a sign
// or frame error leaves an error that does not shrink.
for (const route of ["loop", "line", "still"]) {
  test(`noise-free ${route} IMU integrates back to the truth, converging at second order`, () => {
    const errors = [200, 400, 800].map(rate => {
      const { stream, truth } = synth(["--route", route, "--no-images", "--imu-noise-scale", "0", "--hold", "5", "--imu-rate", String(rate)]);
      assert.equal(stream.frames.length, 0);
      assert.ok(stream.ended);
      // At rest the accelerometer reads gravity, pointing up.
      assert.ok(Math.abs(Math.hypot(...stream.imu[0].slice(4, 7)) - 9.81) < 1e-6);
      return integrate(stream, truth);
    });
    assert.ok(errors[0].position < 0.1 && errors[0].attitude < 1e-3, JSON.stringify(errors[0]));
    if (errors[0].position > 1e-4) {
      const ratios = [errors[0].position / errors[1].position, errors[1].position / errors[2].position];
      assert.ok(ratios.every(r => r > 3.5 && r < 4.5), `${route}: position error ratios ${ratios.map(r => r.toFixed(2))}`);
    }
  });
}

test("a loop returns to its start pose and has the requested length", () => {
  const { truth, info } = synth(["--route", "loop", "--length", "20", "--no-images", "--imu-noise-scale", "0"]);
  assert.equal(info.length, 20);
  const [a, b] = [truth[0], truth.at(-1)];
  assert.ok(Math.hypot(b[1] - a[1], b[2] - a[2], b[3] - a[3]) < 1e-9);
  assert.ok(angle(a[4], b[4]) < 1e-9);
  let horizontal = 0;
  for (let i = 1; i < truth.length; i++) horizontal += Math.hypot(truth[i][1] - truth[i-1][1], truth[i][2] - truth[i-1][2]);
  assert.ok(Math.abs(horizontal - 20) < 0.01, `horizontal path ${horizontal}`);
});

test("frames follow OVSS v1 and carry the calibrated clock offset", () => {
  const { stream, info } = synth(["--route", "still", "--hold", "0.5", "--time-error-ms", "4"]);
  const [camera] = stream.cameras;
  assert.deepEqual([camera.width, camera.height, camera.fx, camera.fy, camera.cx, camera.cy], [848, 480, 417, 415, 421, 238]);
  assert.deepEqual(camera.distortion, [-0.045, 0.034, -0.0004, 0.0004]);
  assert.equal(camera.model, "radtan");
  // The camera clock runs td behind the IMU clock: t_imu = t_cam + td, with td 2.5 + 4 ms.
  assert.ok(Math.abs(info.td - 0.0065) < 1e-12);
  stream.frames.forEach((f, k) => assert.ok(Math.abs(f.t - (info.t0 + (k + 0.5) / 30 - 0.0065)) < 1e-9));
  assert.equal(stream.frames.length, info.frames);
  assert.ok(stream.frames.every(f => f.width === 848 && f.height === 480 && f.sync === -1));
  // IMU at 200 Hz, strictly increasing; records interleaved in time order.
  stream.imu.forEach((row, i) => i && assert.ok(Math.abs(row[0] - stream.imu[i-1][0] - 0.005) < 1e-9));
  assert.ok(stream.ended);
});

test("rendered frames have texture to track and a covered lens is dark", () => {
  const out = join(dir, "cover.ovss");
  execFileSync(bin, ["--imucam", fixture("kalibr_imucam_d455.yaml"), "--imu", fixture("kalibr_imu_d455.yaml"),
    "--route", "outage", "--length", "4", "--speed", "2", "--cover", "1", "--out", out], { stdio: "ignore" });
  const { frames } = readSensorStream(readFileSync(out), { pixels: true });
  const stats = f => { let s = 0, s2 = 0; for (const v of f.pixels) s += v, s2 += v * v; const m = s / f.pixels.length; return [m, Math.sqrt(s2 / f.pixels.length - m * m)]; };
  const [mean, spread] = stats(frames[0]);
  assert.ok(mean > 60 && mean < 200 && spread > 25, `first frame mean ${mean}, spread ${spread}`);
  const dark = frames.filter(f => stats(f)[0] < 10);
  assert.ok(dark.length >= 28 && dark.length <= 31, `${dark.length} covered frames for a 1 s cover at 30 fps`);
});

test("bad calibration files are refused with a reason", () => {
  assert.throws(() => execFileSync(bin, ["--imucam", fixture("kalibr_imu_d455.yaml"), "--imu", fixture("kalibr_imu_d455.yaml")],
    { stdio: "pipe" }), /missing T_cam_imu/);
});

test("a loop with --pause stops on the mark straight across from the start", () => {
  // 800 Hz keeps the trapezoidal integrator's own error small over the 56 s route.
  const { stream, truth, info } = synth(["--route", "loop", "--length", "50", "--pause", "3", "--no-images", "--imu-noise-scale", "0",
    "--imu-rate", "800"]);
  const start = truth[0];
  const still = truth.filter((p, i) => i && Math.hypot(p[1] - truth[i-1][1], p[2] - truth[i-1][2], p[3] - truth[i-1][3]) < 1e-9 &&
    Math.abs(p[1] + start[1]) < 1e-6);
  assert.ok(still.length >= 290, `${still.length} still truth rows at the mark`);
  assert.ok(Math.abs(Math.hypot(still[0][1] - start[1], still[0][2] - start[2]) - info.mark) < 1e-6);
  assert.ok(info.mark > 15 && info.mark < 20, `mark ${info.mark}`);
  // The pause keeps the IMU consistent with the truth.
  const error = integrate(stream, truth);
  assert.ok(error.position < 0.05 && error.attitude < 1e-3, JSON.stringify(error));
  // The outage route keeps its cover in mid-motion, so it takes no pause.
  assert.throws(() => synth(["--route", "outage", "--pause", "3", "--no-images"]), /--pause applies to the loop route/);
});
