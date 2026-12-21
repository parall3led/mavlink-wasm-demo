// Preflight of a recording against the estimator config, on synthetic
// recordings with known faults.
import { test } from "node:test";
import assert from "node:assert/strict";
import { spawnSync } from "node:child_process";
import { copyFileSync, mkdtempSync, readFileSync, truncateSync, writeFileSync, statSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { preflight, readConfig, scanSensorStream } from "../tools/preflight.mjs";

const bin = new URL("../build/synth_d455", import.meta.url).pathname;
const fixtures = new URL("fixtures/preflight/", import.meta.url).pathname;
const dir = mkdtempSync(join(tmpdir(), "preflight-"));
function record(name, args = []) {
  const out = join(dir, name + ".ovss");
  const run = spawnSync(bin, ["--imucam", fixtures + "kalibr_imucam_chain.yaml", "--imu", fixtures + "kalibr_imu_chain.yaml",
    "--route", "still", "--hold", "2", "--out", out, ...args], { encoding: "utf8" });
  assert.equal(run.status, 0, run.stderr);
  return out;
}
const levels = checks => Object.fromEntries(checks.map(c => [c.name, c.level]));
const config = readConfig(fixtures + "estimator_config.yaml");

test("a good recording passes, with the IMU noise it was made with", () => {
  const checks = preflight(scanSensorStream(record("good")), config);
  assert.ok(checks.every(c => c.level !== "fail"), JSON.stringify(checks.filter(c => c.level !== "ok")));
  assert.equal(levels(checks).initialization, "ok");
  const noise = checks.find(c => c.name === "accelerometer noise").text;
  const ratio = Number(noise.match(/\(([\d.]+)×\)/)[1]);
  assert.ok(ratio > 0.7 && ratio < 1.5, noise);
});

test("the static-init tilt gate, a smooth start and a noisy IMU are caught", () => {
  const unset = { ...config, staticTilt: 5, staticTiltSet: false };
  const gate = preflight(scanSensorStream(record("gate")), unset).find(c => c.name === "gravity gate");
  assert.equal(gate.level, "fail");
  assert.match(gate.text, /8\d\.\d° from the IMU's -z axis.*set init_static_gravity_max_angle: 180/);
  const smooth = preflight(scanSensorStream(record("smooth", ["--shake-scale", "0"])), config);
  assert.equal(levels(smooth).initialization, "fail");
  const noisy = preflight(scanSensorStream(record("noisy", ["--imu-noise-scale", "5"])), config);
  assert.equal(levels(noisy)["accelerometer noise"], "warn");
  assert.match(noisy.find(c => c.name === "accelerometer noise").text, /trust the IMU too much/);
});

test("a calibration for another image size or camera is refused", () => {
  const other = { ...config, camera: { ...config.camera, resolution: [848, 480], intrinsics: [417, 415, 421, 238] } };
  const checks = levels(preflight(scanSensorStream(record("size")), other));
  assert.equal(checks.resolution, "fail");
  assert.equal(checks.intrinsics, "warn");
});

test("a cut-off recording and a clean one are told apart", () => {
  const file = record("cut"), cut = join(dir, "cut2.ovss");
  copyFileSync(file, cut);
  truncateSync(cut, statSync(cut).size - 5000);
  const stream = scanSensorStream(cut);
  assert.match(stream.truncated, /truncated/);
  assert.equal(levels(preflight(stream, config)).stream, "fail");
  // Killed between records: no end record, everything before it usable.
  const bytes = readFileSync(file);
  writeFileSync(cut, bytes.subarray(0, bytes.length - 1));
  assert.equal(levels(preflight(scanSensorStream(cut), config)).stream, "warn");
});

test("the CLI exits 1 when a check fails", () => {
  const file = record("cli");
  const script = new URL("../tools/preflight.mjs", import.meta.url).pathname;
  const ok = spawnSync(process.execPath, [script, file, fixtures + "estimator_config.yaml"], { encoding: "utf8" });
  assert.equal(ok.status, 0, ok.stdout + ok.stderr);
  assert.match(ok.stdout, /^OK {4}initialization/m);
  const smooth = record("cli-smooth", ["--shake-scale", "0"]);
  const bad = spawnSync(process.execPath, [script, smooth, fixtures + "estimator_config.yaml"], { encoding: "utf8" });
  assert.equal(bad.status, 1);
  assert.match(bad.stdout, /^FAIL  initialization +no jolt/m);
});
