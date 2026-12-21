import { test } from "node:test";
import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import { mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { decodeTrack, evaluate, readTum, aboutZ, multiply } from "../evaluation.mjs";
import createModule from "../mavlink_wasm.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const fixture = name => readFileSync(path.join(here, "fixtures", name));
const expected = JSON.parse(fixture("pymavlink_expected.json"));
const parser = await createModule();

function close(actual, wanted, label, tolerance = 1e-6) {
  if (Array.isArray(wanted)) {
    assert.ok(Array.isArray(actual), label + " should be an array");
    assert.equal(actual.length, wanted.length, label + " length");
    wanted.forEach((v, i) => close(actual[i], v, `${label}[${i}]`, tolerance));
  } else assert.ok(Math.abs(actual - wanted) <= tolerance, `${label}: ${actual} != ${wanted}`);
}

test("ODOMETRY from pymavlink: truncation, covariance, resets, failures and CRC", () => {
  const track = decodeTrack(fixture("odometry_pymavlink.bin"), parser);
  assert.equal(track.message, "ODOMETRY");
  assert.equal(track.failed, expected.odometry.failed);
  assert.equal(track.ignored, expected.odometry.ignored);
  close(track.resets, expected.odometry.resets, "resets");
  assert.equal(track.points.length, expected.odometry.points.length);
  track.points.forEach((p, i) => {
    close(p[0], expected.odometry.points[i][0], `time ${i}`, 0);
    close(p.slice(1, 4), expected.odometry.points[i].slice(1, 4), `position ${i}`);
    close(p[4], expected.odometry.points[i][4], `attitude ${i}`);
    if (expected.odometry.points[i][5]) close(p[5], expected.odometry.points[i][5], `covariance ${i}`);
    else assert.equal(p[5], undefined, `covariance ${i} should be unknown`);
  });
});

test("truncated LOCAL_POSITION_NED from pymavlink decodes with zero-filled fields", () => {
  const track = decodeTrack(fixture("local_truncated_pymavlink.bin"), parser);
  assert.equal(track.message, "LOCAL_POSITION_NED");
  close(track.points, expected.local.points, "local");
});

test("converter writes ODOMETRY with attitude, OpenVINS covariance and resets", () => {
  const converter = path.join(here, "..", "build", "tum_to_mavlink");
  const dir = mkdtempSync(path.join(tmpdir(), "odometry-test-"));
  try {
    const cov = "0.0001 0 0 0.0001 0 0.0004 0.01 0.002 0 0.04 0 0.09";
    const s = Math.sin(0.25), c = Math.cos(0.25);
    const text = `# OpenVINS estimate\n1734770000.5 1 2 3 0 0 ${s} ${c} ${cov}\n` +
      `1734770000.6 1.5 2 3 0 0 ${s} ${c} ${cov}\n# reset\n1734770000.7 0 0 0 0 0 0 1 ${cov}\n` +
      `1734770000.8 0.1 0 0 0 0 0 1 ${cov}\n`;
    writeFileSync(path.join(dir, "est.tum"), text);
    execFileSync(converter, ["--odometry", path.join(dir, "est.tum"), path.join(dir, "est.bin")], {stdio: "pipe"});
    const track = decodeTrack(readFileSync(path.join(dir, "est.bin")), parser);
    const source = readTum(text);
    assert.equal(track.message, "ODOMETRY");
    close(track.resets, source.resets, "resets", 1e-6);
    track.points.forEach((p, i) => {
      close(p[0], source.points[i][0], `time ${i}`, 1e-6);
      close(p.slice(1, 4), source.points[i].slice(1, 4), `position ${i}`);
      close(p[4], source.points[i][4], `attitude ${i}`);
      close(p[5], source.points[i][5], `covariance ${i}`, 1e-7);
    });
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
});

const line = Array.from({length: 201}, (_, i) => [i / 20, i / 10, Math.sin(i / 30), 0, aboutZ(i / 100)]);

test("attitude error follows the yaw fit", () => {
  const turned = line.map(([t, x, y, z, q]) => [t, x, y, z, multiply(aboutZ(0.2), q)]);
  const raw = evaluate(turned, line);
  close(raw.rotation.rmse, 0.2 * 180 / Math.PI, "raw attitude error", 1e-9);
  const rotated = turned.map(([t, x, y, z, q]) => [t, Math.cos(.2) * x - Math.sin(.2) * y,
    Math.sin(.2) * x + Math.cos(.2) * y, z, q]);
  const fitted = evaluate(rotated, line, {alignment: "yaw"});
  assert.ok(fitted.rotation.rmse < 1e-6 && fitted.rmse < 1e-9);
});

function gaussian(seed) {
  let s = seed >>> 0;
  const u = () => ((s = (Math.imul(1664525, s) + 1013904223) >>> 0) + 0.5) / 4294967296;
  return () => Math.sqrt(-2 * Math.log(u())) * Math.cos(2 * Math.PI * u());
}

test("NEES is near 3 for an honest covariance and scales with overconfidence", () => {
  const normal = gaussian(7), sigma = 0.05;
  const long = Array.from({length: 20000}, (_, i) => [i / 100, i / 50, 0, 0]);
  const noisy = long.map(([t, x, y, z]) => [t, x + sigma * normal(), y + sigma * normal(), z + sigma * normal()]);
  const claim = s => noisy.map(p => [...p, undefined, [s * s, 0, 0, s * s, 0, s * s]]);
  const honest = evaluate(claim(sigma), long).consistency;
  close(honest.mean, 3, "honest NEES", 0.1);
  close(honest.inside, 0.95, "honest coverage", 0.01);
  const overconfident = evaluate(claim(sigma / 2), long).consistency;
  close(overconfident.mean, 12, "overconfident NEES", 0.4);
  // Rotating a diagonal-in-XY covariance changes nothing; an elongated one must follow the fit.
  const elongated = noisy.map(([t, x, y, z]) => [t, x, y, z, undefined, [4 * sigma * sigma, 0, 0, sigma * sigma / 4, 0, sigma * sigma]]);
  const rotatedTruth = long.map(([t, x, y, z]) => [t, -y, x, z]);
  const rotatedNoisy = noisy.map(([t, x, y, z], i) => [t, x, y, z, undefined, elongated[i][5]]);
  const before = evaluate(rotatedNoisy, long).consistency.mean;
  const after = evaluate(rotatedNoisy, rotatedTruth, {alignment: "yaw"}).consistency.mean;
  close(after, before, "NEES invariant to the fitted frame", 0.05);
  assert.ok(before > 2 && before < 8, "elongated covariance should still be plausible");
});

test("resets split alignment into segments", () => {
  const jumped = line.map(([t, x, y, z], i) => i < 100 ? [t, x, y, z] : [t, x + 5, y - 3, z + 1]);
  assert.ok(evaluate(jumped, line, {alignment: "origin"}).rmse > 1);
  const split = evaluate(jumped, line, {alignment: "origin", resets: [line[100][0]]});
  assert.ok(split.rmse < 1e-9);
  assert.equal(split.segments.length, 2);
  assert.equal(split.segments[1].matched, 101);
});

test("the committed filter example is consistent when the lab scores it", () => {
  const read = name => readTum(readFileSync(path.join(here, "..", "examples", name), "utf8"));
  const truth = read("eskf_truth.tum").points;
  for (const name of ["eskf_steady.txt", "eskf_outage.txt"]) {
    const report = evaluate(read(name).points, truth);
    assert.equal(report.consistency.matched, truth.length);
    assert.ok(report.consistency.mean > 2 && report.consistency.mean < 6, `${name} mean NEES ${report.consistency.mean}`);
    assert.ok(report.consistency.inside > 0.75, `${name} inside ${report.consistency.inside}`);
  }
  const outage = evaluate(read("eskf_outage.txt").points, truth).samples;
  const during = outage.filter(s => s.time > 21 && s.time < 22.5), steady = outage.filter(s => s.time > 30);
  assert.ok(Math.max(...during.map(s => s.bound)) > 10 * Math.max(...steady.map(s => s.bound)),
    "the filter's own bound widens without fixes");
});
