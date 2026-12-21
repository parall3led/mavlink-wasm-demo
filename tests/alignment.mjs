// Property tests for the SE(3) and Sim(3) fits. proofs/rigid_alignment.py
// proves the method; these check the implementation, including the
// eigen-solver, against the properties a least-squares optimum must have.
import { test } from "node:test";
import assert from "node:assert/strict";
import { evaluate, symmetricEigen, nees, neesFramed } from "../evaluation.mjs";
import { demo } from "../trajectory-lab/model.mjs";

function lcg(seed) {
  let s = seed >>> 0;
  return () => ((s = (Math.imul(1664525, s) + 1013904223) >>> 0) + 0.5) / 4294967296;
}
const gaussian = random => () => Math.sqrt(-2 * Math.log(random())) * Math.cos(2 * Math.PI * random());
function rotationOf([x, y, z, w]) {
  return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
          [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
          [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]];
}
function randomQuaternion(normal) {
  const q = [normal(), normal(), normal(), normal()], n = Math.hypot(...q);
  return q.map(v => v / n);
}
const apply = (R, s, t, p) => R.map((row, k) => s * (row[0] * p[0] + row[1] * p[1] + row[2] * p[2]) + t[k]);
const det = R => R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0]) +
  R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]);
const track = demo().filter((_, i) => i % 3 === 0).map(p => p.slice(0, 4));

test("SE(3) and Sim(3) recover a known transform exactly", () => {
  const normal = gaussian(lcg(11));
  for (let trial = 0; trial < 20; trial++) {
    const R = rotationOf(randomQuaternion(normal)), t = [normal() * 5, normal() * 5, normal() * 5];
    const scale = 0.5 + 1.5 * lcg(trial)();
    // The estimate is the inverse image, so fitting it back must undo (R, scale, t).
    const estimate = track.map(([time, ...p]) => [time, ...apply(R, scale, t, p)]);
    const sim3 = evaluate(estimate, track, { alignment: "sim3" });
    assert.ok(sim3.rmse < 1e-9, `trial ${trial}: ${sim3.rmse}`);
    assert.ok(Math.abs(sim3.scale * scale - 1) < 1e-9);
    const rigid = track.map(([time, ...p]) => [time, ...apply(R, 1, t, p)]);
    const se3 = evaluate(rigid, track, { alignment: "se3" });
    assert.ok(se3.rmse < 1e-9 && se3.scale === 1);
  }
});

const cost = (estimate, truth, R, s, t) =>
  estimate.reduce((sum, p, i) => sum + apply(R, s, t, p.slice(1, 4)).reduce((a, v, k) => a + (v - truth[i][k + 1]) ** 2, 0), 0);

test("the Sim(3) fit is a least-squares minimum: no perturbation lowers the cost", () => {
  const normal = gaussian(lcg(5));
  const R0 = rotationOf(randomQuaternion(normal));
  const estimate = track.map(([time, ...p]) => [time, ...apply(R0, 1.2, [1, -2, 0.5], p).map(v => v + 0.05 * normal())]);
  const report = evaluate(estimate, track, { alignment: "sim3" });
  const { rotationMatrix: R, scale, translation: t } = report;
  const best = cost(estimate, track, R, scale, t);
  assert.ok(Math.abs(best / track.length - report.rmse ** 2) < 1e-12);
  for (let k = 0; k < 2000; k++) {
    const turn = rotationOf((() => { const a = [0.02 * normal(), 0.02 * normal(), 0.02 * normal()], n = Math.hypot(...a);
      const s = Math.sin(n / 2) / (n || 1); return [a[0] * s, a[1] * s, a[2] * s, Math.cos(n / 2)]; })());
    const Rp = turn.map(row => [0, 1, 2].map(j => row[0] * R[0][j] + row[1] * R[1][j] + row[2] * R[2][j]));
    const other = cost(estimate, track, Rp, scale * (1 + 0.01 * normal()), t.map(v => v + 0.02 * normal()));
    assert.ok(other >= best * (1 - 1e-12), `perturbation ${k} lowered the cost`);
  }
});

test("nested fits are ordered: Sim(3) <= SE(3) <= yaw <= origin and none", () => {
  const normal = gaussian(lcg(21));
  for (let trial = 0; trial < 10; trial++) {
    const R0 = rotationOf(randomQuaternion(normal));
    const estimate = track.map(([time, ...p]) => [time, ...apply(R0, 1 + 0.1 * normal(), [normal(), normal(), normal()], p)
      .map(v => v + 0.1 * normal())]);
    const rmse = alignment => evaluate(estimate, track, { alignment }).rmse;
    const [sim3, se3, yaw, origin, none] = ["sim3", "se3", "yaw", "origin", "none"].map(rmse);
    assert.ok(sim3 <= se3 + 1e-12 && se3 <= yaw + 1e-12 && yaw <= origin + 1e-12 && yaw <= none + 1e-12,
      `trial ${trial}: ${[sim3, se3, yaw, origin, none]}`);
  }
});

test("a mirrored trajectory still gets a proper rotation, never a reflection", () => {
  const mirrored = track.map(([time, x, y, z]) => [time, -x, y, z]);
  const report = evaluate(mirrored, track, { alignment: "se3" });
  assert.ok(Math.abs(det(report.rotationMatrix) - 1) < 1e-12);
  assert.ok(report.rmse > 1, "a reflection cannot be fitted by a rotation");
});

test("degenerate geometry is reported, not fitted", () => {
  const line = Array.from({ length: 50 }, (_, i) => [i / 10, i / 10, 2 * i / 10, 0]);
  assert.throws(() => evaluate(line, line.map(([t, x, y, z]) => [t, y, x, z]), { alignment: "se3" }), /Rotation is unobservable/);
});

test("the Jacobi eigen-solver decomposes symmetric matrices", () => {
  const random = lcg(3);
  for (let trial = 0; trial < 50; trial++) {
    const A = Array.from({ length: 4 }, () => Array(4).fill(0));
    for (let i = 0; i < 4; i++) for (let j = i; j < 4; j++) A[i][j] = A[j][i] = random() * 10 - 5;
    const { values, vectors: V } = symmetricEigen(A);
    for (let k = 0; k < 4; k++) for (let i = 0; i < 4; i++) {
      const av = A[i].reduce((sum, a, j) => sum + a * V[j][k], 0);
      assert.ok(Math.abs(av - values[k] * V[i][k]) < 1e-10, "A v = lambda v");
      for (let m = 0; m < 4; m++) {
        const dot = V.reduce((sum, row) => sum + row[k] * row[m], 0);
        assert.ok(Math.abs(dot - (k === m)) < 1e-12, "orthonormal eigenvectors");
      }
    }
    assert.ok(values.every((v, i) => !i || values[i - 1] >= v), "largest first");
  }
});

test("NEES under a general fit matches the yaw formulas for a turn about Z", () => {
  const normal = gaussian(lcg(9));
  for (let trial = 0; trial < 100; trial++) {
    const yaw = 3 * normal(), c = Math.cos(yaw), s = Math.sin(yaw);
    const L = [[1 + Math.abs(normal()), 0, 0], [normal(), 1 + Math.abs(normal()), 0], [normal(), normal(), 1 + Math.abs(normal())]];
    const C = (i, j) => L[i].reduce((sum, v, k) => sum + v * L[j][k], 0);
    const cov = [C(0, 0), C(0, 1), C(0, 2), C(1, 1), C(1, 2), C(2, 2)];
    const e = [normal(), normal(), normal()];
    const R = [[c, -s, 0], [s, c, 0], [0, 0, 1]];
    assert.ok(Math.abs(nees(e, cov, yaw) - neesFramed(e, cov, R, 1)) < 1e-9 * nees(e, cov, yaw));
    assert.ok(Math.abs(neesFramed(e, cov, R, 2) * 4 - nees(e, cov, yaw)) < 1e-9 * nees(e, cov, yaw), "scale² in the covariance");
  }
});

test("the scale experiment is removed by Sim(3) and by nothing rigid", async () => {
  const { run, neutral, demo: figure } = await import("../trajectory-lab/model.mjs");
  const reference = figure();
  const settings = { ...neutral, scale: 8 };
  const rmse = alignment => run(reference, reference, { ...settings, alignment }).rmse;
  assert.ok(rmse("sim3") < 1e-9);
  assert.ok(Math.abs(run(reference, reference, { ...settings, alignment: "sim3" }).scale - 1 / 1.08) < 1e-12);
  for (const alignment of ["none", "origin", "yaw", "se3"]) assert.ok(rmse(alignment) > 0.1, alignment);
  // With no scale error the experiment leaves the source untouched.
  assert.deepEqual(run(reference, reference, neutral).rmse, 0);
});
