import { test } from "node:test";
import assert from "node:assert/strict";
import { parseTum, evaluate } from "../evaluation.mjs";

const track = [[0, 0, 0, 0], [1, 1, 0, 0], [2, 2, 0, 0]];
test("offset, interpolation and exact endpoint matches", () => {
  const ref = [[10, 0, 0, 0], [12, 2, 0, 0]];
  assert.throws(() => evaluate(track, ref), /overlap/);
  assert.equal(evaluate(track, ref, {offset: 10}).matched, 2);
  const result = evaluate(track, ref, {offset: 10, maxGap: 2});
  assert.equal(result.rmse, 0);
  assert.equal(result.coverage, 1);
});
test("known 3D error, p95 and fixed scale", () => {
  const ref = [[0, 0, 0, 0], [1, 1, 3, 4], [2, 2, 0, 0]];
  const result = evaluate(track, ref);
  assert.equal(result.rmse, Math.sqrt(25/3));
  assert.equal(result.p95, 5);
  const scaled = track.map(([t,x]) => [t, 2*x, 0, 0]);
  assert.ok(evaluate(track, scaled, {alignment:"yaw"}).rmse > 0.8);
});
test("yaw and translation with gravity preserved", () => {
  const ref = track.map(([t,x]) => [t, 4, 8+x, -2]);
  const result = evaluate(track, ref, {alignment:"yaw"});
  assert.ok(result.rmse < 1e-12);
  assert.equal(result.yaw, Math.PI/2);
  assert.throws(() => evaluate(track, [[0,1,1,0],[1,1,1,0]], {alignment:"yaw"}), /unobservable/);
});
test("TUM validation and first-pair translation", () => {
  const ref = parseTum("# example\n0 1 2 3 0 0 0 1\n1 2 2 3 0 0 0 1");
  assert.equal(evaluate(track, ref, {alignment:"origin"}).rmse, 0);
  assert.throws(() => parseTum("0 NaN 1 0 0 0 0 1"), /row 1/);
  assert.throws(() => evaluate(track, [ref[0],ref[0]]), /increasing/);
});
