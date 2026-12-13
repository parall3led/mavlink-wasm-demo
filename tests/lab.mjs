import test from "node:test";
import assert from "node:assert/strict";
import {demo, readRecording, simulate, run, neutral, locate, gridTicks} from "../trajectory-lab/model.mjs";

const track = demo();
const straight = Array.from({length: 101}, (_,i) => [i/10, i/5, 0, 0]);
const experiment = (params, path=track) => run(path, path, {...neutral,...params});

test("clock shifts matching, excludes uncovered ends and preserves absolute input time", () => {
  for (const clock of [500, -500]) {
    const r = experiment({clock}, straight);
    assert.equal(r.matched, 96);
    assert.ok(Math.abs(r.rmse - 1) < 1e-10);
  }
  assert.equal(experiment({}).rmse, 0);
});
test("noise and loss are repeatable and independent", () => {
  const noisy = simulate(track, {...neutral, noise: 10});
  const sparse = simulate(track, {...neutral, noise: 10, loss: 50});
  assert.deepEqual(sparse, simulate(track, {...neutral, noise: 10, loss: 50}));
  const map = new Map(noisy.map(p => [p[0],p]));
  for (const p of sparse) assert.deepEqual(p, map.get(p[0]));
  const r = experiment({loss:50});
  assert.ok(r.retained > .45 && r.retained < .55);
  assert.equal(r.matchedFraction, r.retained);
  assert.equal(r.rmse, 0);
  assert.ok(Math.abs(experiment({noise:10}).rmse - Math.sqrt(3)*.1) < .015);
});
test("linear drift is expressed in centimetres per second", () => {
  assert.ok(Math.abs(experiment({drift:5}).samples.at(-1).error - 2) < 1e-10);
});
test("yaw fit removes rotation around first pose and retains raw score", () => {
  const r = experiment({yaw:25, alignment:"yaw"});
  assert.ok(r.rmse < 1e-10 && r.raw > 1);
});
test("invalid input, disjoint clocks and timestamp cursor", () => {
  assert.throws(() => readRecording("bad data"));
  assert.throws(() => readRecording("0 0 0 0 0 0 0 1\n".repeat(3)), /increase/);
  assert.throws(() => run(straight, straight.map(([t,...p])=>[t+30,...p]),neutral), /overlap/);
  const s = [{time:1},{time:3},{time:10}];
  assert.deepEqual([-1,2.5,5,8,12].map(t=>locate(s,t)),[0,1,1,2,2]);
});

test("yaw rotates accumulated source-frame drift about the first pose", () => {
  const path = [[10, 3, 4, 5], [12, 4, 6, 5]];
  const [, [, x, y]] = simulate(path, {...neutral, drift: 10, yaw: 90});
  assert.ok(Math.abs(x - 1) < 1e-12);
  assert.ok(Math.abs(y - 5.2) < 1e-12);
});

test("grid spans both margins and preserves small ticks at large offsets", () => {
  assert.deepEqual(gridTicks(0, 600, 100), [-3, -2, -1, 0, 1, 2, 3]);
  const ticks = gridTicks(1000000, 400, 80000);
  assert.ok(ticks.length >= 3);
  assert.equal(new Set(ticks).size, ticks.length);
  assert.deepEqual(gridTicks(0, 0, 0), []);
});
