import assert from "node:assert/strict";
import test from "node:test";
import replay from "../replay.js";

const { fitTrack, ReplayClock } = replay;

test("asymmetric NED tracks stay centered and preserve scale", () => {
  const points = [{ x: 200, y: -4 }, { x: 210, y: -2 }];
  const project = fitTrack(points, 500, 200, 20);
  assert.deepEqual(points.map(project), [{ px: 234, py: 180 }, { px: 266, py: 20 }]);
  assert.deepEqual(fitTrack([points[0]], 500, 200)(points[0]), { px: 250, py: 100 });
});

test("refresh rate does not change byte consumption", () => {
  for (const fps of [30, 60, 120, 144]) {
    const clock = new ReplayClock();
    clock.reset(0);
    let bytes = 0;
    for (let i = 1; i <= fps; i++) bytes += clock.take(1000 * i / fps, 2000);
    assert.ok(Math.abs(bytes - 2000) <= 1);
    clock.reset(5000);
    assert.equal(clock.take(5010, 2000), 20);
    assert.equal(clock.take(99999, 2000), 200);
  }
});
