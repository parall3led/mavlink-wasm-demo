// The OpenVINS result-stream reader against a real ov_msckf_replay output,
// checked field by field with the fork's own Python parser (zstudio
// read_results), plus resets and truncation built here.
import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { afterStartup, readResults, resultsToTum, resultsTrack, streamKind, summarizeResults } from "../openvins.mjs";
import { readTum } from "../evaluation.mjs";

const fixture = name => readFileSync(new URL("fixtures/" + name, import.meta.url));
const bytes = fixture("openvins_results.ovvr");
const expected = JSON.parse(fixture("openvins_results.json"));

test("every state and message matches the reference parser", () => {
  const results = readResults(bytes);
  assert.equal(streamKind(bytes), "OVVR");
  assert.equal(results.states.length, expected.states.length);
  results.states.forEach((s, i) => assert.deepEqual(s, expected.states[i], `state ${i}`));
  assert.deepEqual(results.messages.map(({ level, text }) => ({ level: ["info", "warning", "error"].indexOf(level), text })), expected.messages);
  assert.equal(results.ok, expected.ok);
  assert.equal(results.tracks, 1);
  assert.equal(results.points, 1);
});

test("the summary finds initialization, zero-velocity updates and IMU-only time", () => {
  const summary = summarizeResults(readResults(bytes));
  const first = expected.states.find(s => s.initialized);
  assert.equal(summary.initialized, first.t);
  assert.equal(summary.poses.length, expected.states.filter(s => s.initialized).length);
  assert.equal(summary.resets.length, 0);
  // The replay announced the same initialization time.
  assert.match(expected.messages.at(-1).text, new RegExp("initialized at t=" + first.t.toFixed(3)));
  const zupt = summary.zupt.reduce((n, [a, b]) => n + expected.states.filter(s => s.initialized && s.zupt && s.t >= a && s.t <= b).length, 0);
  assert.equal(zupt, expected.states.filter(s => s.initialized && s.zupt).length);
  assert.ok(summary.unaided.length >= 1);
});

test("20-column TUM output: poses, diagonal covariances, readable by the lab", () => {
  const { text } = resultsToTum(readResults(bytes));
  const rows = text.trim().split("\n").filter(l => !l.startsWith("#"));
  const poses = expected.states.filter(s => s.initialized);
  assert.equal(rows.length, poses.length);
  rows.forEach((row, i) => {
    const v = row.split(" ").map(Number);
    assert.equal(v.length, 20);
    const s = poses[i];
    assert.ok(Math.abs(v[0] - s.t) < 1e-9);
    [...s.p, ...s.q].forEach((x, k) => assert.ok(Math.abs(v[1 + k] - x) < 1e-9));
    assert.deepEqual([v[8], v[11], v[13]].map(x => +x.toFixed(9)), s.sigmaAttitude.map(x => +(x * x).toFixed(9)));
    assert.deepEqual([v[14], v[17], v[19]].map(x => +x.toFixed(9)), s.sigmaPosition.map(x => +(x * x).toFixed(9)));
    assert.deepEqual([v[9], v[10], v[12], v[15], v[16], v[18]], [0, 0, 0, 0, 0, 0]);
  });
  const parsed = readTum(text);
  assert.equal(parsed.points.length, poses.length);
  assert.equal(parsed.points[0][5].length, 6);
});

// A synthetic stream in the replay's layout, for what the fixture cannot show.
function stream(states, { end = true } = {}) {
  const parts = [Buffer.from("OVVR"), u32(1)];
  for (const [t, flags, features = 10] of states) {
    const doubles = [t, 0, 0, 0, 1, t, 2 * t, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0.01, 0.01, 0.02, 0.02, 0.02];
    const head = Buffer.alloc(8 * 23 + 1);
    doubles.slice(0, 23).forEach((v, i) => head.writeDoubleLE(v, 8 * i));
    head.writeUInt8(0, 8 * 23);
    const tail = Buffer.alloc(8 + 1 + 8);
    tail.writeDoubleLE(1, 0); tail.writeUInt8(flags, 8); tail.writeUInt32LE(0, 9); tail.writeUInt32LE(features, 13);
    parts.push(Buffer.from("S"), head, tail);
  }
  if (end) parts.push(Buffer.from("E"), Buffer.from([1]));
  return Buffer.concat(parts);
}
function u32(v) { const b = Buffer.alloc(4); b.writeUInt32LE(v); return b; }

test("a dropped initialized flag is a reset, written as # reset", () => {
  const results = readResults(stream([[1, 0], [2, 1], [3, 1], [4, 0], [5, 0], [6, 1], [7, 1], [8, 1]]));
  const { text, summary } = resultsToTum(results);
  assert.deepEqual(summary.resets, [6]);
  assert.equal(summary.poses.length, 5);
  const parsed = readTum(text);
  assert.deepEqual(parsed.resets, [6]);
  const track = resultsTrack(results);
  assert.deepEqual(track.resets, [6]);
  assert.match(track.message, /1 reset/);
});

test("IMU-only spans after start-up and a cut-short stream are reported", () => {
  // Features mature after initialization at t = 1: the start-up stretch is not counted.
  const results = readResults(stream([[1, 1, 0], [2, 1, 0], [3, 1], [5, 1], [6, 1, 0], [7, 1, 0], [7.1, 1], [7.2, 1, 1],
    [8, 1, 0], [9, 1], [10, 3]], { end: false }));
  const summary = summarizeResults(results);
  assert.deepEqual(summary.unaided, [[1, 2], [6, 7], [7.2, 8]]);
  assert.deepEqual(afterStartup(summary.unaided, summary.initialized), [[6, 7], [7.2, 8]]);
  assert.deepEqual(afterStartup(summary.unaided, summary.initialized, { join: 0.5 }), [[6, 8]]);
  assert.deepEqual(summary.zupt, [[10, 10]]);
  assert.equal(summary.ended, false);
  assert.equal(resultsTrack(results).message, "OpenVINS results · IMU only 1.8 s · stream cut short");
});

test("wrong or damaged streams are refused with a reason", () => {
  assert.throws(() => readResults(Buffer.from("OVSS\x01\x00\x00\x00")), /Not an OVVR stream/);
  assert.throws(() => readResults(Buffer.from("OVVR\x02\x00\x00\x00")), /version 2/);
  assert.throws(() => readResults(Buffer.concat([Buffer.from("OVVR"), u32(1), Buffer.from("S"), Buffer.alloc(20)])), /Truncated/);
  assert.throws(() => readResults(Buffer.concat([Buffer.from("OVVR"), u32(1), Buffer.from("X")])), /Unknown OVVR record tag 88/);
  assert.equal(resultsTrack(readResults(stream([[1, 0], [2, 0]]))).message, "OpenVINS results · never initialized");
});
