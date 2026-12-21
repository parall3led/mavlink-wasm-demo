// Readers for the two binary streams of the ROS-free OpenVINS replay
// (zauberflote1/open_vins, ov_core/src/utils/sensor_stream.h):
//
//   OVSS v1  the sensor stream ov_msckf_replay reads (camera, IMU, frames)
//   OVVR v1  the result stream ov_msckf_replay writes on stdout
//
// The result stream carries more than the replay's --tum file: the marginal
// attitude and position standard deviations, the initialized flag (so
// estimator resets are found without editing the file), zero-velocity
// updates, feature counts and the estimator's own messages. All values are
// little-endian; every record is one tag byte and its payload.

const decoder = new TextDecoder();

class Reader {
  constructor(bytes) {
    this.bytes = bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes);
    this.view = new DataView(this.bytes.buffer, this.bytes.byteOffset, this.bytes.byteLength);
    this.at = 0;
  }
  need(n, what) {
    if (this.at + n > this.bytes.length) throw new Error(`Truncated stream: ${what} needs ${n} bytes at offset ${this.at}.`);
  }
  u8() { this.need(1, "a byte"); return this.view.getUint8(this.at++); }
  u32() { this.need(4, "a u32"); const v = this.view.getUint32(this.at, true); this.at += 4; return v; }
  i32() { this.need(4, "an i32"); const v = this.view.getInt32(this.at, true); this.at += 4; return v; }
  i64() { this.need(8, "an i64"); const v = this.view.getBigInt64(this.at, true); this.at += 8; return Number(v); }
  f32() { this.need(4, "an f32"); const v = this.view.getFloat32(this.at, true); this.at += 4; return v; }
  f64() { this.need(8, "an f64"); const v = this.view.getFloat64(this.at, true); this.at += 8; return v; }
  doubles(n) { return Array.from({ length: n }, () => this.f64()); }
  text(n) { this.need(n, "text"); const s = decoder.decode(this.bytes.subarray(this.at, this.at + n)); this.at += n; return s; }
  skip(n, what) { this.need(n, what); this.at += n; }
  magic(expected) {
    this.need(8, "the header");
    const got = decoder.decode(this.bytes.subarray(0, 4));
    if (got !== expected) throw new Error(`Not an ${expected} stream (starts with "${got.replace(/[^ -~]/g, "?")}").`);
    this.at = 4;
    const version = this.u32();
    if (version !== 1) throw new Error(`${expected} version ${version} is not supported (expected 1).`);
  }
}

export function streamKind(bytes) {
  const head = decoder.decode((bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes)).subarray(0, 4));
  return head === "OVSS" || head === "OVVR" ? head : null;
}

// Sensor stream: camera records, IMU rows [t, wx, wy, wz, ax, ay, az,
// temperature] and frame headers. Pixels are kept only when asked for.
export function readSensorStream(bytes, { pixels = false } = {}) {
  const r = new Reader(bytes);
  r.magic("OVSS");
  const cameras = [], imu = [], frames = [];
  let ended = false;
  while (r.at < r.bytes.length) {
    const tag = String.fromCharCode(r.u8());
    if (tag === "C") {
      const camera = { cam: r.u32(), width: r.i32(), height: r.i32() };
      [camera.fx, camera.fy, camera.cx, camera.cy] = r.doubles(4);
      const nd = r.u32();
      if (nd > 16) throw new Error(`Camera ${camera.cam} has ${nd} distortion terms (at most 16).`);
      camera.distortion = r.doubles(nd);
      camera.model = r.u8() === 1 ? "equidistant" : "radtan";
      camera.readout = r.f64();
      camera.name = r.text(r.u32());
      if (imu.length || frames.length) throw new Error("Camera records must precede sensor data.");
      cameras.push(camera);
    } else if (tag === "I") {
      imu.push(r.doubles(8));
    } else if (tag === "F") {
      const frame = { cam: r.u32(), t: r.f64(), exposure: r.f32(), sync: r.i64(), width: r.i32(), height: r.i32() };
      const size = frame.width * frame.height;
      if (!(frame.width > 0 && frame.height > 0 && size <= 40e6)) throw new Error(`Invalid frame size ${frame.width}x${frame.height}.`);
      if (pixels) { r.need(size, "frame pixels"); frame.pixels = r.bytes.subarray(r.at, r.at + size); }
      r.skip(size, "frame pixels");
      frames.push(frame);
    } else if (tag === "E") {
      ended = true;
      break;
    } else {
      throw new Error(`Unknown OVSS record tag ${tag.charCodeAt(0)} at offset ${r.at - 1}.`);
    }
  }
  return { cameras, imu, frames, ended };
}

// Result stream: one state per camera update, messages with the time of the
// state before them, and the end record.
export function readResults(bytes) {
  const r = new Reader(bytes);
  r.magic("OVVR");
  const states = [], messages = [];
  let ended = false, ok = false, points = 0, tracks = 0;
  while (r.at < r.bytes.length) {
    const tag = String.fromCharCode(r.u8());
    if (tag === "S") {
      const s = { t: r.f64(), q: r.doubles(4), p: r.doubles(3), v: r.doubles(3), bg: r.doubles(3), ba: r.doubles(3),
        sigmaAttitude: r.doubles(3), sigmaPosition: r.doubles(3) };
      const n = r.u8();
      s.calibration = Array.from({ length: n }, () => ({ q: r.doubles(4), p: r.doubles(3), td: r.f64() }));
      s.processing = r.f64();
      const flags = r.u8();
      s.initialized = Boolean(flags & 1);
      s.zupt = Boolean(flags & 2);
      s.slam = r.u32();
      s.msckf = r.u32();
      states.push(s);
    } else if (tag === "P") {
      r.f64();
      r.skip(13 * r.u32(), "points");
      points++;
    } else if (tag === "T") {
      r.f64(); r.u32();
      r.skip(12 * r.u32(), "tracks");
      tracks++;
    } else if (tag === "M") {
      const level = r.u8();
      messages.push({ level: ["info", "warning", "error"][level] ?? "error", text: r.text(r.u32()), after: states.at(-1)?.t ?? null });
    } else if (tag === "E") {
      ended = true;
      ok = r.u8() === 1;
      break;
    } else {
      throw new Error(`Unknown OVVR record tag ${tag.charCodeAt(0)} at offset ${r.at - 1}.`);
    }
  }
  return { states, messages, ended, ok, points, tracks };
}

// Time spans [start, end] where a predicate holds on consecutive states.
function spans(states, holds) {
  const out = [];
  let open = null;
  for (const s of states) {
    if (holds(s)) { if (!open) open = [s.t, s.t]; else open[1] = s.t; }
    else if (open) { out.push(open); open = null; }
  }
  if (open) out.push(open);
  return out;
}

// IMU-only stretches that matter: those after a start-up grace (features take a
// few seconds to mature after initialization, so every run starts with one),
// merged across breaks shorter than `join` seconds (features lost at a cover
// still update once). The lab and the bench scorer both report these.
export function afterStartup(spans_, initialized, { grace = 3, join = 0.2 } = {}) {
  if (initialized === null || initialized === undefined) return [];
  const start = initialized + grace, out = [];
  for (const [a, b] of spans_.map(([a, b]) => [Math.max(a, start), b]).filter(([a, b]) => b > a)) {
    if (out.length && a - out.at(-1)[1] < join) out.at(-1)[1] = b;
    else out.push([a, b]);
  }
  return out;
}

// Poses of the initialized states, segment breaks where the estimator
// re-initialized, and what happened along the way. The quaternion is OpenVINS
// q_GtoI in JPL order, numerically the Hamilton q_ItoG that TUM files use.
export function summarizeResults(results) {
  const poses = [], resets = [];
  let was = false, seen = false;
  for (const s of results.states) {
    if (s.initialized) {
      if (seen && !was) resets.push(s.t);
      poses.push(s);
      seen = true;
    }
    was = s.initialized;
  }
  const initialized = poses.length ? poses[0].t : null;
  return {
    poses, resets, initialized,
    // The camera-IMU calibration as configured: the states before initialization
    // carry the YAML values; online calibration may move them in the first update.
    configured: results.states[0]?.calibration ?? null,
    zupt: spans(poses, s => s.zupt),
    // IMU only: fewer than three features in the update (just after start-up, standing still
    // without parallax, a covered lens, a blank wall, darkness). A covered lens still yields
    // a stray feature now and then once histogram equalization stretches the dark noise.
    unaided: spans(poses, s => s.slam + s.msckf < 3),
    warnings: results.messages.filter(m => m.level !== "info"),
    messages: results.messages,
    ended: results.ended, ok: results.ok,
  };
}

const fixed = v => (Object.is(v, -0) ? 0 : v).toFixed(9);

// 20-column OpenVINS ov_eval TUM: pose, then the upper triangles of the
// attitude and position covariances. The stream carries only the diagonals,
// so the off-diagonal terms are written as zero. Resets become "# reset".
export function resultsToTum(results) {
  const summary = summarizeResults(results);
  const lines = ["# timestamp tx ty tz qx qy qz qw Pr11 Pr12 Pr13 Pr22 Pr23 Pr33 Pt11 Pt12 Pt13 Pt22 Pt23 Pt33",
    "# from an OpenVINS result stream; covariances are diagonal (the stream carries standard deviations only)"];
  const resets = new Set(summary.resets);
  for (const s of summary.poses) {
    if (resets.has(s.t)) lines.push("# reset");
    const [ra, rb, rc] = s.sigmaAttitude.map(x => x * x), [pa, pb, pc] = s.sigmaPosition.map(x => x * x);
    lines.push([s.t, ...s.p, ...s.q, ra, 0, 0, rb, 0, rc, pa, 0, 0, pb, 0, pc].map(fixed).join(" "));
  }
  return { text: lines.join("\n") + "\n", summary };
}

// A result stream as a Trajectory Lab track: [t, x, y, z, quaternion,
// position covariance] rows, resets, and a one-line account of the run.
export function resultsTrack(results) {
  const summary = summarizeResults(results);
  const points = summary.poses.map(s => {
    const n = Math.hypot(...s.q);
    const [a, b, c] = s.sigmaPosition.map(x => x * x);
    return [s.t, ...s.p, s.q.map(v => v / n), [a, 0, 0, b, 0, c]];
  });
  const seconds = list => list.reduce((sum, [a, b]) => sum + (b - a), 0);
  const parts = ["OpenVINS results"];
  if (!summary.poses.length) parts.push("never initialized");
  if (summary.resets.length) parts.push(summary.resets.length + (summary.resets.length === 1 ? " reset" : " resets"));
  const zupt = seconds(summary.zupt), unaided = seconds(afterStartup(summary.unaided, summary.initialized));
  if (zupt) parts.push(`zero-velocity ${zupt.toFixed(1)} s`);
  if (unaided) parts.push(`IMU only ${unaided.toFixed(1)} s`);
  if (summary.warnings.length) parts.push(summary.warnings.map(m => m.text).join("; "));
  if (!summary.ended) parts.push("stream cut short");
  return { points, resets: summary.resets, message: parts.join(" · "), summary };
}
