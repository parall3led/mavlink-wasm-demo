#!/usr/bin/env node
// Check a D455 (or any OVSS v1) recording against the OpenVINS configuration
// before a bench session: will the estimator initialize, does the stream match
// the calibration, are the IMU units, rates and noise what the YAML says?
//
//   node tools/preflight.mjs RUN.ovss path/to/estimator_config.yaml [--json]
//
// The Kalibr files are found from the config's relative_config_imu and
// relative_config_imucam keys. The recording is read in place, a record at a
// time, so long recordings need no memory. Exit status 1 when a check fails.
import { closeSync, openSync, readFileSync, readSync, statSync } from "node:fs";
import { dirname, join } from "node:path";
import { pathToFileURL } from "node:url";

// ---------------------------------------------------------------- YAML values

const valueOf = (text, key) => {
  for (const line of text.split(/\r?\n/)) {
    const m = line.split("#")[0].match(new RegExp(`^\\s*${key}\\s*:\\s*(.*)$`));
    if (m) return m[1].trim().replace(/^"(.*)"$/, "$1");
  }
  return undefined;
};
const numbersIn = text => (text.match(/[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?/g) ?? []).map(Number);

export function readConfig(path) {
  const text = readFileSync(path, "utf8");
  const number = (key, fallback) => { const v = valueOf(text, key); return v === undefined ? fallback : Number(v); };
  const config = {
    gravity: number("gravity_mag", 9.81), window: number("init_window_time", 1), jolt: number("init_imu_thresh", 1),
    tilt: number("init_gravity_max_angle", 45), cameras: number("max_cameras", 1),
  };
  const staticTilt = number("init_static_gravity_max_angle", 5);
  config.staticTilt = staticTilt >= 0 ? staticTilt : config.tilt;
  config.staticTiltSet = valueOf(text, "init_static_gravity_max_angle") !== undefined;
  const imu = readFileSync(join(dirname(path), valueOf(text, "relative_config_imu") ?? "kalibr_imu_chain.yaml"), "utf8");
  const imucam = readFileSync(join(dirname(path), valueOf(text, "relative_config_imucam") ?? "kalibr_imucam_chain.yaml"), "utf8");
  for (const key of ["accelerometer_noise_density", "gyroscope_noise_density"]) config[key] = Number(valueOf(imu, key));
  config.imuRate = Number(valueOf(imu, "update_rate"));
  config.camera = {
    intrinsics: numbersIn(valueOf(imucam, "intrinsics") ?? ""), distortion: numbersIn(valueOf(imucam, "distortion_coeffs") ?? ""),
    resolution: numbersIn(valueOf(imucam, "resolution") ?? ""), model: valueOf(imucam, "distortion_model"),
    topic: valueOf(imucam, "rostopic") ?? "",
  };
  return config;
}

// ---------------------------------------------------------------- OVSS scan

// Camera records, IMU rows and frame headers, reading pixels never.
export function scanSensorStream(path) {
  const fd = openSync(path, "r"), size = statSync(path).size, buffer = Buffer.alloc(1 << 16);
  let at = 0;
  const read = n => {
    if (at + n > size) throw new Error(`truncated: ${n} bytes needed at offset ${at}`);
    const chunk = n <= buffer.length ? buffer : Buffer.alloc(n);
    readSync(fd, chunk, 0, n, at);
    at += n;
    return chunk;
  };
  const out = { cameras: [], imu: [], frames: [], ended: false, truncated: null };
  try {
    const head = read(8);
    if (head.toString("latin1", 0, 4) !== "OVSS") throw new Error("not an OVSS sensor stream");
    if (head.readUInt32LE(4) !== 1) throw new Error(`OVSS version ${head.readUInt32LE(4)} (expected 1)`);
    while (at < size) {
      const tag = String.fromCharCode(read(1)[0]);
      if (tag === "I") {
        const b = read(64);
        out.imu.push([0, 1, 2, 3, 4, 5, 6].map(k => b.readDoubleLE(8 * k)));
      } else if (tag === "F") {
        const b = read(32);
        const frame = { cam: b.readUInt32LE(0), t: b.readDoubleLE(4), exposure: b.readFloatLE(12), width: b.readInt32LE(24), height: b.readInt32LE(28) };
        if (!(frame.width > 0 && frame.height > 0)) throw new Error(`invalid frame size at offset ${at}`);
        if (at + frame.width * frame.height > size) throw new Error("truncated inside a frame");
        at += frame.width * frame.height;
        out.frames.push(frame);
      } else if (tag === "C") {
        const b = read(48);
        const camera = { cam: b.readUInt32LE(0), width: b.readInt32LE(4), height: b.readInt32LE(8),
          intrinsics: [0, 1, 2, 3].map(k => b.readDoubleLE(12 + 8 * k)) };
        const nd = b.readUInt32LE(44);
        const d = read(8 * nd);
        camera.distortion = Array.from({ length: nd }, (_, k) => d.readDoubleLE(8 * k));
        const tail = read(13);
        camera.model = tail[0] === 1 ? "equidistant" : "radtan";
        const length = tail.readUInt32LE(9);
        camera.name = read(length).toString("utf8", 0, length);
        out.cameras.push(camera);
      } else if (tag === "E") {
        out.ended = true;
        break;
      } else throw new Error(`unknown record tag ${tag.charCodeAt(0)} at offset ${at - 1}`);
    }
  } catch (error) {
    out.truncated = error.message;
  } finally {
    closeSync(fd);
  }
  return out;
}

// ---------------------------------------------------------------- checks

const median = v => { const s = [...v].sort((a, b) => a - b); return s.length ? s[Math.floor(s.length / 2)] : NaN; };
const norm = v => Math.hypot(...v);
const mean = rows => rows[0].map((_, k) => rows.reduce((s, r) => s + r[k], 0) / rows.length);
// OpenVINS's static-init excitation: RMS deviation of the 3D accelerometer vector.
const excitation = rows => {
  if (rows.length < 3) return NaN;
  const m = mean(rows);
  return Math.sqrt(rows.reduce((s, r) => s + r.reduce((q, v, k) => q + (v - m[k]) ** 2, 0), 0) / (rows.length - 1));
};

export function preflight(stream, config) {
  const checks = [];
  const add = (level, name, text) => checks.push({ level, name, text });
  const { cameras, imu, frames } = stream;

  if (stream.truncated) add("fail", "stream", `${stream.truncated}; the replay stops there`);
  else if (!stream.ended) add("warn", "stream", "no end record: the producer was killed before it finished; the replay reports a truncated stream but keeps what came before");
  else add("ok", "stream", `${cameras.length} camera, ${imu.length} IMU samples, ${frames.length} frames`);

  // Camera against the calibration.
  const camera = cameras.find(c => c.cam === 0), cal = config.camera;
  if (!camera) add("fail", "camera", "no camera 0 record");
  else {
    const [w, h] = cal.resolution;
    if (camera.width !== w || camera.height !== h)
      add("fail", "resolution", `stream ${camera.width}x${camera.height}, calibration ${w}x${h}: the estimator would use intrinsics for another image size`);
    else add("ok", "resolution", `${w}x${h}`);
    const [fx, fy, cx, cy] = camera.intrinsics, [cfx, cfy, ccx, ccy] = cal.intrinsics;
    const focal = Math.max(Math.abs(fx / cfx - 1), Math.abs(fy / cfy - 1)), centre = Math.hypot(cx - ccx, cy - ccy);
    const text = `factory focal ${fx.toFixed(1)} vs calibration ${cfx.toFixed(1)} (${(100 * focal).toFixed(1)}%), centre ${centre.toFixed(1)} px apart`;
    add(focal > 0.03 || centre > 10 ? "warn" : "ok", "intrinsics",
      text + (focal > 0.03 || centre > 10 ? ": the calibration looks like another camera or stream" : ""));
    const ir = /ir|infrared/i.test(camera.name), color = /colou?r|rgb/i.test(camera.name);
    if ((ir && /colou?r|rgb/i.test(cal.topic)) || (color && /ir|infra/i.test(cal.topic)))
      add("warn", "stream", `stream "${camera.name}" but the calibration's topic is "${cal.topic}"`);
    if (cal.model && !cal.model.includes(camera.model === "radtan" ? "radtan" : "equi"))
      add("warn", "distortion", `stream model ${camera.model}, calibration ${cal.model}`);
  }

  // Frames.
  if (frames.length > 2) {
    const dt = frames.slice(1).map((f, i) => f.t - frames[i].t), step = median(dt);
    const back = dt.filter(d => d <= 0).length, dropped = dt.filter(d => d > 1.5 * step).reduce((n, d) => n + Math.round(d / step) - 1, 0);
    add(back ? "fail" : dropped > 0.01 * frames.length ? "warn" : "ok", "frames",
      `${(1 / step).toFixed(1)} fps, ${dropped} dropped${back ? `, ${back} out of order` : ""}`);
    const exposure = median(frames.map(f => f.exposure)) * 1000;
    if (exposure > 15) add("warn", "exposure", `median exposure ${exposure.toFixed(1)} ms blurs features at walking speed; add light or cap auto-exposure`);
    else if (exposure > 0) add("ok", "exposure", `median ${exposure.toFixed(1)} ms`);
  } else add("fail", "frames", `${frames.length} frames`);

  // IMU rate, ordering and overlap with the frames.
  if (imu.length < 100) { add("fail", "imu", `${imu.length} IMU samples`); return checks; }
  const dt = imu.slice(1).map((r, i) => r[0] - imu[i][0]), step = median(dt);
  const back = dt.filter(d => d <= 0).length, gaps = dt.filter(d => d > 3 * step).length;
  add(back || gaps ? "warn" : "ok", "imu", `${(1 / step).toFixed(0)} Hz` + (gaps ? `, ${gaps} gaps over ${(3 * step * 1000).toFixed(0)} ms` : "") +
    (back ? `, ${back} out of order (the replay drops them)` : ""));
  // A frame or two past either end only goes unused; more means the IMU started late or stopped early.
  if (frames.length && (imu[0][0] > frames[0].t + 0.1 || imu.at(-1)[0] < frames.at(-1).t - 0.1))
    add("warn", "overlap", `IMU covers ${imu[0][0].toFixed(3)} to ${imu.at(-1)[0].toFixed(3)} s, frames ${frames[0].t.toFixed(3)} to ${frames.at(-1).t.toFixed(3)} s`);

  // Static initialization: a still window, then a jolt in the newest half window.
  const half = config.window / 2;
  const at = t => { let lo = 0, hi = imu.length; while (lo < hi) { const m = (lo + hi) >> 1; if (imu[m][0] < t) lo = m + 1; else hi = m; } return lo; };
  const accel = (a, b) => imu.slice(at(a), at(b)).map(r => r.slice(4, 7));
  let jolt = null, best = 0;
  for (let t = imu[0][0] + config.window; t <= imu.at(-1)[0]; t += 0.02) {
    const newest = excitation(accel(t - half, t)), older = excitation(accel(t - 2 * half, t - half));
    if (older < config.jolt) best = Math.max(best, newest);
    if (newest >= config.jolt && older < config.jolt) { jolt = t; break; }
  }
  if (jolt === null) {
    add("fail", "initialization", `no jolt: the accelerometer's spread never passes init_imu_thresh ${config.jolt} m/s² right after a still ${half} s (best ${best.toFixed(2)}). OpenVINS waits for one; shake the camera after the still start`);
    return checks;
  }
  add("ok", "initialization", `jolt at ${(jolt - imu[0][0]).toFixed(2)} s into the IMU stream`);

  // The still window before the jolt: units, the static-init tilt gate and noise.
  const still = imu.slice(at(jolt - 2 * half), at(jolt - half));
  const a = mean(still.map(r => r.slice(4, 7))), g = norm(a);
  if (Math.abs(g / config.gravity - 1) > 0.05)
    add("fail", "accelerometer", `|a| at rest ${g.toFixed(3)}, gravity_mag ${config.gravity}` + (Math.abs(g - 1) < 0.1 ? ": the accelerometer reports g, not m/s²" : ""));
  else add("ok", "accelerometer", `|a| at rest ${g.toFixed(3)} m/s²`);
  const tilt = Math.acos(Math.max(-1, Math.min(1, -a[2] / g))) * 180 / Math.PI;
  add(tilt > config.staticTilt ? "fail" : "ok", "gravity gate",
    `at rest gravity is ${tilt.toFixed(1)}° from the IMU's -z axis; the static initializer allows ${config.staticTilt}°` +
    (config.staticTiltSet ? "" : " (init_static_gravity_max_angle unset, default 5)") +
    (tilt > config.staticTilt ? ". It will refuse to start: set init_static_gravity_max_angle: 180.0" : ""));
  const w = mean(still.map(r => r.slice(1, 4)));
  if (norm(w) > 0.1) add("warn", "gyroscope", `${norm(w).toFixed(3)} rad/s at rest: moving, or not in rad/s`);
  // White-noise density from the still window, against the YAML (rough: ~1 s of data).
  const density = (k, m) => Math.sqrt(still.reduce((s, r) => s + (r[k] - m) ** 2, 0) / (still.length - 1) * step);
  const measured = {
    accelerometer_noise_density: Math.max(...[4, 5, 6].map(k => density(k, a[k - 4]))),
    gyroscope_noise_density: Math.max(...[1, 2, 3].map(k => density(k, w[k - 1]))),
  };
  for (const key of ["accelerometer_noise_density", "gyroscope_noise_density"]) {
    const ratio = measured[key] / config[key];
    add(ratio > 3 || ratio < 1 / 3 ? "warn" : "ok", key.split("_")[0] + " noise",
      `${measured[key].toExponential(2)} measured at rest vs ${config[key].toExponential(2)} in the YAML (${ratio.toFixed(1)}×)` +
      (ratio > 3 ? ": the filter will trust the IMU too much; measure it with ovss-imu-cal" : ratio < 1 / 3 ? ": the YAML is conservative or the rest was too short" : ""));
  }
  return checks;
}

if (import.meta.url === pathToFileURL(process.argv[1] ?? "").href) {
  const args = process.argv.slice(2), json = args.includes("--json"), [run, config] = args.filter(a => a !== "--json");
  if (!run || !config) { console.error("node tools/preflight.mjs RUN.ovss estimator_config.yaml [--json]"); process.exit(2); }
  const checks = preflight(scanSensorStream(run), readConfig(config));
  if (json) console.log(JSON.stringify(checks, null, 2));
  else for (const c of checks) console.log(`${c.level.toUpperCase().padEnd(4)}  ${c.name.padEnd(14)} ${c.text}`);
  process.exit(checks.some(c => c.level === "fail") ? 1 : 0);
}
