import { evaluate, readTum, multiply, aboutZ } from "../evaluation.mjs";
import { closure, relativeDrift, quantile } from "./metrics.mjs";

export const neutral = { clock: 0, noise: 0, loss: 0, drift: 0, yaw: 0, scale: 0, claimed: 0, outage: 0,
  alignment: "none", fitWindow: 0, seed: 455 };

// Kalibr continuous-time noise densities. The default is the example output
// in the ovss-imu-cal README; load your own YAML from an Allan-deviation fit.
export const defaultImu = {
  label: "ovss-imu-cal example",
  accelerometer_noise_density: 2.057220e-02,  // m/s²/√Hz
  accelerometer_random_walk: 3.641831e-04,    // m/s³/√Hz
  gyroscope_noise_density: 5.277385e-03,      // rad/s/√Hz
  gyroscope_random_walk: 9.441613e-05,        // rad/s²/√Hz
};
const IMU_KEYS = ["accelerometer_noise_density", "accelerometer_random_walk",
  "gyroscope_noise_density", "gyroscope_random_walk"];

// Read the four noise densities from Kalibr imu.yaml or ovss-imu-cal output.
export function parseImu(text, label = "IMU YAML") {
  const imu = { label };
  for (const line of text.split(/\r?\n/)) {
    const match = line.split("#")[0].match(/^\s*([a-z_]+)\s*:\s*([-+0-9.eE]+)\s*$/);
    if (match && IMU_KEYS.includes(match[1])) imu[match[1]] = Number(match[2]);
  }
  for (const key of IMU_KEYS)
    if (!(imu[key] > 0) || !Number.isFinite(imu[key])) throw Error("IMU YAML needs a positive " + key + ".");
  return imu;
}
export const presets = {
  clock: { clock: 400 },
  noise: { noise: 12 },
  loss: { loss: 35 },
  drift: { drift: 6 },
  yaw: { yaw: 18 },
  scale: { scale: 8 },
  claimed: { noise: 12, claimed: 4 },
  outage: { outage: 5 },
};

// Attitude follows the direction of travel: yaw from the horizontal
// velocity, nose-up pitch from the climb angle, no roll.
export function demo() {
  return Array.from({ length: 1201 }, (_, i) => {
    const t = i / 30;
    const u = t * Math.PI / 20;
    const dx = -9 * Math.sin(u) + 3.3 * Math.cos(3*u);
    const dy = 6.6 * Math.cos(2*u) - 1.55 * Math.sin(u);
    const dz = 2.4 * Math.cos(3*u);
    const pitch = Math.atan2(dz, Math.hypot(dx, dy));
    const attitude = multiply(aboutZ(Math.atan2(dy, dx)), [0, -Math.sin(pitch/2), 0, Math.cos(pitch/2)]);
    return [t, 9 * Math.cos(u) + 1.1 * Math.sin(3*u),
      3.3 * Math.sin(2*u) + 1.55 * Math.cos(u), 0.8 * Math.sin(3*u), attitude];
  });
}

const column = name => name.trim().toLowerCase();

// CSV needs timestamp,x,y,z. Optional columns: qx,qy,qz,qw for attitude,
// pxx,pxy,pxz,pyy,pyz,pzz for position covariance in m², and reset for an
// estimator reset counter. TUM may also use the 20-column OpenVINS form.
export function readTrack(text) {
  const lines = text.trim().split(/\r?\n/).map(line => line.split("#")[0].trim()).filter(Boolean);
  let points, resets = [];
  if (lines[0]?.includes(",")) {
    const header = lines.shift().split(",").map(column);
    const find = keys => keys.map(key => header.indexOf(key));
    const indices = find(["timestamp", "x", "y", "z"]);
    if (indices.includes(-1)) throw Error("CSV needs columns timestamp,x,y,z in seconds and metres.");
    const groups = [["attitude", find(["qx", "qy", "qz", "qw"])],
      ["covariance", find(["pxx", "pxy", "pxz", "pyy", "pyz", "pzz"])]];
    for (const [name, keys] of groups)
      if (keys.includes(-1) && !keys.every(k => k === -1)) throw Error(`CSV ${name} needs all of its columns.`);
    const reset = header.indexOf("reset");
    let counter;
    points = lines.map((line, i) => {
      const fields = line.split(",");
      const number = k => fields[k]?.trim() ? Number(fields[k]) : NaN;
      const row = indices.map(number);
      if (!row.every(Number.isFinite)) throw Error("Invalid CSV position at row " + (i+2));
      for (const [name, keys] of groups) {
        if (keys[0] === -1) { row.push(undefined); continue; }
        const values = keys.map(number);
        if (!values.every(Number.isFinite)) throw Error(`Invalid CSV ${name} at row ${i+2}`);
        if (name === "attitude") {
          const n = Math.hypot(...values);
          if (!(n > 1e-9)) throw Error("Invalid CSV attitude at row " + (i+2));
          row.push(values.map(v => v / n));
        } else row.push(values);
      }
      if (reset >= 0) {
        const value = number(reset);
        if (!Number.isFinite(value)) throw Error("Invalid CSV reset at row " + (i+2));
        if (counter !== undefined && value !== counter) resets.push(row[0]);
        counter = value;
      }
      while (row.length > 4 && row.at(-1) === undefined) row.pop();
      return row;
    });
  } else ({ points, resets } = readTum(text));
  if (points.length < 3 || points.length > 50000) throw Error("Use 3 to 50,000 poses.");
  for (let i = 0; i < points.length; i++) {
    if (i && points[i][0] <= points[i-1][0]) throw Error("Timestamps must increase on every row.");
    if (points[i].slice(0, 4).some(v => Math.abs(v) > 1e11)) throw Error("Check units. Use seconds and metres.");
  }
  return { points, resets };
}

export function readRecording(text) {
  return readTrack(text).points;
}

// Closed-form inertial drift from a perfect state, proved in
// proofs/inertial_drift.py: standard deviation of position error per
// horizontal axis and along Z after t seconds of IMU-only navigation, for
// small angles and specific force g along Z.
export function outageLaw(imu, t) {
  const g = 9.80665;
  const vertical = imu.accelerometer_noise_density ** 2 * t ** 3 / 3 + imu.accelerometer_random_walk ** 2 * t ** 5 / 20;
  const horizontal = vertical + g * g * (imu.gyroscope_noise_density ** 2 * t ** 5 / 20 +
    imu.gyroscope_random_walk ** 2 * t ** 7 / 252);
  return { horizontal: Math.sqrt(horizontal), vertical: Math.sqrt(vertical) };
}

// Probability that the 3D error after t seconds is within r. The horizontal
// part is Rayleigh and the vertical Gaussian, so
//   P(R <= r) = integral over |z| <= r/s_v of phi(z) (1 - exp(-(r² - s_v² z²) / (2 s_h²))) dz,
// done here with Simpson's rule.
export function outageCoverage(imu, t, r) {
  const { horizontal: h, vertical: v } = outageLaw(imu, t);
  if (!(r > 0)) return 0;
  if (!(h > 0)) return 1;
  if (!(v > 1e-12 * h)) return 1 - Math.exp(-r * r / (2 * h * h));
  const top = Math.min(r / v, 9), n = 200, step = 2 * top / n;
  let sum = 0;
  for (let i = 0; i <= n; i++) {
    const z = -top + i * step;
    const f = Math.exp(-z * z / 2) / Math.sqrt(2 * Math.PI) *
      (1 - Math.exp(-Math.max(0, r * r - v * v * z * z) / (2 * h * h)));
    sum += f * (i === 0 || i === n ? 1 : i % 2 ? 4 : 2);
  }
  return Math.min(1, sum * step / 3);
}

// Radius that holds `level` of the 3D error after t seconds, by bisection.
export function outageRadius(imu, t, level = 0.95) {
  if (!(t > 0)) return 0;
  const { horizontal, vertical } = outageLaw(imu, t);
  let low = 0, high = 4 * Math.hypot(horizontal, vertical) + 1e-12;
  while (outageCoverage(imu, t, high) < level) high *= 2;
  for (let i = 0; i < 60; i++) {
    const mid = (low + high) / 2;
    if (outageCoverage(imu, t, mid) < level) low = mid; else high = mid;
  }
  return high;
}

// Longest IMU-only stretch whose error stays within `tolerance` metres with
// the given probability. The radius grows monotonically with t.
export function outageHold(imu, tolerance, level = 0.95) {
  let low = 0, high = 1;
  while (outageRadius(imu, high, level) < tolerance && high < 3600) high *= 2;
  for (let i = 0; i < 50; i++) {
    const mid = (low + high) / 2;
    if (outageRadius(imu, mid, level) < tolerance) low = mid; else high = mid;
  }
  return low;
}

// Inertial-only error during a vision outage centred in the run. The state is
// perfect when vision drops (a best case), then tilt, velocity and position
// errors grow from white noise and bias random walk at the given densities:
//   dθ' = n_g + b_g,   dv' = dθ × f + n_a + b_a,   dp' = dv,
// with specific force f from the reference motion plus gravity along +Z.
// When vision returns, the position and heading errors stay, so later motion
// is offset and turned; roll, pitch and velocity are observable again.
function outageErrors(source, seconds, imu, seed) {
  const errors = new Array(source.length).fill(null);
  if (!(seconds > 0)) return errors;
  const t0 = source[0][0], span = source.at(-1)[0] - t0;
  const start = t0 + Math.max(0, (span - seconds) / 2), end = start + seconds;
  const uniform = random(seed ^ 0x9e3779b9);
  const normal = () => Math.sqrt(-2 * Math.log(uniform())) * Math.cos(2 * Math.PI * uniform());
  const vec = () => [normal(), normal(), normal()];
  const at = i => source[Math.max(0, Math.min(source.length - 1, i))];
  const acceleration = i => {
    const [a, b, c] = [at(i - 3), at(i), at(i + 3)];
    const h1 = b[0] - a[0], h2 = c[0] - b[0];
    if (!(h1 > 0 && h2 > 0)) return [0, 0, 0];
    return [1, 2, 3].map(k => 2 * ((c[k] - b[k]) / h2 - (b[k] - a[k]) / h1) / (h1 + h2));
  };
  let theta = [0, 0, 0], bg = [0, 0, 0], ba = [0, 0, 0], v = [0, 0, 0], p = [0, 0, 0], last = null, stop = 0;
  for (let i = 0; i < source.length; i++) {
    const time = source[i][0];
    if (time < start) continue;
    if (time > end) {
      // Vision tracks again, but in a frame turned by the heading error about
      // where the outage ended, so later motion is rotated as well as offset.
      const [pivot, now] = [source[stop], source[i]];
      const dx = now[1] - pivot[1], dy = now[2] - pivot[2], c = Math.cos(theta[2]) - 1, s = Math.sin(theta[2]);
      errors[i] = { position: [p[0] + c * dx - s * dy, p[1] + s * dx + c * dy, p[2]], heading: theta[2] };
      continue;
    }
    stop = i;
    if (last !== null) {
      const dt = time - last, root = Math.sqrt(dt);
      const a = acceleration(i), f = [a[0], a[1], a[2] + 9.80665];
      const ng = vec(), na = vec(), wg = vec(), wa = vec();
      theta = theta.map((x, k) => x + imu.gyroscope_noise_density * root * ng[k] + bg[k] * dt);
      bg = bg.map((x, k) => x + imu.gyroscope_random_walk * root * wg[k]);
      const tilt = [theta[1] * f[2] - theta[2] * f[1], theta[2] * f[0] - theta[0] * f[2], theta[0] * f[1] - theta[1] * f[0]];
      const dv = tilt.map((x, k) => x * dt + imu.accelerometer_noise_density * root * na[k] + ba[k] * dt);
      ba = ba.map((x, k) => x + imu.accelerometer_random_walk * root * wa[k]);
      p = p.map((x, k) => x + (v[k] + dv[k] / 2) * dt);
      v = v.map((x, k) => x + dv[k]);
    }
    last = time;
    errors[i] = { position: p, heading: theta[2], tilt: theta, active: true };
  }
  return errors;
}

// Run the error-state Kalman filter (src/eskf.hpp, compiled to WebAssembly)
// on a simulated IMU along the figure eight. The IMU uses `imu`; the filter
// assumes those densities times `tuning`. Fixes stop for `outage` seconds in
// the middle. Returns truth and estimate in the lab's pose format; each
// estimate pose also carries the RMS position error allowed by the posterior
// Cramér-Rao bound.
export function runFilter(module, { seed = 1, duration = 40, fixRate = 10, fixSigma = 0.03, outage = 0,
                                    imu = defaultImu, tuning = 1, rate = 20 } = {}) {
  const start = outage > 0 ? (duration - outage) / 2 : 0, end = outage > 0 ? start + outage : 0;
  const count = module._malloc(4);
  const pointer = module._eskf_run(seed >>> 0, duration, fixRate, fixSigma, start, end,
    imu.accelerometer_noise_density, imu.accelerometer_random_walk,
    imu.gyroscope_noise_density, imu.gyroscope_random_walk, tuning, rate, count);
  const rows = module.HEAP32[count >> 2];
  module._free(count);
  if (!pointer) throw Error("The filter ran out of memory.");
  const data = module.HEAPF64.slice(pointer >> 3, (pointer >> 3) + rows * 28);
  module._eskf_free(pointer);
  const truth = [], estimate = [];
  for (let r = 0; r < rows; r++) {
    const row = data.subarray(r * 28, r * 28 + 28);
    truth.push([row[0], row[1], row[2], row[3], Array.from(row.subarray(4, 8))]);
    estimate.push([row[0], row[8], row[9], row[10], Array.from(row.subarray(11, 15)), Array.from(row.subarray(21, 27)), row[27]]);
  }
  return { truth, estimate, outage: outage > 0 ? [start, end] : null };
}

// Mean of squared position error over the Cramér-Rao bound across the poses
// of several filter runs: an estimate of the expected efficiency, which is 1
// for an estimator that attains the bound.
export function filterEfficiency(runs) {
  let sum = 0, count = 0;
  for (const { truth, estimate } of runs)
    estimate.forEach((p, i) => {
      const t = truth[i];
      sum += ((p[1] - t[1]) ** 2 + (p[2] - t[2]) ** 2 + (p[3] - t[3]) ** 2) / p[6] ** 2;
      count++;
    });
  return sum / count;
}

function random(seed) {
  let s = seed >>> 0;
  return () => {
    s = (Math.imul(1664525, s) + 1013904223) >>> 0;
    return (s + 0.5) / 4294967296;
  };
}

export function simulate(source, options) {
  const { clock, noise, loss, drift, yaw, seed } = options;
  const claimed = options.claimed || 0;
  const uniform = random(seed);
  const drop = random(seed ^ 0x5f3759df);
  const normal = () => Math.sqrt(-2 * Math.log(uniform())) * Math.cos(2 * Math.PI * uniform());
  const angle = yaw * Math.PI / 180;
  const turn = aboutZ(angle);
  const variance = (claimed / 100) ** 2;
  const reported = claimed > 0 ? [variance, 0, 0, variance, 0, variance] : null;
  const [start, x0, y0, z0] = source[0];
  // A scale error stretches every displacement from the first pose, as an
  // unresolved monocular scale does. Only a Sim(3) fit removes it.
  const stretch = 1 + (options.scale || 0) / 100;
  const inertial = outageErrors(source, options.outage || 0, options.imu || defaultImu, seed);
  const points = [];
  for (const [index, [time, x, y, z, attitude, covariance, floor]] of source.entries()) {
    // Draw noise even for discarded samples so changing loss preserves shared observations.
    const sigma = noise / 100;
    // Drift along the source-frame X axis first, then yaw-rotate the full
    // displacement. Previously drift was added only to the output X channel,
    // so its direction silently depended on yaw. Fast paths below preserve
    // bit-exact source values when a given perturbation is off.
    const bias = drift / 100 * (time - start);
    let px, py;
    if (!yaw && bias === 0 && stretch === 1) {
      px = x; py = y;
    } else if (!yaw && stretch === 1) {
      px = x + bias; py = y;
    } else {
      const dx = ((x - x0) + bias) * stretch;
      const dy = (y - y0) * stretch;
      px = x0 + dx * Math.cos(angle) - dy * Math.sin(angle);
      py = y0 + dx * Math.sin(angle) + dy * Math.cos(angle);
    }
    const pz = stretch === 1 ? z : z0 + (z - z0) * stretch;
    const point = [
      time + clock / 1000,
      px + sigma * normal(),
      py + sigma * normal(),
      pz + sigma * normal(),
    ];
    let pose = attitude && (yaw ? multiply(turn, attitude) : attitude);
    const lost = inertial[index];
    if (lost) {
      for (let k = 0; k < 3; k++) point[k + 1] += lost.position[k];
      const [a, b, c] = lost.active ? lost.tilt : [0, 0, lost.heading];
      const angle = Math.hypot(a, b, c);
      if (pose && angle > 0) {
        const s = Math.sin(angle / 2) / angle;
        pose = multiply([a * s, b * s, c * s, Math.cos(angle / 2)], pose);
      }
    }
    const reportedCovariance = reported || covariance;
    // A lower bound belongs to the estimation problem, not the estimate, so it
    // carries over unchanged: any perturbation can only add error above it.
    if (pose || reportedCovariance || floor !== undefined) point.push(pose);
    if (reportedCovariance || floor !== undefined) point.push(reportedCovariance);
    if (floor !== undefined) point.push(floor);
    if (drop() >= loss / 100) points.push(point);
  }
  return points;
}

function score(reference, source, settings, resets) {
  const estimate = simulate(source, settings);
  const shifted = resets.map(t => t + settings.clock / 1000);
  const options = { alignment: settings.alignment, maxGap: 0.1, resets: shifted, fitWindow: settings.fitWindow || 0 };
  return { estimate, shifted, options, report: evaluate(estimate, reference, options) };
}

export function run(reference, source, settings, resets = []) {
  const { estimate, shifted, options, report } = score(reference, source, settings, resets);
  const raw = settings.alignment === "none" ? report.rmse :
    evaluate(estimate, reference, {maxGap: 0.1, resets: shifted}).rmse;
  // With a fit window, also report what a fit over the whole run would claim.
  const wholeRun = report.fitWindow ? evaluate(estimate, reference, {...options, fitWindow: 0}).rmse : report.rmse;
  const span = source.at(-1)[0] - source[0][0], lost = Math.min(settings.outage || 0, span);
  const outage = lost > 0 ? [source[0][0] + (span - lost) / 2, source[0][0] + (span + lost) / 2]
    .map(t => t + settings.clock / 1000) : null;
  return { ...report, raw, wholeRun, outage, settings: {...settings}, original: source.length,
    retained: estimate.length / source.length, matchedFraction: report.matched / source.length,
    closure: closure(estimate, reference), drift: relativeDrift(report.samples) };
}

// RMSE across noise, loss and outage seeds. One seed is one draw; this shows how much
// the headline number depends on it. Returns null without random effects.
export function sweep(reference, source, settings, resets = [], count = 32) {
  if (!settings.noise && !settings.loss && !settings.outage) return null;
  const values = [];
  for (let k = 0; k < count; k++) {
    try { values.push(score(reference, source, {...settings, seed: settings.seed + k}, resets).report.rmse); }
    catch { /* a seed can drop every matched pose at extreme loss */ }
  }
  if (values.length < 2) return null;
  values.sort((a, b) => a - b);
  return { count: values.length, low: quantile(values, 0.025), median: quantile(values, 0.5),
    high: quantile(values, 0.975) };
}

export function locate(samples, time) {
  let a = 0, b = samples.length - 1;
  while (a < b) {
    const mid = (a + b) >> 1;
    if (samples[mid].time < time) a = mid + 1;
    else b = mid;
  }
  return a && time - samples[a-1].time < samples[a].time - time ? a-1 : a;
}

// Cover the visible extent, including margins when the other axis limits zoom.
export function gridTicks(center, pixels, scale) {
  if (!(scale > 0) || !Number.isFinite(scale)) return [];
  const exponent = Math.floor(Math.log10(60 / scale));
  const base = 10 ** exponent;
  const step = ([1, 2, 5, 10].find(n => n * base * scale >= 60) || 10) * base;
  const radius = pixels / (2 * scale);
  const start = Math.ceil((center - radius) / step);
  const end = Math.floor((center + radius) / step);
  const digits = Math.max(0, -exponent);
  return Array.from({length: end - start + 1}, (_, i) =>
    Number(((start + i) * step).toFixed(digits)));
}
