import { evaluate, readTum, multiply, aboutZ } from "../evaluation.mjs";
import { closure, relativeDrift, quantile } from "./metrics.mjs";

export const neutral = { clock: 0, noise: 0, loss: 0, drift: 0, yaw: 0, claimed: 0, alignment: "none", fitWindow: 0, seed: 455 };
export const presets = {
  clock: { clock: 400 },
  noise: { noise: 12 },
  loss: { loss: 35 },
  drift: { drift: 6 },
  yaw: { yaw: 18 },
  claimed: { noise: 12, claimed: 4 },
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
  const [start, x0, y0] = source[0];
  const points = [];
  for (const [time, x, y, z, attitude, covariance] of source) {
    // Draw noise even for discarded samples so changing loss preserves shared observations.
    const sigma = noise / 100;
    // Drift along the source-frame X axis first, then yaw-rotate the full
    // displacement. Previously drift was added only to the output X channel,
    // so its direction silently depended on yaw. Fast paths below preserve
    // bit-exact source values when a given perturbation is off.
    const bias = drift / 100 * (time - start);
    let px, py;
    if (!yaw && bias === 0) {
      px = x; py = y;
    } else if (!yaw) {
      px = x + bias; py = y;
    } else {
      const dx = (x - x0) + bias;
      const dy = y - y0;
      px = x0 + dx * Math.cos(angle) - dy * Math.sin(angle);
      py = y0 + dx * Math.sin(angle) + dy * Math.cos(angle);
    }
    const point = [
      time + clock / 1000,
      px + sigma * normal(),
      py + sigma * normal(),
      z + sigma * normal(),
    ];
    const reportedCovariance = reported || covariance;
    if (attitude || reportedCovariance) point.push(attitude && (yaw ? multiply(turn, attitude) : attitude));
    if (reportedCovariance) point.push(reportedCovariance);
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
  return { ...report, raw, wholeRun, settings: {...settings}, original: source.length,
    retained: estimate.length / source.length, matchedFraction: report.matched / source.length,
    closure: closure(estimate, reference), drift: relativeDrift(report.samples) };
}

// RMSE across noise and loss seeds. One seed is one draw; this shows how much
// the headline number depends on it. Returns null without random effects.
export function sweep(reference, source, settings, resets = [], count = 32) {
  if (!settings.noise && !settings.loss) return null;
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
