import { evaluate, parseTum } from "../evaluation.mjs";

export const neutral = { clock: 0, noise: 0, loss: 0, drift: 0, yaw: 0, alignment: "none", seed: 455 };
export const presets = {
  clock: { clock: 400 },
  noise: { noise: 12 },
  loss: { loss: 35 },
  drift: { drift: 6 },
  yaw: { yaw: 18 },
};

export function demo() {
  return Array.from({ length: 1201 }, (_, i) => {
    const t = i / 30;
    const u = t * Math.PI / 20;
    return [t, 9 * Math.cos(u) + 1.1 * Math.sin(3*u),
      3.3 * Math.sin(2*u) + 1.55 * Math.cos(u), 0.8 * Math.sin(3*u)];
  });
}

export function readRecording(text) {
  const lines = text.trim().split(/\r?\n/).map(line => line.split("#")[0].trim()).filter(Boolean);
  let points;
  if (lines[0]?.includes(",")) {
    const header = lines.shift().split(",").map(v => v.trim().toLowerCase());
    const indices = ["timestamp", "x", "y", "z"].map(key => header.indexOf(key));
    if (indices.includes(-1)) throw Error("CSV needs columns timestamp,x,y,z in seconds and metres.");
    points = lines.map((line, i) => {
      const fields = line.split(",");
      const row = indices.map(k => fields[k]?.trim() ? Number(fields[k]) : NaN);
      if (!row.every(Number.isFinite)) throw Error("Invalid CSV position at row " + (i+2));
      return row;
    });
  } else points = parseTum(text);
  if (points.length < 3 || points.length > 50000) throw Error("Use 3 to 50,000 TUM poses.");
  for (let i = 0; i < points.length; i++) {
    if (i && points[i][0] <= points[i-1][0]) throw Error("Timestamps must increase on every row.");
    if (points[i].some(v => Math.abs(v) > 1e11)) throw Error("Check units. Use seconds and metres.");
  }
  return points;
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
  const uniform = random(seed);
  const drop = random(seed ^ 0x5f3759df);
  const normal = () => Math.sqrt(-2 * Math.log(uniform())) * Math.cos(2 * Math.PI * uniform());
  const angle = yaw * Math.PI / 180;
  const [start, x0, y0] = source[0];
  const points = [];
  for (const [time, x, y, z] of source) {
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
    if (drop() >= loss / 100) points.push(point);
  }
  return points;
}

export function run(reference, source, settings) {
  const estimate = simulate(source, settings);
  const report = evaluate(estimate, reference, { alignment: settings.alignment, maxGap: 0.1 });
  const raw = settings.alignment === "none" ? report.rmse :
    evaluate(estimate, reference, {maxGap: 0.1}).rmse;
  return { ...report, raw, settings: {...settings}, original: source.length,
    retained: estimate.length / source.length, matchedFraction: report.matched / source.length };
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
