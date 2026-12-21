#!/usr/bin/env node
// Score no-mocap bench runs (docs/no-mocap-protocol.md) straight from the
// files the replay writes, and print the session record.
//
//   node tools/bench.mjs [options] RUN...
//
// A run is an OpenVINS result stream (ov_msckf_replay's stdout, .ovvr), a
// TUM or OpenVINS 20-column file, or a CSV. Its name says what it was:
//   still_a.ovvr   loop20_b.ovvr   line10_c.ovvr   outage20_a.ovvr
// Repeats share a name up to a final _a/_b/_1/_2. Options:
//   --imu FILE          Kalibr IMU YAML for the outage law (default: the lab's example IMU)
//   --line-length M     true length of line runs without one in the name (default 10)
//   --truth SUFFIX      rehearsal only: compare with RUN minus its extension plus SUFFIX
//   --unit, --calibration, --config   text for the session record columns
//   --json              machine-readable output
import { existsSync, readFileSync } from "node:fs";
import { basename, dirname, extname, join } from "node:path";
import { pathToFileURL } from "node:url";
import { evaluate, readTum } from "../evaluation.mjs";
import { readResults, resultsTrack, streamKind } from "../openvins.mjs";
import { defaultImu, outageRadius, parseImu, readTrack } from "../trajectory-lab/model.mjs";

const distance = (a, b) => Math.hypot(a[1] - b[1], a[2] - b[2], a[3] - b[3]);

// What a run was, from its file name.
export function describe(file) {
  const stem = basename(file, extname(file));
  const group = stem.replace(/[_-](?:[a-z]|\d{1,2})$/i, "");
  const lower = group.toLowerCase();
  const kind = /outage|cover/.test(lower) ? "outage" : /still|stationary|static/.test(lower) ? "still"
    : /line/.test(lower) ? "line" : /loop/.test(lower) ? "loop" : null;
  const length = Number((lower.match(/(?:line|loop|outage|cover(?:ed)?)[_-]?(\d+(?:\.\d+)?)/) ?? [])[1]) || null;
  return { stem, group, kind, length };
}

export function loadRun(bytes, name = "run") {
  const kind = streamKind(bytes);
  if (kind === "OVSS") throw new Error(`${name} is a sensor stream (the replay's input), not results.`);
  if (kind === "OVVR") return resultsTrack(readResults(bytes));
  return { ...readTrack(new TextDecoder().decode(bytes)), message: "" };
}

// The first pose after initialization at which the camera is back at rest
// (speed under 5 cm/s for half a second, within 15 s): the shake that wakes
// the initializer is then not counted as travel or drift.
export function settledStart(points) {
  if (points.length < 3) return 0;
  const t0 = points[0][0];
  for (let i = 0; i < points.length && points[i][0] - t0 <= 15; i++) {
    let j = i, still = true;
    while (j + 1 < points.length && points[j + 1][0] - points[i][0] <= 0.5) {
      const dt = points[j + 1][0] - points[j][0];
      if (dt > 0 && distance(points[j + 1], points[j]) / dt > 0.05) { still = false; break; }
      j++;
    }
    if (still && points[j][0] - points[i][0] >= 0.45) return i;
  }
  return 0;
}

function path(points, from) {
  let sum = 0;
  for (let i = from + 1; i < points.length; i++) sum += distance(points[i], points[i - 1]);
  return sum;
}

export function scoreRun(track, { kind, length, imu = defaultImu } = {}) {
  const points = track.points;
  if (points.length < 3) throw new Error("fewer than 3 poses" + (track.message ? ` (${track.message})` : ""));
  const start = settledStart(points), end = points.at(-1);
  const gap = distance(points[start], end), travelled = path(points, start);
  const score = {
    poses: points.length, duration: end[0] - points[0][0], settled: points[start][0] - points[0][0],
    path: travelled, gap, share: travelled > 0 ? gap / travelled : NaN, resets: track.resets?.length ?? 0,
  };
  const s = track.summary;
  if (s) {
    const seconds = list => list.reduce((sum, [a, b]) => sum + b - a, 0);
    // IMU-only stretches after a 3 s start-up grace (features take a few seconds to
    // mature after initialization), merged across breaks under 0.2 s: features lost
    // at a cover still update once.
    const grace = points[0][0] + 3, later = [];
    for (const span of s.unaided.map(([a, b]) => [Math.max(a, grace), b]).filter(([a, b]) => b > a)) {
      if (later.length && span[0] - later.at(-1)[1] < 0.2) later.at(-1)[1] = span[1];
      else later.push([...span]);
    }
    Object.assign(score, { zupt: seconds(s.zupt), unaided: seconds(later), warnings: s.warnings.map(m => m.text),
      longestUnaided: later.reduce((best, span) => span[1] - span[0] > best[1] - best[0] ? span : best, [0, 0]) });
  }
  if (kind === "line" && length) score.scale = gap / length - 1;
  if (kind === "still") {
    score.drift = Math.max(...points.slice(start).map(p => distance(p, points[start])));
    score.perMinute = gap / Math.max(1e-9, end[0] - points[start][0]) * 60;
  }
  if (kind === "outage" && score.longestUnaided) {
    const [a, b] = score.longestUnaided;
    score.outage = b - a;
    score.law95 = outageRadius(imu, b - a);
  }
  return score;
}

const median = values => {
  const v = values.filter(Number.isFinite).sort((a, b) => a - b);
  if (!v.length) return NaN;
  return v.length % 2 ? v[(v.length - 1) / 2] : (v[v.length / 2 - 1] + v[v.length / 2]) / 2;
};

export function summarize(runs) {
  const groups = new Map();
  for (const run of runs) {
    if (!groups.has(run.group)) groups.set(run.group, []);
    groups.get(run.group).push(run);
  }
  return [...groups].map(([group, list]) => {
    const pick = key => list.map(r => r.score?.[key]).filter(Number.isFinite);
    const stat = key => {
      const v = pick(key);
      return v.length ? { median: median(v), min: Math.min(...v), max: Math.max(...v) } : null;
    };
    return { group, kind: list[0].kind, runs: list.length, failed: list.filter(r => r.error).length,
      gap: stat("gap"), share: stat("share"), scale: stat("scale"), drift: stat("drift"), outage: stat("outage"),
      law95: stat("law95"), rmse: stat("rmse") };
  });
}

const m = v => Number.isFinite(v) ? v.toFixed(3) : "";
const pct = v => Number.isFinite(v) ? (100 * v).toFixed(2) + "%" : "";
const spread = (s, f) => !s ? "" : f(s.min) === f(s.max) ? f(s.median) : `${f(s.median)} (${f(s.min)} to ${f(s.max)})`;

export function report(runs, summary, { unit = "", calibration = "", config = "", date = new Date().toISOString().slice(0, 10) } = {}) {
  const lines = ["| Date | Unit | Calibration | Config rev | Run | Gap (m) | % of path | Notes |",
    "| --- | --- | --- | --- | --- | ---: | ---: | --- |"];
  for (const run of runs) {
    const s = run.score;
    if (!s) { lines.push(`| ${date} | ${unit} | ${calibration} | ${config} | ${run.stem} | | | ${run.error} |`); continue; }
    const notes = [];
    if (run.kind === "line" && Number.isFinite(s.scale)) notes.push(`scale ${(100 * s.scale).toFixed(2)}%`);
    if (run.kind === "still") notes.push(`max drift ${s.drift.toFixed(3)} m, ${s.perMinute.toFixed(3)} m/min`);
    if (run.kind === "outage" && s.outage) notes.push(`IMU only ${s.outage.toFixed(1)} s, law 95% ${s.law95.toFixed(3)} m`);
    if (s.resets) notes.push(`${s.resets} reset${s.resets > 1 ? "s" : ""}`);
    if (s.zupt) notes.push(`zero-velocity ${s.zupt.toFixed(1)} s`);
    if (s.unaided >= 0.1 && run.kind !== "outage") notes.push(`IMU only ${s.unaided.toFixed(1)} s`);
    if (Number.isFinite(s.rmse)) notes.push(`truth RMSE ${s.rmse.toFixed(3)} m`);
    for (const w of s.warnings ?? []) notes.push(w);
    // A line does not return to its start: its gap is the measured length, and % of path means nothing.
    lines.push(`| ${date} | ${unit} | ${calibration} | ${config} | ${run.stem} | ${m(s.gap)} | ${run.kind === "line" ? "" : pct(s.share)} | ${notes.join("; ")} |`);
  }
  lines.push("", "| Group | Runs | Gap (m) | % of path | Scale | Max drift (m) | Truth RMSE (m) |",
    "| --- | ---: | ---: | ---: | ---: | ---: | ---: |");
  for (const g of summary)
    lines.push(`| ${g.group} | ${g.runs - g.failed}${g.failed ? ` of ${g.runs}` : ""} | ${spread(g.gap, m)} | ` +
      `${spread(g.kind === "line" ? null : g.share, pct)} | ${spread(g.scale, pct)} | ${spread(g.drift, m)} | ${spread(g.rmse, m)} |`);
  lines.push("", "Median of the repeats, with the range in brackets. Gaps start from the first settled pose after the initialization shake.");
  return lines.join("\n");
}

export function bench(files, options = {}) {
  const imu = options.imu ? parseImu(readFileSync(options.imu, "utf8"), basename(options.imu)) : defaultImu;
  const runs = files.map(file => {
    const run = { file, ...describe(file) };
    if (run.kind === "line" && !run.length) run.length = options.lineLength ?? 10;
    try {
      const track = loadRun(readFileSync(file), basename(file));
      run.message = track.message;
      run.score = scoreRun(track, { kind: run.kind, length: run.length, imu });
      const truthFile = options.truth && join(dirname(file), run.stem + options.truth);
      if (truthFile && existsSync(truthFile)) {
        const truth = readTum(readFileSync(truthFile, "utf8")).points;
        const result = evaluate(track.points, truth, { alignment: run.kind === "still" ? "origin" : "yaw", resets: track.resets });
        run.score.rmse = result.rmse;
      }
    } catch (error) {
      run.error = error.message;
    }
    return run;
  });
  return { runs, summary: summarize(runs) };
}

if (import.meta.url === pathToFileURL(process.argv[1] ?? "").href) {
  const args = process.argv.slice(2), files = [], options = {};
  for (let i = 0; i < args.length; i++) {
    const a = args[i], value = () => args[++i];
    if (a === "--imu") options.imu = value();
    else if (a === "--line-length") options.lineLength = Number(value());
    else if (a === "--truth") options.truth = value();
    else if (a === "--unit") options.unit = value();
    else if (a === "--calibration") options.calibration = value();
    else if (a === "--config") options.config = value();
    else if (a === "--json") options.json = true;
    else if (a === "--help" || a === "-h") { console.log(readFileSync(new URL(import.meta.url), "utf8").split("\n").slice(1, 17).map(l => l.replace(/^\/\/ ?/, "")).join("\n")); process.exit(0); }
    else if (a.startsWith("--")) { console.error("Unknown option " + a); process.exit(2); }
    else files.push(a);
  }
  if (!files.length) { console.error("Give one or more runs (see --help)."); process.exit(2); }
  const result = bench(files, options);
  console.log(options.json ? JSON.stringify(result, null, 2) : report(result.runs, result.summary, options));
  process.exit(result.runs.some(r => r.error) ? 1 : 0);
}
