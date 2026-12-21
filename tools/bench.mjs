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
//   --mark GROUP=M      loops with a stop on a second mark halfway round, M metres
//                       straight across from the start X: scale from the loop itself
//   --truth SUFFIX      rehearsal only: compare with RUN minus its extension plus SUFFIX
//   --unit, --calibration, --config   text for the session record columns
//   --imucam IN --write-imucam OUT    write IN (a Kalibr camchain-imucam file) to OUT
//                       with the converged online calibration from the loop runs,
//                       to replay the same recordings with it
//   --json              machine-readable output
import { existsSync, readFileSync, writeFileSync } from "node:fs";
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
// (speed under 5 cm/s for half a second, within 15 s and 30 cm of the first
// pose): the shake that wakes the initializer is then not counted as travel or
// drift, and the stop at the far end of a short run is never taken for it.
export function settledStart(points) {
  if (points.length < 3) return 0;
  const t0 = points[0][0];
  for (let i = 0; i < points.length && points[i][0] - t0 <= 15 && distance(points[i], points[0]) < 0.3; i++) {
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

// Rests: stretches of at least `seconds` with speed under 5 cm/s, the speed
// taken over 0.2 s so pose jitter does not count as motion.
export function rests(points, { seconds = 1 } = {}) {
  const out = [];
  let open = null;
  for (let i = 0; i < points.length; i++) {
    let a = i, b = i;
    while (a > 0 && points[i][0] - points[a - 1][0] <= 0.1) a--;
    while (b + 1 < points.length && points[b + 1][0] - points[i][0] <= 0.1) b++;
    const dt = points[b][0] - points[a][0];
    const still = dt > 0 && distance(points[b], points[a]) / dt < 0.05;
    if (still) { if (!open) open = [i, i]; else open[1] = i; }
    if ((!still || i === points.length - 1) && open) {
      if (points[open[1]][0] - points[open[0]][0] >= seconds) out.push(open);
      open = null;
    }
  }
  return out;
}

// Scale from a loop that stops on a mark `distance` metres straight across from
// the start: the longest rest in the middle half of the run is the mark, and the
// out and back legs both measure the mark distance.
export function markScale(points, start, distance_) {
  const t0 = points[start][0], t1 = points.at(-1)[0];
  const middle = rests(points).filter(([a, b]) => {
    const mid = (points[a][0] + points[b][0]) / 2;
    return a > start && b < points.length - 1 && mid > t0 + 0.25 * (t1 - t0) && mid < t0 + 0.75 * (t1 - t0);
  });
  if (!middle.length) return null;
  const [a, b] = middle.reduce((best, r) => points[r[1]][0] - points[r[0]][0] > points[best[1]][0] - points[best[0]][0] ? r : best);
  const mean = [1, 2, 3].map(k => points.slice(a, b + 1).reduce((sum, p) => sum + p[k], 0) / (b - a + 1));
  const mark = [0, ...mean];
  const out = distance(points[start], mark), back = distance(mark, points.at(-1));
  return { at: (points[a][0] + points[b][0]) / 2 - points[0][0], out, back, scale: (out + back) / (2 * distance_) - 1 };
}

// OpenVINS JPL quaternion q_ItoC (x, y, z, w) to the rotation R_ItoC, which is
// the rotation block of Kalibr's T_cam_imu.
export function jplRotation([x, y, z, w]) {
  const n = Math.hypot(x, y, z, w);
  [x, y, z, w] = [x / n, y / n, z / n, w / n];
  return [
    [w*w + x*x - y*y - z*z, 2 * (x*y + w*z), 2 * (x*z - w*y)],
    [2 * (x*y - w*z), w*w - x*x + y*y - z*z, 2 * (y*z + w*x)],
    [2 * (x*z + w*y), 2 * (y*z - w*x), w*w - x*x - y*y + z*z],
  ];
}
const rotationAngle = (a, b) => {
  const [x1, y1, z1, w1] = a, [x2, y2, z2, w2] = b;
  const d = w1*w2 + x1*x2 + y1*y2 + z1*z2;
  const v = [w1*x2 - w2*x1 - (y1*z2 - z1*y2), w1*y2 - w2*y1 - (z1*x2 - x1*z2), w1*z2 - w2*z1 - (x1*y2 - y1*x2)];
  return 2 * Math.atan2(Math.hypot(...v), Math.abs(d)) * 180 / Math.PI;
};

// How far OpenVINS's online camera-IMU calibration moved from the YAML over a
// run: `configured` is the calibration of the first state in the stream (before
// initialization, the YAML values), the last pose carries the converged one.
export function calibrationMove(poses, configured = poses?.[0]?.calibration) {
  const first = configured?.[0], last = poses?.at(-1)?.calibration?.[0];
  if (!first || !last) return null;
  return { rotation: rotationAngle(first.q, last.q), translation: Math.hypot(...last.p.map((v, k) => v - first.p[k])),
    time: last.td - first.td, initial: first, final: last };
}

// The converged calibration across loop runs as Kalibr camchain-imucam values:
// component medians of the sign-aligned quaternions, translations and time
// offsets, so one run that diverged does not drag the others.
export function suggestCalibration(runs) {
  const moves = runs.filter(r => (r.kind === "loop" || r.kind === "outage") && r.score?.calibration).map(r => r.score.calibration);
  if (!moves.length) return null;
  const ref = moves[0].final.q;
  const aligned = moves.map(m => m.final.q.reduce((s, v, k) => s + v * ref[k], 0) < 0 ? m.final.q.map(v => -v) : m.final.q);
  const q = [0, 1, 2, 3].map(k => median(aligned.map(a => a[k])));
  const R = jplRotation(q), p = [0, 1, 2].map(k => median(moves.map(m => m.final.p[k])));
  const stat = key => ({ median: median(moves.map(m => m[key])), min: Math.min(...moves.map(m => m[key])), max: Math.max(...moves.map(m => m[key])) });
  return { runs: moves.length, T_cam_imu: R.map((row, i) => [...row, p[i]]), timeshift: median(moves.map(m => m.final.td)),
    rotation: stat("rotation"), translation: stat("translation"), time: stat("time") };
}

// A Kalibr camchain-imucam text with camera 0's T_cam_imu rows and
// timeshift_cam_imu replaced by the suggestion; everything else unchanged.
export function applyCalibration(text, suggestion) {
  const lines = text.split("\n");
  const key = lines.findIndex(l => /^\s*T_cam_imu\s*:/.test(l.split("#")[0]));
  if (key < 0) throw new Error("no T_cam_imu in the camchain file");
  for (let row = 0, i = key + 1; row < 3; i++) {
    if (i >= lines.length) throw new Error("T_cam_imu has fewer than 3 rows");
    const m = lines[i].match(/^(\s*-\s*)\[.*\]/);
    if (!m) continue;
    lines[i] = `${m[1]}[${suggestion.T_cam_imu[row].map(v => v.toFixed(9)).join(", ")}]`;
    row++;
  }
  const shift = lines.findIndex(l => /^\s*timeshift_cam_imu\s*:/.test(l));
  if (shift < 0) throw new Error("no timeshift_cam_imu in the camchain file");
  lines[shift] = lines[shift].replace(/(timeshift_cam_imu\s*:\s*)[-+0-9.eE]+/, `$1${suggestion.timeshift.toFixed(9)}`);
  return lines.join("\n");
}

function path(points, from) {
  let sum = 0;
  for (let i = from + 1; i < points.length; i++) sum += distance(points[i], points[i - 1]);
  return sum;
}

export function scoreRun(track, { kind, length, imu = defaultImu, mark } = {}) {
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
    score.calibration = calibrationMove(s.poses, s.configured ?? undefined);
    Object.assign(score, { zupt: seconds(s.zupt), unaided: seconds(later), warnings: s.warnings.map(m => m.text),
      longestUnaided: later.reduce((best, span) => span[1] - span[0] > best[1] - best[0] ? span : best, [0, 0]) });
  }
  if (kind === "line" && length) score.scale = gap / length - 1;
  if (mark > 0 && (kind === "loop" || kind === "outage")) {
    score.mark = markScale(points, start, mark);
    if (score.mark) score.scale = score.mark.scale;
  }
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
    if (s.mark) notes.push(`mark at ${s.mark.at.toFixed(1)} s: out ${s.mark.out.toFixed(3)} m, back ${s.mark.back.toFixed(3)} m, scale ${(100 * s.scale).toFixed(2)}%`);
    else if (s.mark === null) notes.push("no stop on the mark found");
    if (run.kind === "still") notes.push(`max drift ${s.drift.toFixed(3)} m, ${s.perMinute.toFixed(3)} m/min`);
    if (run.kind === "outage" && s.outage) notes.push(`IMU only ${s.outage.toFixed(1)} s, law 95% ${s.law95.toFixed(3)} m`);
    if (s.resets) notes.push(`${s.resets} reset${s.resets > 1 ? "s" : ""}`);
    if (s.zupt) notes.push(`zero-velocity ${s.zupt.toFixed(1)} s`);
    if (s.unaided >= 0.1 && run.kind !== "outage") notes.push(`IMU only ${s.unaided.toFixed(1)} s`);
    if (s.calibration && run.kind !== "still")
      notes.push(`calibration moved ${s.calibration.rotation.toFixed(2)}°, ${(100 * s.calibration.translation).toFixed(1)} cm, ` +
        `${(1000 * s.calibration.time).toFixed(2)} ms`);
    if (Number.isFinite(s.rmse)) notes.push(`truth RMSE ${s.rmse.toFixed(3)} m`);
    for (const w of s.warnings ?? []) notes.push(w);
    // Only loops return to their start: a line's gap is its length and a still run's
    // "path" is pose jitter, so % of path means nothing for either.
    const share = run.kind === "loop" || run.kind === "outage" ? pct(s.share) : "";
    lines.push(`| ${date} | ${unit} | ${calibration} | ${config} | ${run.stem} | ${m(s.gap)} | ${share} | ${notes.join("; ")} |`);
  }
  lines.push("", "| Group | Runs | Gap (m) | % of path | Scale | Max drift (m) | Truth RMSE (m) |",
    "| --- | ---: | ---: | ---: | ---: | ---: | ---: |");
  for (const g of summary)
    lines.push(`| ${g.group} | ${g.runs - g.failed}${g.failed ? ` of ${g.runs}` : ""} | ${spread(g.gap, m)} | ` +
      `${spread(g.kind === "loop" || g.kind === "outage" ? g.share : null, pct)} | ${spread(g.scale, pct)} | ${spread(g.drift, m)} | ${spread(g.rmse, m)} |`);
  lines.push("", "Median of the repeats, with the range in brackets. Gaps start from the first settled pose after the initialization shake.");
  const cal = suggestCalibration(runs);
  if (cal) {
    const range = (st, f) => f(st.min) === f(st.max) ? f(st.median) : `${f(st.median)} (${f(st.min)} to ${f(st.max)})`;
    lines.push("", `Online calibration over ${cal.runs} loop run${cal.runs > 1 ? "s" : ""} (camera 0) moved from the YAML by ` +
      `${range(cal.rotation, v => v.toFixed(2) + "°")}, ${range(cal.translation, v => (100 * v).toFixed(1) + " cm")} and ` +
      `${range(cal.time, v => (1000 * v).toFixed(2) + " ms")}. Where repeats agree, the YAML is off by about that much; ` +
      "these are the converged values in Kalibr camchain-imucam form:", "", "```yaml", "  T_cam_imu:",
      ...cal.T_cam_imu.map(r => `    - [${r.map(v => v.toFixed(9)).join(", ")}]`), "    - [0.0, 0.0, 0.0, 1.0]",
      `  timeshift_cam_imu: ${cal.timeshift.toFixed(6)}`, "```");
  }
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
      run.score = scoreRun(track, { kind: run.kind, length: run.length, imu, mark: options.marks?.[run.group] });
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
    else if (a === "--mark") {
      const [group, metres] = value().split("=");
      if (!(Number(metres) > 0)) { console.error("--mark needs GROUP=METRES, such as loop50=17.16"); process.exit(2); }
      (options.marks ??= {})[group] = Number(metres);
    }
    else if (a === "--unit") options.unit = value();
    else if (a === "--calibration") options.calibration = value();
    else if (a === "--config") options.config = value();
    else if (a === "--json") options.json = true;
    else if (a === "--imucam") options.imucam = value();
    else if (a === "--write-imucam") options.writeImucam = value();
    else if (a === "--help" || a === "-h") {
      const lines = readFileSync(new URL(import.meta.url), "utf8").split("\n");
      console.log(lines.slice(1, lines.findIndex(l => l.startsWith("import"))).map(l => l.replace(/^\/\/ ?/, "")).join("\n"));
      process.exit(0);
    }
    else if (a.startsWith("--")) { console.error("Unknown option " + a); process.exit(2); }
    else files.push(a);
  }
  if (!files.length) { console.error("Give one or more runs (see --help)."); process.exit(2); }
  const result = bench(files, options);
  console.log(options.json ? JSON.stringify(result, null, 2) : report(result.runs, result.summary, options));
  if (options.writeImucam) {
    const suggestion = suggestCalibration(result.runs);
    if (!options.imucam || !suggestion) { console.error("--write-imucam needs --imucam and at least one loop run with calibration"); process.exit(2); }
    writeFileSync(options.writeImucam, applyCalibration(readFileSync(options.imucam, "utf8"), suggestion));
    console.error(`wrote ${options.writeImucam} from ${suggestion.runs} loop runs`);
  }
  process.exit(result.runs.some(r => r.error) ? 1 : 0);
}
