// Positions in metres, timestamps in seconds. No scale fitting or time search.
export function parseTum(text) {
  const points = [];
  for (const [i, line] of text.split(/\r?\n/).entries()) {
    const row = line.split("#")[0].trim();
    if (!row) continue;
    const values = row.split(/\s+/).map(Number);
    if (values.length !== 8 || !values.every(Number.isFinite))
      throw new Error(`Invalid TUM row ${i + 1}. Expected time, XYZ and quaternion.`);
    points.push(values.slice(0, 4));
  }
  return points;
}

export function decodePositions(bytes, parser) {
  const points = [];
  parser._mv_reset();
  let source;
  for (const byte of bytes) {
    if (!parser._mv_feed(byte) || parser._mv_msgid() !== 32) continue;
    const id = parser._mv_sysid() + "/" + parser._mv_compid();
    if (source && source !== id) throw new Error("Multiple position sources in one recording.");
    source = id;
    const length = parser._mv_payload_len();
    if (length !== 28) throw new Error("Expected full 28-byte LOCAL_POSITION_NED records.");
    const view = new DataView(parser.HEAPU8.buffer, parser._mv_payload_ptr(), length);
    points.push([view.getUint32(0, true) / 1000, ...[4, 8, 12].map(i => view.getFloat32(i, true))]);
  }
  return points;
}

function check(points, label) {
  if (points.length < 2) throw new Error(label + " needs at least two positions.");
  points.forEach((p, i) => {
    if (p.length !== 4 || !p.every(Number.isFinite) || (i && p[0] <= points[i - 1][0]))
      throw new Error(label + " needs finite positions and strictly increasing timestamps.");
  });
}

function centroid(pairs, index) {
  return [0, 1, 2].map(axis => pairs.reduce((sum, pair) => sum + pair[index][axis], 0) / pairs.length);
}

export function evaluate(estimate, truth, { offset = 0, maxGap = 0.1, alignment = "none" } = {}) {
  check(estimate, "Estimate");
  check(truth, "Reference");
  if (!Number.isFinite(offset) || !Number.isFinite(maxGap) || maxGap <= 0 ||
      !["none", "origin", "yaw"].includes(alignment)) throw new Error("Invalid evaluation settings.");
  const pairs = [];
  let j = 0;
  for (const [time, ...xyz] of estimate) {
    const t = time + offset;
    if (t < truth[0][0] || t > truth.at(-1)[0]) continue;
    while (j + 1 < truth.length && truth[j + 1][0] < t) j++;
    const a = truth[j], b = truth[j + 1];
    const gap = b[0] - a[0];
    if (t !== a[0] && t !== b[0] && gap > maxGap + 1e-6) continue;
    const fraction = (t - a[0]) / gap;
    const reference = t === b[0] ? b.slice(1) :
      [1, 2, 3].map(k => a[k] + fraction * (b[k] - a[k]));
    pairs.push([t, xyz, reference]);
  }
  if (pairs.length < 2) throw new Error("Insufficient overlap. Check clock offset and reference gaps.");

  let yaw = 0, translation = [0, 0, 0];
  const rotate = ([x, y, z]) => [
    x * Math.cos(yaw) - y * Math.sin(yaw),
    x * Math.sin(yaw) + y * Math.cos(yaw), z,
  ];
  if (alignment === "origin") {
    translation = pairs[0][2].map((v, k) => v - pairs[0][1][k]);
  } else if (alignment === "yaw") {
    const e = centroid(pairs, 1), r = centroid(pairs, 2);
    let dot = 0, cross = 0;
    for (const [, p, q] of pairs) {
      const x = p[0] - e[0], y = p[1] - e[1], u = q[0] - r[0], v = q[1] - r[1];
      dot += x * u + y * v;
      cross += x * v - y * u;
    }
    if (Math.hypot(dot, cross) < 1e-10 * pairs.length)
      throw new Error("Yaw is unobservable. Use origin alignment for a stationary run.");
    yaw = Math.atan2(cross, dot);
    translation = rotate(e).map((v, k) => r[k] - v);
  }
  const samples = pairs.map(([time, point, reference]) => {
    const aligned = rotate(point).map((v, k) => v + translation[k]);
    const error = Math.hypot(...aligned.map((v, k) => v - reference[k]));
    if (!Number.isFinite(error)) throw new Error("Position exceeds numeric range.");
    return { time, aligned, reference, error };
  });
  const errors = samples.map(s => s.error).sort((a, b) => a - b);
  const n = errors.length;
  const rmse = Math.sqrt(errors.reduce((sum, v) => sum + v ** 2, 0) / n);
  if (!Number.isFinite(rmse)) throw new Error("Error exceeds numeric range.");
  return {
    version: 1, units: { time: "s", position: "m", yaw: "rad" },
    offset, maxGap, alignment, yaw, translation, matched: n, total: estimate.length,
    referenceCount: truth.length, coverage: n / estimate.length,
    rmse, p95: errors[Math.ceil(0.95 * n) - 1], max: errors[n - 1], samples,
  };
}
