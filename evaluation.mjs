// Positions in metres, timestamps in seconds. No scale fitting or time search.
//
// A pose is [t, x, y, z], optionally followed by an attitude [qx, qy, qz, qw]
// (TUM order, body to world), a position covariance [xx, xy, xz, yy, yz, zz]
// in square metres and a lower bound on RMS position error in metres, such as
// the posterior Cramér-Rao bound of a simulation. Any extra may be undefined.

const CHI2_3DOF_95 = 7.814727903251178;

function unit(q, label) {
  const n = Math.hypot(...q);
  if (!(n > 1e-9) || !q.every(Number.isFinite)) throw new Error(label + " has an invalid quaternion.");
  return q.map(v => v / n);
}

// TUM rows: time, XYZ and quaternion. OpenVINS ov_eval rows add the upper
// triangles of the orientation and position covariances (20 columns).
// A comment line `# reset` marks an estimator reset before the next pose.
export function readTum(text) {
  const points = [], resets = [];
  let pending = false;
  for (const [i, line] of text.split(/\r?\n/).entries()) {
    const at = line.indexOf("#");
    if (at >= 0 && line.slice(at + 1).trim().toLowerCase() === "reset") pending = true;
    const row = (at >= 0 ? line.slice(0, at) : line).trim();
    if (!row) continue;
    const values = row.split(/\s+/).map(Number);
    if (![8, 20].includes(values.length) || !values.every(Number.isFinite))
      throw new Error(`Invalid TUM row ${i + 1}. Expected time, XYZ and quaternion, ` +
        "optionally followed by 12 OpenVINS covariance values.");
    const point = [...values.slice(0, 4), unit(values.slice(4, 8), `TUM row ${i + 1}`)];
    if (values.length === 20) point.push(values.slice(14, 20));
    if (pending && points.length) resets.push(values[0]);
    pending = false;
    points.push(point);
  }
  return { points, resets };
}

export function parseTum(text) {
  return readTum(text).points;
}

const ODOMETRY = 331, LOCAL_POSITION_NED = 32;
const LENGTH = { [LOCAL_POSITION_NED]: 28, [ODOMETRY]: 233 };

// Decode LOCAL_POSITION_NED or ODOMETRY records from one system/component.
// MAVLink 2 senders drop trailing zero bytes, so short payloads are zero-filled.
// ODOMETRY is preferred when a recording has both. Poses whose ODOMETRY quality
// is -1 (failed) are excluded and counted. Reset counter changes become resets.
export function decodeTrack(bytes, parser) {
  parser._mv_reset();
  const found = { [LOCAL_POSITION_NED]: [], [ODOMETRY]: [] }, sources = {};
  for (const byte of bytes) {
    if (!parser._mv_feed(byte)) continue;
    const id = parser._mv_msgid();
    if (!(id in LENGTH)) continue;
    const source = parser._mv_sysid() + "/" + parser._mv_compid();
    if (sources[id] && sources[id] !== source) throw new Error("Multiple position sources in one recording.");
    sources[id] = source;
    const payload = new Uint8Array(LENGTH[id]);
    const length = Math.min(parser._mv_payload_len(), payload.length);
    payload.set(parser.HEAPU8.subarray(parser._mv_payload_ptr(), parser._mv_payload_ptr() + length));
    found[id].push(new DataView(payload.buffer));
  }
  const odometry = found[ODOMETRY].length > 0;
  const records = found[odometry ? ODOMETRY : LOCAL_POSITION_NED];
  const points = [], resets = [];
  let failed = 0, counter;
  for (const view of records) {
    const f = offset => view.getFloat32(offset, true);
    if (!odometry) {
      points.push([view.getUint32(0, true) / 1000, f(4), f(8), f(12)]);
      continue;
    }
    const time = (view.getUint32(0, true) + view.getUint32(4, true) * 4294967296) / 1e6;
    const reset = view.getUint8(230);
    if (counter !== undefined && reset !== counter) resets.push(time);
    counter = reset;
    if (view.getInt8(232) === -1) { failed++; continue; }
    const point = [time, f(8), f(12), f(16)];
    const q = [f(24), f(28), f(32), f(20)];
    const n = Math.hypot(...q);
    point.push(n > 1e-6 && Number.isFinite(n) ? q.map(v => v / n) : undefined);
    const covariance = [0, 1, 2, 6, 7, 11].map(k => f(60 + 4 * k));
    if (covariance.every(Number.isFinite)) point.push(covariance);
    points.push(point);
  }
  return {
    points, resets, failed,
    message: odometry ? "ODOMETRY" : "LOCAL_POSITION_NED",
    ignored: odometry ? found[LOCAL_POSITION_NED].length : 0,
  };
}

export function decodePositions(bytes, parser) {
  return decodeTrack(bytes, parser).points;
}

function check(points, label) {
  if (points.length < 2) throw new Error(label + " needs at least two positions.");
  points.forEach((p, i) => {
    if (p.length < 4 || ![0, 1, 2, 3].every(k => Number.isFinite(p[k])) || (i && p[0] <= points[i - 1][0]))
      throw new Error(label + " needs finite positions and strictly increasing timestamps.");
  });
}

function centroid(pairs, field) {
  return [0, 1, 2].map(axis => pairs.reduce((sum, pair) => sum + pair[field][axis], 0) / pairs.length);
}

// Quaternions are [x, y, z, w].
export function multiply([ax, ay, az, aw], [bx, by, bz, bw]) {
  return [aw * bx + ax * bw + ay * bz - az * by,
          aw * by - ax * bz + ay * bw + az * bx,
          aw * bz + ax * by - ay * bx + az * bw,
          aw * bw - ax * bx - ay * by - az * bz];
}
export function aboutZ(angle) {
  return [0, 0, Math.sin(angle / 2), Math.cos(angle / 2)];
}
function slerp(a, b, u) {
  let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  const sign = d < 0 ? -1 : 1;
  d *= sign;
  let wa = 1 - u, wb = u * sign;
  if (d < 0.9995) {
    const theta = Math.acos(d), s = Math.sin(theta);
    wa = Math.sin((1 - u) * theta) / s;
    wb = sign * Math.sin(u * theta) / s;
  }
  const q = a.map((v, k) => wa * v + wb * b[k]);
  const n = Math.hypot(...q);
  return q.map(v => v / n);
}
// Angle in degrees between two attitudes. atan2 keeps precision near zero.
function angleBetween(a, b) {
  const [x, y, z, w] = multiply([-a[0], -a[1], -a[2], a[3]], b);
  return 2 * Math.atan2(Math.hypot(x, y, z), Math.abs(w)) * 180 / Math.PI;
}

// Squared Mahalanobis distance of e under covariance [xx, xy, xz, yy, yz, zz]
// rotated about Z by yaw. Returns NaN when the matrix is not positive definite.
export function nees(e, covariance, yaw) {
  const [xx, xy, xz, yy, yz, zz] = covariance;
  const c = Math.cos(yaw), s = Math.sin(yaw);
  // R C Rᵀ for R about Z.
  const a = c * c * xx - 2 * c * s * xy + s * s * yy;
  const b = c * s * (xx - yy) + (c * c - s * s) * xy;
  const d = s * s * xx + 2 * c * s * xy + c * c * yy;
  const g = c * xz - s * yz, h = s * xz + c * yz;
  return mahalanobis(e, a, b, d, g, h, zz);
}

// The same for a general fit x -> scale R x + t: the covariance becomes
// scale² R C Rᵀ.
export function neesFramed(e, covariance, R, scale) {
  const [xx, xy, xz, yy, yz, zz] = covariance;
  const C = [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]];
  const RC = R.map(row => [0, 1, 2].map(j => row[0] * C[0][j] + row[1] * C[1][j] + row[2] * C[2][j]));
  const M = RC.map(row => [0, 1, 2].map(j => scale * scale * (row[0] * R[j][0] + row[1] * R[j][1] + row[2] * R[j][2])));
  return mahalanobis(e, M[0][0], M[0][1], M[1][1], M[0][2], M[1][2], M[2][2]);
}

// eᵀ M⁻¹ e for the symmetric M = [[a b g] [b d h] [g h zz]] by Cholesky.
function mahalanobis(e, a, b, d, g, h, zz) {
  if (!(a > 0)) return NaN;
  const l11 = Math.sqrt(a), l21 = b / l11, l31 = g / l11;
  const r22 = d - l21 * l21;
  if (!(r22 > 0)) return NaN;
  const l22 = Math.sqrt(r22), l32 = (h - l31 * l21) / l22;
  const r33 = zz - l31 * l31 - l32 * l32;
  if (!(r33 > 0)) return NaN;
  const l33 = Math.sqrt(r33);
  const y1 = e[0] / l11, y2 = (e[1] - l21 * y1) / l22, y3 = (e[2] - l31 * y1 - l32 * y2) / l33;
  return y1 * y1 + y2 * y2 + y3 * y3;
}

// Eigen-decomposition of a small symmetric matrix by cyclic Jacobi rotations.
// Returns eigenvalues and eigenvectors (columns of `vectors`), largest first.
export function symmetricEigen(input) {
  const n = input.length, A = input.map(row => [...row]);
  const V = A.map((_, i) => A.map((_, j) => +(i === j)));
  for (let sweep = 0; sweep < 100; sweep++) {
    let off = 0, size = 0;
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) (i === j ? (size += A[i][j] ** 2) : (off += A[i][j] ** 2));
    if (off <= 1e-30 * (size + off) || off === 0) break;
    for (let p = 0; p < n - 1; p++) for (let q = p + 1; q < n; q++) {
      if (A[p][q] === 0) continue;
      const theta = (A[q][q] - A[p][p]) / (2 * A[p][q]);
      const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.hypot(theta, 1));
      const c = 1 / Math.hypot(t, 1), s = t * c;
      for (let k = 0; k < n; k++) {
        const akp = A[k][p], akq = A[k][q];
        A[k][p] = c * akp - s * akq; A[k][q] = s * akp + c * akq;
      }
      for (let k = 0; k < n; k++) {
        const apk = A[p][k], aqk = A[q][k];
        A[p][k] = c * apk - s * aqk; A[q][k] = s * apk + c * aqk;
      }
      for (let k = 0; k < n; k++) {
        const vkp = V[k][p], vkq = V[k][q];
        V[k][p] = c * vkp - s * vkq; V[k][q] = s * vkp + c * vkq;
      }
    }
  }
  const order = A.map((row, i) => i).sort((i, j) => A[j][j] - A[i][i]);
  return { values: order.map(i => A[i][i]), vectors: V.map(row => order.map(i => row[i])) };
}

// Horn's closed form for absolute orientation (JOSA A 4(4), 1987): with
// S = Σ pᵢ qᵢᵀ over centred estimate p and reference q, the unit quaternion
// maximizing Σ qᵢ·R pᵢ is the top eigenvector of N(S). With scale, the
// least-squares scale for that rotation is Σ qᵢ·R pᵢ / Σ |pᵢ|². Both are
// proved in proofs/rigid_alignment.py. Unlike an SVD solution it can never
// return a reflection.
function fitRigid(pairs, withScale, segment) {
  const e = centroid(pairs, "point"), r = centroid(pairs, "reference");
  const S = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  let spread = 0;
  for (const { point, reference } of pairs) {
    const p = point.map((v, k) => v - e[k]), q = reference.map((v, k) => v - r[k]);
    for (let a = 0; a < 3; a++) for (let b = 0; b < 3; b++) S[a][b] += p[a] * q[b];
    spread += p[0] ** 2 + p[1] ** 2 + p[2] ** 2;
  }
  const [[Sxx, Sxy, Sxz], [Syx, Syy, Syz], [Szx, Szy, Szz]] = S;
  const N = [
    [Sxx + Syy + Szz, Syz - Szy, Szx - Sxz, Sxy - Syx],
    [Syz - Szy, Sxx - Syy - Szz, Sxy + Syx, Szx + Sxz],
    [Szx - Sxz, Sxy + Syx, -Sxx + Syy - Szz, Syz + Szy],
    [Sxy - Syx, Szx + Sxz, Syz + Szy, -Sxx - Syy + Szz],
  ];
  const { values, vectors } = symmetricEigen(N);
  const scaleOfN = Math.max(...values.map(Math.abs));
  if (pairs.length < 3 || !(scaleOfN > 0) || values[0] - values[1] <= 1e-9 * scaleOfN)
    throw new Error("Rotation is unobservable" + (segment ? ` in segment ${segment + 1}` : "") +
      ". The positions are coincident or collinear; use yaw or origin alignment.");
  let [w, x, y, z] = vectors.map(row => row[0]);
  const norm = Math.hypot(w, x, y, z);
  [w, x, y, z] = [w, x, y, z].map(v => v / norm);
  const R = [
    [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
  ];
  // Σ qᵢ·R pᵢ equals the top eigenvalue.
  const scale = withScale ? values[0] / spread : 1;
  if (!(scale > 0) || !Number.isFinite(scale)) throw new Error("Scale is unobservable for this run.");
  const Re = R.map(row => row[0] * e[0] + row[1] * e[1] + row[2] * e[2]);
  return { yaw: Math.atan2(R[1][0], R[0][0]), translation: r.map((v, k) => v - scale * Re[k]),
    rotation: R, quaternion: [x, y, z, w], scale };
}

function fit(pairs, alignment, segment) {
  if (alignment === "se3" || alignment === "sim3") return fitRigid(pairs, alignment === "sim3", segment);
  if (alignment === "origin") {
    return { yaw: 0, translation: pairs[0].reference.map((v, k) => v - pairs[0].point[k]) };
  }
  if (alignment !== "yaw") return { yaw: 0, translation: [0, 0, 0] };
  const e = centroid(pairs, "point"), r = centroid(pairs, "reference");
  let dot = 0, cross = 0;
  for (const { point: p, reference: q } of pairs) {
    const x = p[0] - e[0], y = p[1] - e[1], u = q[0] - r[0], v = q[1] - r[1];
    dot += x * u + y * v;
    cross += x * v - y * u;
  }
  if (pairs.length < 2 || Math.hypot(dot, cross) < 1e-10 * pairs.length)
    throw new Error("Yaw is unobservable" + (segment ? ` in segment ${segment + 1}` : "") +
      ". Use origin alignment for a stationary run.");
  const yaw = Math.atan2(cross, dot);
  const c = Math.cos(yaw), s = Math.sin(yaw);
  return { yaw, translation: [r[0] - (c * e[0] - s * e[1]), r[1] - (s * e[0] + c * e[1]), r[2] - e[2]] };
}

// Resets are estimate times at which a new segment begins. With alignment,
// each segment gets its own fit. A positive fitWindow fits each segment only
// on its first fitWindow seconds and scores the remaining, held-out poses,
// the way a filter's alignment is fixed after initialization. Otherwise the
// fit sees the whole run, including the errors it is scored on.
export function evaluate(estimate, truth, { offset = 0, maxGap = 0.1, alignment = "none", resets = [], fitWindow = 0 } = {}) {
  check(estimate, "Estimate");
  check(truth, "Reference");
  if (!Number.isFinite(offset) || !Number.isFinite(maxGap) || maxGap <= 0 ||
      !["none", "origin", "yaw", "se3", "sim3"].includes(alignment) || !resets.every(Number.isFinite) ||
      !(fitWindow >= 0) || !Number.isFinite(fitWindow))
    throw new Error("Invalid evaluation settings.");
  const holdOut = fitWindow > 0 && alignment !== "none";
  const breaks = [...resets].sort((a, b) => a - b);
  const pairs = [];
  let j = 0, segment = 0;
  for (const p of estimate) {
    const t = p[0] + offset;
    while (segment < breaks.length && breaks[segment] <= p[0]) segment++;
    if (t < truth[0][0] || t > truth.at(-1)[0]) continue;
    while (j + 1 < truth.length && truth[j + 1][0] < t) j++;
    const a = truth[j], b = truth[j + 1];
    const gap = b[0] - a[0];
    if (t !== a[0] && t !== b[0] && gap > maxGap + 1e-6) continue;
    const fraction = (t - a[0]) / gap;
    const exact = t === b[0] ? b : t === a[0] ? a : null;
    const reference = exact ? exact.slice(1, 4) : [1, 2, 3].map(k => a[k] + fraction * (b[k] - a[k]));
    const attitude = exact ? exact[4] : a[4] && b[4] ? slerp(a[4], b[4], fraction) : undefined;
    pairs.push({ time: t, point: p.slice(1, 4), reference, segment,
      attitude: p[4], referenceAttitude: attitude, covariance: p[5], bound: p[6] });
  }
  if (pairs.length < 2) throw new Error("Insufficient overlap. Check clock offset and reference gaps.");

  const groups = [];
  for (const pair of pairs) (groups[pair.segment] ??= []).push(pair);
  const segments = [];
  const samples = [];
  for (const [index, group] of groups.entries()) {
    if (!group) continue;
    const cutoff = holdOut ? group[0].time + fitWindow : Infinity;
    const training = holdOut ? group.filter(pair => pair.time <= cutoff) : group;
    const { yaw, translation, rotation, quaternion, scale = 1 } = fit(training, alignment, breaks.length ? index : 0);
    segments.push({ index, start: group[0].time, end: group.at(-1).time, matched: group.length, yaw, translation,
      fitted: training.length, ...(rotation && { rotation, scale }) });
    const c = Math.cos(yaw), s = Math.sin(yaw), turn = quaternion || aboutZ(yaw);
    for (const pair of group) {
      const [x, y, z] = pair.point;
      const aligned = rotation ? rotation.map((row, k) => scale * (row[0] * x + row[1] * y + row[2] * z) + translation[k])
        : [c * x - s * y + translation[0], s * x + c * y + translation[1], z + translation[2]];
      const delta = aligned.map((v, k) => v - pair.reference[k]);
      const error = Math.hypot(...delta);
      if (!Number.isFinite(error)) throw new Error("Position exceeds numeric range.");
      const sample = { time: pair.time, aligned, reference: pair.reference, error };
      if (breaks.length) sample.segment = index;
      if (pair.time <= cutoff && holdOut) sample.fitted = true;
      if (Number.isFinite(pair.bound) && pair.bound > 0) sample.crb = pair.bound;
      if (pair.attitude && pair.referenceAttitude)
        sample.rotation = angleBetween(multiply(turn, pair.attitude), pair.referenceAttitude);
      if (pair.covariance) {
        const value = rotation ? neesFramed(delta, pair.covariance, rotation, scale) : nees(delta, pair.covariance, yaw);
        if (Number.isFinite(value)) {
          sample.nees = value;
          sample.bound = value > 0 ? error * Math.sqrt(CHI2_3DOF_95 / value)
            : Math.sqrt(CHI2_3DOF_95 * Math.max(pair.covariance[0], pair.covariance[3], pair.covariance[5]));
        }
      }
      samples.push(sample);
    }
  }
  const scored = holdOut ? samples.filter(s => !s.fitted) : samples;
  if (!scored.length) throw new Error("No poses remain after the fit window. Shorten it.");
  const errors = scored.map(s => s.error).sort((a, b) => a - b);
  const n = errors.length;
  const rmse = Math.sqrt(errors.reduce((sum, v) => sum + v ** 2, 0) / n);
  if (!Number.isFinite(rmse)) throw new Error("Error exceeds numeric range.");
  const report = {
    version: 1, units: { time: "s", position: "m", yaw: "rad", rotation: "deg" },
    offset, maxGap, alignment, fitWindow: holdOut ? fitWindow : 0, yaw: segments[0].yaw,
    ...(segments[0].rotation && { rotationMatrix: segments[0].rotation, scale: segments[0].scale }),
    translation: segments[0].translation, matched: samples.length, scored: n, total: estimate.length,
    referenceCount: truth.length, coverage: samples.length / estimate.length,
    rmse, p95: errors[Math.ceil(0.95 * n) - 1], max: errors[n - 1], resets: breaks, segments, samples,
  };
  const rotations = scored.filter(s => s.rotation !== undefined).map(s => s.rotation);
  if (rotations.length) report.rotation = {
    matched: rotations.length,
    rmse: Math.sqrt(rotations.reduce((sum, v) => sum + v * v, 0) / rotations.length),
    max: Math.max(...rotations),
  };
  // Efficiency: the mean of squared error over the bound's mean square error
  // at the same time. Its expectation is 1 for an estimator that attains the
  // bound and more for any other. Only meaningful without a fit, which would
  // remove error the bound counts.
  const bounded = scored.filter(s => s.crb !== undefined);
  if (bounded.length && alignment === "none") report.bound = {
    matched: bounded.length,
    rms: Math.sqrt(bounded.reduce((sum, s) => sum + s.crb ** 2, 0) / bounded.length),
    efficiency: bounded.reduce((sum, s) => sum + (s.error / s.crb) ** 2, 0) / bounded.length,
  };
  const scores = scored.filter(s => s.nees !== undefined).map(s => s.nees);
  if (scores.length) report.consistency = {
    matched: scores.length, threshold: CHI2_3DOF_95,
    mean: scores.reduce((sum, v) => sum + v, 0) / scores.length,
    inside: scores.filter(v => v <= CHI2_3DOF_95).length / scores.length,
  };
  return report;
}
