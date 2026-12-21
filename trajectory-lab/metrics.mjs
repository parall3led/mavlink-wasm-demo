// Metrics that need little or no ground truth, and intervals for the RMSE.
// Positions in metres, times in seconds.

const DISTANCES = [0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000];

export function pathLength(points) {
  let length = 0;
  for (let i = 1; i < points.length; i++)
    length += Math.hypot(points[i][1] - points[i-1][1], points[i][2] - points[i-1][2], points[i][3] - points[i-1][3]);
  return length;
}

// Gap between the estimate's last and first positions. When a run starts and
// ends on the same physical mark, this measures accumulated drift without any
// reference. Expressed as a share of the reference path length.
export function closure(estimate, reference) {
  const [a, b] = [estimate[0], estimate.at(-1)];
  const gap = Math.hypot(b[1] - a[1], b[2] - a[2], b[3] - a[3]);
  const length = pathLength(reference);
  return { gap, length, share: length > 0 ? gap / length : NaN };
}

// Relative position error over windows of travelled reference distance, as a
// share of the distance, after the alignment in the samples. It ignores a
// constant offset, so it reflects drift rate rather than where the run began.
// Windows never cross a reset. Uses up to the three longest standard distances
// that fit twice into the run.
export function relativeDrift(samples, { starts = 2000 } = {}) {
  const travelled = [0];
  for (let i = 1; i < samples.length; i++) {
    const [p, q] = [samples[i-1].reference, samples[i].reference];
    travelled.push(travelled[i-1] + Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]));
  }
  const total = travelled.at(-1);
  const distances = DISTANCES.filter(d => d <= total / 2).slice(-3);
  const stride = Math.max(1, Math.floor(samples.length / starts));
  return distances.map(distance => {
    let sum = 0, count = 0, j = 0;
    for (let i = 0; i < samples.length; i += stride) {
      j = Math.max(j, i);
      while (j < samples.length && travelled[j] - travelled[i] < distance) j++;
      if (j === samples.length) break;
      if (samples[i].segment !== samples[j].segment) continue;
      const [a, b, r, s] = [samples[i].aligned, samples[j].aligned, samples[i].reference, samples[j].reference];
      // Normalize by the distance actually travelled, which sampling makes slightly longer.
      sum += Math.hypot(b[0] - a[0] - (s[0] - r[0]), b[1] - a[1] - (s[1] - r[1]), b[2] - a[2] - (s[2] - r[2])) /
        (travelled[j] - travelled[i]);
      count++;
    }
    return { distance, share: count ? sum / count : NaN, windows: count };
  }).filter(row => row.windows > 0);
}

function lcg(seed) {
  let s = seed >>> 0;
  return () => (s = (Math.imul(1664525, s) + 1013904223) >>> 0) / 4294967296;
}

export function quantile(sorted, q) {
  const position = (sorted.length - 1) * q, low = Math.floor(position);
  return sorted[low] + (sorted[Math.min(low + 1, sorted.length - 1)] - sorted[low]) * (position - low);
}

// Moving-block bootstrap interval for the RMSE. Consecutive errors are
// strongly correlated, so resampling single poses would give an interval far
// too narrow. Blocks of `block` seconds keep that correlation. The interval
// describes sampling variability within this run. It cannot reveal a
// systematic error, and steady drift makes it optimistic.
export function rmseInterval(samples, { block = 2, draws = 400, seed = 455, level = 0.95 } = {}) {
  const n = samples.length;
  if (n < 4) return null;
  const spacing = (samples.at(-1).time - samples[0].time) / (n - 1);
  const length = Math.max(1, Math.round(block / Math.max(spacing, 1e-9)));
  if (n < 2 * length) return null;
  const prefix = new Float64Array(n + 1);
  for (let i = 0; i < n; i++) prefix[i + 1] = prefix[i] + samples[i].error ** 2;
  const random = lcg(seed), blocks = Math.ceil(n / length), starts = n - length + 1;
  const values = new Float64Array(draws);
  for (let d = 0; d < draws; d++) {
    let sum = 0;
    for (let b = 0; b < blocks; b++) {
      const start = Math.floor(random() * starts);
      sum += prefix[start + length] - prefix[start];
    }
    values[d] = Math.sqrt(sum / (blocks * length));
  }
  values.sort();
  const tail = (1 - level) / 2;
  return { low: quantile(values, tail), high: quantile(values, 1 - tail), block: length * spacing, draws, level };
}
