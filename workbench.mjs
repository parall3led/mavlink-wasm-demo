import { parseTum, decodePositions, evaluate } from "./evaluation.mjs";

const form = document.querySelector("#evaluation");
const result = document.querySelector("#metrics");
const chart = document.querySelector("#comparison");
const download = document.querySelector("#download-report");
let revision = 0;
let report;

function clear() {
  revision++;
  report = null;
  chart.hidden = download.hidden = true;
  result.textContent = "";
}

async function read(file) {
  if (file.size > 32 * 1024 * 1024) throw new Error("Each file must be at most 32 MiB.");
  const buffer = await file.arrayBuffer();
  const hash = await crypto.subtle.digest("SHA-256", buffer);
  const sha256 = Array.from(new Uint8Array(hash), b => b.toString(16).padStart(2, "0")).join("");
  const points = /\.bin$/i.test(file.name)
    ? decodePositions(new Uint8Array(buffer), await window.createMavlinkModule())
    : parseTum(new TextDecoder().decode(buffer));
  return { points, file: { name: file.name, sha256 } };
}

function draw(samples) {
  const ctx = chart.getContext("2d");
  const { width, height } = chart;
  ctx.clearRect(0, 0, width, height);
  let lo = Infinity, hi = -Infinity, left = Infinity, right = -Infinity;
  for (const { aligned, reference } of samples) {
    for (const [x,y] of [aligned, reference]) {
      lo = Math.min(lo, x); hi = Math.max(hi, x);
      left = Math.min(left, y); right = Math.max(right, y);
    }
  }
  const scale = Math.min((width - 50) / Math.max(0.01, right - left),
                         (height - 50) / Math.max(0.01, hi - lo));
  for (const [key, color] of [["reference", "#58a6ff"], ["aligned", "#7ee787"]]) {
    ctx.strokeStyle = ctx.fillStyle = color;
    ctx.lineWidth = key === "reference" ? 7 : 3;
    ctx.beginPath();
    const stride = Math.max(1, Math.ceil(samples.length / 5000));
    let previous = null;
    for (let i = 0; i < samples.length; i++) {
      if (i % stride && i !== samples.length - 1) continue;
      const [x, y] = samples[i][key];
      const u = width / 2 + (y - (left + right) / 2) * scale;
      const v = height / 2 - (x - (lo + hi) / 2) * scale;
      if (previous === null || samples[i].time - previous > report.maxGap * stride)
        ctx.moveTo(u, v);
      else ctx.lineTo(u, v);
      previous = samples[i].time;
      ctx.fillRect(u - 2, v - 2, 4, 4);
    }
    ctx.stroke();
  }
}

form.addEventListener("input", clear);
form.addEventListener("submit", async event => {
  event.preventDefault();
  clear();
  const id = revision;
  const fields = new FormData(form);
  result.textContent = "Comparing recordings…";
  try {
    const [est, ref] = await Promise.all([read(fields.get("estimate")), read(fields.get("truth"))]);
    if (id !== revision) return;
    report = evaluate(est.points, ref.points, {
      offset: Number(fields.get("offset")), maxGap: Number(fields.get("gap")),
      alignment: fields.get("alignment"),
    });
    report.inputs = { estimate: est.file, reference: ref.file };
    const { rmse, p95, max, matched, total, coverage } = report;
    result.textContent = `3D RMSE ${rmse.toFixed(4)} m  ·  P95 ${p95.toFixed(4)} m  ·  Max ${max.toFixed(4)} m  ·  ${matched}/${total} matched (${(coverage*100).toFixed(1)}%)`;
    draw(report.samples);
    chart.hidden = download.hidden = false;
  } catch (error) {
    if (id === revision) result.textContent = error.message;
  }
});

download.addEventListener("click", () => {
  const link = document.createElement("a");
  link.href = URL.createObjectURL(new Blob([JSON.stringify(report)], {type:"application/json"}));
  link.download = "trajectory-evaluation.json";
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 1000);
});
