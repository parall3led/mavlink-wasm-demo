// main.js — glues the WASM parser to the UI.
//
// Everything that matters about MAVLink here happens inside WASM: byte in,
// bool out, payload buffer exposed via pointer. JS does rendering and
// synthetic pacing only.

const MSG_IDS = {
  0:   "HEARTBEAT",
  4:   "PING",
  32:  "LOCAL_POSITION_NED",
  253: "STATUSTEXT",
};

const $ = (id) => document.getElementById(id);
const el = {
  play:       $("play"),
  reset:      $("reset"),
  speed:      $("speed"),
  trajectory: $("trajectory"),
  nFrames:    $("n-frames"),
  nBytes:     $("n-bytes"),
  nOk:        $("n-ok"),
  bytes:      $("bytes"),
  msgs:       $("msgs"),
  xy:         $("xy"),
  alt:        $("alt"),
  rates:      $("rates"),
};

const ctxXY  = el.xy.getContext("2d");
const ctxAlt = el.alt.getContext("2d");

// Retina-sharp canvases — resize the backing store once on load / on window
// resize, not every frame. drawXY/drawAlt only need to reset the transform
// in case the context was reset by a width change.
const canvasSize = new WeakMap();  // canvas -> { w, h }
function fitCanvas(canvas, ctx) {
  const dpr = Math.max(1, window.devicePixelRatio || 1);
  const cssW = canvas.clientWidth  || parseInt(canvas.getAttribute("width"), 10);
  const cssH = canvas.clientHeight || parseInt(canvas.getAttribute("height"), 10);
  canvas.width  = Math.round(cssW * dpr);
  canvas.height = Math.round(cssH * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  canvasSize.set(canvas, { w: cssW, h: cssH });
}
function sizeOf(canvas) {
  return canvasSize.get(canvas) || { w: canvas.clientWidth || 0, h: canvas.clientHeight || 0 };
}

const state = {
  Module: null,
  stream: null,          // Uint8Array
  pos:    0,             // current byte index
  running: false,
  path:   [],            // {x, y, z, t_ms, perfT}
  startedAt: 0,
  arrivalsByMsgId: {},   // id -> circular array of performance.now() arrivals
  frameAnim: 0,          // pulse phase in [0, 2π)
};

// --- WASM / stream loading ---------------------------------------------------

async function init() {
  state.Module = await createMavlinkModule();
  await loadStream(el.trajectory.value);
  el.play.disabled = false;
  el.play.textContent = "▶  Play";
}

async function loadStream(name) {
  const r = await fetch(name);
  if (!r.ok) throw new Error(`fetch ${name}: ${r.status}`);
  state.stream = new Uint8Array(await r.arrayBuffer());
  reset();
  state.running = false;
  el.play.textContent = "▶  Play";
  // Pre-roll ~15% so first paint shows a trail already underway.
  const prerollBytes = Math.min(state.stream.length, Math.floor(state.stream.length * 0.15));
  for (let i = 0; i < prerollBytes; i++) {
    const b = state.stream[i];
    if (state.Module.ccall("mv_feed", "number", ["number"], [b])) handleLanded();
  }
  state.pos = prerollBytes;
  el.nBytes.textContent = prerollBytes;
  renderByteTicker(prerollBytes);
}

function reset() {
  state.Module.ccall("mv_reset", "void", [], []);
  state.pos = 0;
  state.path = [];
  state.arrivalsByMsgId = {};
  el.nFrames.textContent = 0;
  el.nBytes.textContent  = 0;
  el.nOk.textContent     = 0;
  el.bytes.textContent   = "";
  el.msgs.innerHTML      = "";
  updateRates();
  state.startedAt = performance.now();
}

// --- Byte feed loop ----------------------------------------------------------

// Wall-clock paced consumption: streams were recorded at known rates; we
// consume enough bytes to catch up to `speed × elapsed` since the last tick,
// with a hardCap so a 10× pass or a backgrounded tab can't freeze on resume.
const HARD_CAP_BYTES = 4096;
let lastFeedAt = 0;

function feedChunk() {
  if (!state.running) return;
  const now = performance.now();
  const dt = Math.min(now - (lastFeedAt || now), 100);  // clamp if we were hidden
  lastFeedAt = now;
  const speed = parseInt(el.speed.value, 10);

  // Reference stream rate ≈ 50 Hz position + 1 Hz heartbeat + 2 Hz ping ≈
  // 50 × 36 B + 1 × 17 B + 2 × 23 B ≈ 1.86 KB/s. Use 2000 B/s as the 1× budget.
  const targetBytesPerSec = 2000 * speed;
  const want = Math.min(HARD_CAP_BYTES, Math.ceil(targetBytesPerSec * dt / 1000));

  let consumed = 0;
  while (state.pos < state.stream.length && consumed < want) {
    const b = state.stream[state.pos++];
    consumed++;
    const landed = state.Module.ccall("mv_feed", "number", ["number"], [b]);
    if (landed) handleLanded();
  }
  el.nBytes.textContent = state.pos;
  if (consumed > 0) renderByteTicker(consumed);
  if (state.pos >= state.stream.length) {
    state.running = false;
    el.play.textContent = "▶  Play";
    el.play.setAttribute("aria-pressed", "false");
    return;
  }
  requestAnimationFrame(feedChunk);
}

function handleLanded() {
  const Module = state.Module;
  const msgid  = Module.ccall("mv_msgid",      "number", [], []);
  const seq    = Module.ccall("mv_seq",        "number", [], []);
  const sysid  = Module.ccall("mv_sysid",      "number", [], []);
  const compid = Module.ccall("mv_compid",     "number", [], []);
  const plen   = Module.ccall("mv_payload_len","number", [], []);
  const pptr   = Module.ccall("mv_payload_ptr","number", [], []);

  const nOk = (parseInt(el.nOk.textContent, 10) || 0) + 1;
  el.nOk.textContent = nOk;
  el.nFrames.textContent = nOk;

  const now = performance.now();
  (state.arrivalsByMsgId[msgid] ||= []).push(now);

  const name = MSG_IDS[msgid] || `MSGID_${msgid}`;
  const line = document.createElement("li");
  if (msgid === 0)  line.classList.add("hb");
  if (msgid === 4)  line.classList.add("ping");
  if (msgid === 32) line.classList.add("pos");
  line.innerHTML = `<span class="t">[${seq.toString().padStart(3,"0")}]</span>` +
                   `<span class="mid">${name}</span>` +
                   `sys=${sysid}  comp=${compid}  len=${plen}`;
  el.msgs.appendChild(line);
  if (el.msgs.children.length > 100) el.msgs.firstChild.remove();
  el.msgs.scrollTop = el.msgs.scrollHeight;

  if (msgid === 32 && plen >= 28) {
    const dv = new DataView(Module.HEAPU8.buffer, pptr, plen);
    const t_ms = dv.getUint32(0, true);
    const x    = dv.getFloat32(4,  true);
    const y    = dv.getFloat32(8,  true);
    const z    = dv.getFloat32(12, true);
    state.path.push({ x, y, z, t_ms, perfT: now });
  }
}

// --- Live message-rate panel -------------------------------------------------

function updateRates() {
  const now = performance.now();
  const windowMs = 1000;  // rolling 1 s window
  for (const span of el.rates.querySelectorAll(".rate-hz")) {
    const id = parseInt(span.dataset.id, 10);
    const arr = state.arrivalsByMsgId[id];
    if (!arr || arr.length === 0) {
      span.textContent = "— Hz";
      span.classList.remove("live");
      continue;
    }
    // Drop old arrivals (cheap; arrays are tiny)
    while (arr.length && arr[0] < now - windowMs) arr.shift();
    const hz = arr.length;  // arrivals in last 1 s
    span.textContent = `${hz.toFixed(1)} Hz`;
    span.classList.toggle("live", hz > 0);
  }
}

// Rate panel refresh runs inside animate() at ~5 Hz — see RATE_REFRESH_MS.
const RATE_REFRESH_MS = 200;
let lastRateRefresh = 0;

// --- Byte ticker -------------------------------------------------------------

function renderByteTicker(nJustConsumed) {
  const end = state.pos;
  const start = Math.max(0, end - 96);
  let out = "";
  for (let i = start; i < end; i++) {
    const h = state.stream[i].toString(16).padStart(2, "0").toUpperCase();
    out += (i === start || (i % 16 === 0) ? "\n" : " ") + h;
  }
  el.bytes.textContent = out.trimStart();
  el.bytes.scrollTop = el.bytes.scrollHeight;
}

// --- Drawing -----------------------------------------------------------------

const TRAIL_FRESH_N = 80;  // last N points drawn at full brightness

function drawXY() {
  const { w, h } = sizeOf(el.xy);

  // Background with subtle radial vignette — HUD feel
  const bgGrad = ctxXY.createRadialGradient(w / 2, h / 2, Math.min(w, h) * 0.1, w / 2, h / 2, Math.hypot(w, h) * 0.6);
  bgGrad.addColorStop(0, "#0d1118");
  bgGrad.addColorStop(1, "#070a0e");
  ctxXY.fillStyle = bgGrad;
  ctxXY.fillRect(0, 0, w, h);

  // Concentric range rings centered on the trail centroid (if any), else canvas center
  const cxCanvas = w / 2, cyCanvas = h / 2;
  ctxXY.strokeStyle = "#1a2029";
  ctxXY.lineWidth = 1;
  for (let i = 1; i <= 5; i++) {
    const r = (i / 5) * Math.min(w, h) * 0.46;
    ctxXY.beginPath(); ctxXY.arc(cxCanvas, cyCanvas, r, 0, Math.PI * 2); ctxXY.stroke();
  }
  ctxXY.beginPath(); ctxXY.moveTo(0, cyCanvas); ctxXY.lineTo(w, cyCanvas); ctxXY.stroke();
  ctxXY.beginPath(); ctxXY.moveTo(cxCanvas, 0); ctxXY.lineTo(cxCanvas, h); ctxXY.stroke();

  if (state.path.length === 0) {
    drawHUDLabels(w, h, null);
    return;
  }

  // Autoscale to the trail extent with margin
  const pad = 24;
  let minx = Infinity, maxx = -Infinity, miny = Infinity, maxy = -Infinity;
  for (const p of state.path) {
    if (p.x < minx) minx = p.x; if (p.x > maxx) maxx = p.x;
    if (p.y < miny) miny = p.y; if (p.y > maxy) maxy = p.y;
  }
  const dx = Math.max(1, maxx - minx), dy = Math.max(1, maxy - miny);
  const sx = (w - pad * 2) / dx, sy = (h - pad * 2) / dy;
  const s = Math.min(sx, sy);
  const offX = (w - s * dx) / 2 - s * minx;
  const offY = (h - s * dy) / 2 - s * miny;
  // NED convention: x north → up in display. We map x to vertical and y to
  // horizontal, with +x up (so the plot reads like a compass top-down).
  const proj = (p) => ({ px: p.y * s + offX, py: h - (p.x * s + offY) });

  // Trail — brighter close to head, dimmer behind. Two passes: a blurred
  // "glow" layer underneath, then the crisp line.
  const n = state.path.length;
  ctxXY.lineCap = "round"; ctxXY.lineJoin = "round";

  // Glow layer (wide, low alpha)
  ctxXY.shadowBlur = 10; ctxXY.shadowColor = "rgba(126, 231, 135, 0.45)";
  ctxXY.strokeStyle = "rgba(126, 231, 135, 0.35)";
  ctxXY.lineWidth = 6;
  ctxXY.beginPath();
  for (let i = 0; i < n; i++) {
    const { px, py } = proj(state.path[i]);
    if (i === 0) ctxXY.moveTo(px, py); else ctxXY.lineTo(px, py);
  }
  ctxXY.stroke();
  ctxXY.shadowBlur = 0;

  // Crisp layer with alpha gradient (older points faded) — batched into a
  // fixed number of alpha buckets so the stroke count stays O(buckets), not
  // O(path length), regardless of how long the trail gets.
  ctxXY.lineWidth = 2;
  const BUCKETS = 6;
  const BUCKET_ALPHAS = ["0.25", "0.40", "0.55", "0.70", "0.85", "1.00"];
  const paths = Array.from({ length: BUCKETS }, () => new Path2D());
  for (let i = 1; i < n; i++) {
    const ageIdx = n - i;
    // ageIdx == 1 is the newest; map [1..TRAIL_FRESH_N] → fullest bucket,
    // beyond that fall off to bucket 0.
    let bucket;
    if (ageIdx <= TRAIL_FRESH_N) {
      bucket = BUCKETS - 1;
    } else {
      const tailFrac = (ageIdx - TRAIL_FRESH_N) / Math.max(1, n - TRAIL_FRESH_N);
      bucket = Math.max(0, BUCKETS - 2 - Math.floor(tailFrac * (BUCKETS - 1)));
    }
    const p1 = proj(state.path[i - 1]), p2 = proj(state.path[i]);
    paths[bucket].moveTo(p1.px, p1.py);
    paths[bucket].lineTo(p2.px, p2.py);
  }
  for (let b = 0; b < BUCKETS; b++) {
    ctxXY.strokeStyle = `rgba(126, 231, 135, ${BUCKET_ALPHAS[b]})`;
    ctxXY.stroke(paths[b]);
  }

  // Head marker — pulsing concentric circle
  const last = state.path[n - 1];
  const { px: hx, py: hy } = proj(last);
  const pulse = 0.5 + 0.5 * Math.sin(state.frameAnim);  // 0..1
  ctxXY.shadowBlur = 14; ctxXY.shadowColor = "rgba(230, 235, 242, 0.65)";
  ctxXY.fillStyle = `rgba(230, 235, 242, ${0.5 + 0.5 * pulse})`;
  ctxXY.beginPath(); ctxXY.arc(hx, hy, 3.5 + pulse * 2.0, 0, Math.PI * 2); ctxXY.fill();
  ctxXY.shadowBlur = 0;

  // Heading indicator: arrow pointing in the direction of travel (last short segment)
  if (n >= 4) {
    const prev = state.path[n - 4];
    const pp = proj(prev);
    const dx2 = hx - pp.px, dy2 = hy - pp.py;
    const mag = Math.hypot(dx2, dy2) || 1;
    const ux = dx2 / mag, uy = dy2 / mag;
    ctxXY.strokeStyle = "rgba(230, 235, 242, 0.9)";
    ctxXY.lineWidth = 2;
    ctxXY.beginPath();
    ctxXY.moveTo(hx, hy);
    ctxXY.lineTo(hx + ux * 14, hy + uy * 14);
    ctxXY.stroke();
  }

  drawHUDLabels(w, h, last);
}

function drawHUDLabels(w, h, last) {
  ctxXY.font = "11px ui-monospace, Menlo, monospace";
  ctxXY.fillStyle = "#566072";
  ctxXY.fillText("N", w / 2 - 3, 12);
  ctxXY.fillText("S", w / 2 - 3, h - 4);
  ctxXY.fillText("W", 4, h / 2 + 4);
  ctxXY.fillText("E", w - 10, h / 2 + 4);
  if (last) {
    ctxXY.fillStyle = "#8a94a4";
    ctxXY.fillText(`x: ${last.x.toFixed(2)} m`, 8, h - 22);
    ctxXY.fillText(`y: ${last.y.toFixed(2)} m`, 8, h - 8);
  }
}

function drawAlt() {
  const { w, h } = sizeOf(el.alt);
  ctxAlt.fillStyle = "#0d1118";
  ctxAlt.fillRect(0, 0, w, h);
  ctxAlt.strokeStyle = "#1a2029";
  ctxAlt.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const gy = (i / 4) * h;
    ctxAlt.beginPath(); ctxAlt.moveTo(0, gy); ctxAlt.lineTo(w, gy); ctxAlt.stroke();
  }
  if (state.path.length < 2) return;
  // Alt = -z (NED down-positive → up for display)
  let minA = Infinity, maxA = -Infinity;
  for (const p of state.path) { const a = -p.z; if (a < minA) minA = a; if (a > maxA) maxA = a; }
  if (maxA - minA < 0.2) { const c = (minA + maxA) / 2; minA = c - 0.5; maxA = c + 0.5; }
  const pad = 10;
  const sx = (w - pad * 2) / (state.path.length - 1);
  const sy = (h - pad * 2) / (maxA - minA);

  // Fill under curve
  ctxAlt.beginPath();
  state.path.forEach((p, i) => {
    const px = pad + i * sx;
    const py = h - pad - (-p.z - minA) * sy;
    if (i === 0) ctxAlt.moveTo(px, py); else ctxAlt.lineTo(px, py);
  });
  ctxAlt.lineTo(pad + (state.path.length - 1) * sx, h - pad);
  ctxAlt.lineTo(pad, h - pad);
  ctxAlt.closePath();
  const fillGrad = ctxAlt.createLinearGradient(0, 0, 0, h);
  fillGrad.addColorStop(0, "rgba(88, 166, 255, 0.35)");
  fillGrad.addColorStop(1, "rgba(88, 166, 255, 0.0)");
  ctxAlt.fillStyle = fillGrad;
  ctxAlt.fill();

  // Line
  ctxAlt.strokeStyle = "#58a6ff";
  ctxAlt.lineWidth = 2;
  ctxAlt.shadowBlur = 8; ctxAlt.shadowColor = "rgba(88, 166, 255, 0.5)";
  ctxAlt.beginPath();
  state.path.forEach((p, i) => {
    const px = pad + i * sx;
    const py = h - pad - (-p.z - minA) * sy;
    if (i === 0) ctxAlt.moveTo(px, py); else ctxAlt.lineTo(px, py);
  });
  ctxAlt.stroke();
  ctxAlt.shadowBlur = 0;

  ctxAlt.fillStyle = "#8a94a4";
  ctxAlt.font = "11px ui-monospace, Menlo, monospace";
  const last = state.path[state.path.length - 1];
  ctxAlt.fillText(`alt: ${(-last.z).toFixed(2)} m`, 8, 16);
}

// --- Animation loop (independent of the byte feed) --------------------------

function animate() {
  state.frameAnim = (state.frameAnim + 0.08) % (Math.PI * 2);
  drawXY();
  drawAlt();
  const now = performance.now();
  if (now - lastRateRefresh >= RATE_REFRESH_MS) {
    updateRates();
    lastRateRefresh = now;
  }
  requestAnimationFrame(animate);
}

// --- Controls + keyboard ----------------------------------------------------

function togglePlay() {
  if (state.pos >= (state.stream?.length || 0)) reset();
  state.running = !state.running;
  el.play.textContent = state.running ? "❚❚  Pause" : "▶  Play";
  state.startedAt = performance.now();
  if (state.running) requestAnimationFrame(feedChunk);
}

el.play.addEventListener("click", togglePlay);
el.reset.addEventListener("click", () => { reset(); state.running = false; el.play.textContent = "▶  Play"; });
el.trajectory.addEventListener("change", async () => {
  try { await loadStream(el.trajectory.value); }
  catch (err) { console.error(err); }
});

window.addEventListener("keydown", (e) => {
  if (e.target.matches("input, textarea, select")) return;
  if (e.key === " " || e.code === "Space") { e.preventDefault(); togglePlay(); }
  else if (e.key === "r" || e.key === "R") { reset(); state.running = false; el.play.textContent = "▶  Play"; }
  else if (e.key === "1" || e.key === "2" || e.key === "3") {
    const i = parseInt(e.key, 10) - 1;
    if (i >= 0 && i < el.trajectory.options.length) {
      el.trajectory.selectedIndex = i;
      el.trajectory.dispatchEvent(new Event("change"));
    }
  }
});

// --- Bootstrap ---------------------------------------------------------------

function sizeCanvases() {
  fitCanvas(el.xy, ctxXY);
  fitCanvas(el.alt, ctxAlt);
}
sizeCanvases();
window.addEventListener("resize", sizeCanvases);

el.play.disabled = true;
requestAnimationFrame(animate);
init().then(() => {
  state.running = true;
  el.play.textContent = "❚❚  Pause";
  state.startedAt = performance.now();
  requestAnimationFrame(feedChunk);
}).catch((err) => {
  el.play.disabled = true;
  el.play.textContent = "load error";
  console.error(err);
});
