// main.js — glues the WASM parser to the UI.
//
// Everything that matters about MAVLink here happens inside WASM: byte
// in, bool out, payload buffer exposed via pointer. JS only does rendering.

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
  nFail:      $("n-fail"),
  bytes:      $("bytes"),
  msgs:       $("msgs"),
  xy:         $("xy"),
  alt:        $("alt"),
};

const ctxXY  = el.xy.getContext("2d");
const ctxAlt = el.alt.getContext("2d");

const state = {
  Module: null,
  stream: null,          // Uint8Array
  pos:    0,             // current byte index
  running: false,
  path:   [],            // {x, y, z, t}
  prevFeed: 0,           // prior CRC-ok count (to detect state transitions in JS)
  startedAt: 0,
};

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
  // Pre-roll ~15% of the stream so the first paint isn't empty — the
  // animation then picks up from the partial trail already on screen.
  const prerollBytes = Math.min(state.stream.length, Math.floor(state.stream.length * 0.15));
  for (let i = 0; i < prerollBytes; i++) {
    const b = state.stream[i];
    if (state.Module.ccall("mv_feed", "number", ["number"], [b])) handleLanded();
  }
  state.pos = prerollBytes;
  el.nBytes.textContent = prerollBytes;
  drawXY();
  drawAlt();
  renderByteTicker(prerollBytes);
}

function reset() {
  state.Module.ccall("mv_reset", "void", [], []);
  state.pos = 0;
  state.path = [];
  el.nFrames.textContent = 0;
  el.nBytes.textContent  = 0;
  el.nOk.textContent     = 0;
  el.nFail.textContent   = 0;
  el.bytes.textContent   = "";
  el.msgs.innerHTML      = "";
  drawXY();
  drawAlt();
  state.startedAt = performance.now();
}

function feedChunk() {
  if (!state.running) return;
  const speed = parseInt(el.speed.value, 10);
  // Stream was generated at 50 Hz position updates. One "tick" = 1/50 s of
  // sim time; at 1× that's 20 ms wall. We consume up to `batch` bytes per
  // animation frame regardless, pacing by sim-time elapsed.
  const now = performance.now();
  const simElapsedMs = (now - state.startedAt) * speed;
  // Advance `pos` until we've written enough frames to cover simElapsedMs,
  // but cap at a safety limit per tick so the UI doesn't freeze on fast replays.
  const hardCap = 4096;
  let consumed = 0;
  let framesThisTick = 0;

  while (state.pos < state.stream.length && consumed < hardCap) {
    const b = state.stream[state.pos++];
    consumed++;
    const landed = state.Module.ccall("mv_feed", "number", ["number"], [b]);
    if (landed) {
      framesThisTick++;
      handleLanded();
    }
  }
  el.nBytes.textContent = state.pos;
  if (consumed > 0) renderByteTicker(consumed);
  // Stop on EOF
  if (state.pos >= state.stream.length) {
    state.running = false;
    el.play.textContent = "▶  Play";
    el.play.setAttribute("aria-pressed", "false");
    return;
  }
  // Keep paced to simElapsedMs: not exact, but good enough — the real limit
  // is the hardCap + the raf cadence.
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
    // uint32 t_boot_ms + 6 * float
    const dv = new DataView(Module.HEAPU8.buffer, pptr, plen);
    const t_ms = dv.getUint32(0, true);
    const x    = dv.getFloat32(4,  true);
    const y    = dv.getFloat32(8,  true);
    const z    = dv.getFloat32(12, true);
    state.path.push({x, y, z, t_ms});
    if (state.path.length % 3 === 0) { drawXY(); drawAlt(); }
  }
}

function renderByteTicker(nJustConsumed) {
  // Render the last ~16 bytes just consumed, in hex, so the eye can see motion.
  const end = state.pos;
  const start = Math.max(0, end - 80);
  let out = "";
  for (let i = start; i < end; i++) {
    const h = state.stream[i].toString(16).padStart(2, "0").toUpperCase();
    out += (i === start || (i % 16 === 0) ? "\n" : " ") + h;
  }
  el.bytes.textContent = out.trimStart();
  el.bytes.scrollTop = el.bytes.scrollHeight;
}

function drawXY() {
  const w = el.xy.width, h = el.xy.height;
  ctxXY.fillStyle = "#0b0d10";
  ctxXY.fillRect(0, 0, w, h);
  // Light grid
  ctxXY.strokeStyle = "#1a2029";
  ctxXY.lineWidth = 1;
  for (let i = 0; i <= 10; i++) {
    const gx = (i / 10) * w, gy = (i / 10) * h;
    ctxXY.beginPath(); ctxXY.moveTo(gx, 0); ctxXY.lineTo(gx, h); ctxXY.stroke();
    ctxXY.beginPath(); ctxXY.moveTo(0, gy); ctxXY.lineTo(w, gy); ctxXY.stroke();
  }
  if (state.path.length === 0) return;

  // Autoscale to the figure-8 extent (~ ±10 m)
  const pad = 20;
  let minx = Infinity, maxx = -Infinity, miny = Infinity, maxy = -Infinity;
  for (const p of state.path) {
    if (p.x < minx) minx = p.x; if (p.x > maxx) maxx = p.x;
    if (p.y < miny) miny = p.y; if (p.y > maxy) maxy = p.y;
  }
  const dx = Math.max(1, maxx - minx), dy = Math.max(1, maxy - miny);
  const sx = (w - pad*2) / dx, sy = (h - pad*2) / dy;
  const s = Math.min(sx, sy);
  const cx = (w - s*dx) / 2 - s*minx;
  const cy = (h - s*dy) / 2 - s*miny;

  // Trail
  ctxXY.strokeStyle = "#7ee787";
  ctxXY.lineWidth = 2;
  ctxXY.beginPath();
  for (let i = 0; i < state.path.length; i++) {
    const p = state.path[i];
    const px = p.x * s + cx, py = h - (p.y * s + cy);
    if (i === 0) ctxXY.moveTo(px, py); else ctxXY.lineTo(px, py);
  }
  ctxXY.stroke();

  // Head marker
  const last = state.path[state.path.length - 1];
  const hx = last.x * s + cx, hy = h - (last.y * s + cy);
  ctxXY.fillStyle = "#e4e9ef";
  ctxXY.beginPath(); ctxXY.arc(hx, hy, 4, 0, Math.PI * 2); ctxXY.fill();

  // Axis labels
  ctxXY.fillStyle = "#8a94a4";
  ctxXY.font = "11px ui-monospace, Menlo, monospace";
  ctxXY.fillText(`x: ${last.x.toFixed(2)} m`, 8, h - 20);
  ctxXY.fillText(`y: ${last.y.toFixed(2)} m`, 8, h - 6);
}

function drawAlt() {
  const w = el.alt.width, h = el.alt.height;
  ctxAlt.fillStyle = "#0b0d10";
  ctxAlt.fillRect(0, 0, w, h);
  ctxAlt.strokeStyle = "#1a2029";
  ctxAlt.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const gy = (i / 4) * h;
    ctxAlt.beginPath(); ctxAlt.moveTo(0, gy); ctxAlt.lineTo(w, gy); ctxAlt.stroke();
  }
  if (state.path.length < 2) return;
  // Alt = -z (NED down-positive → up-positive for display)
  let minA = Infinity, maxA = -Infinity;
  for (const p of state.path) { const a = -p.z; if (a < minA) minA = a; if (a > maxA) maxA = a; }
  if (maxA - minA < 0.2) { const c = (minA + maxA) / 2; minA = c - 0.5; maxA = c + 0.5; }
  const pad = 10;
  const sx = (w - pad*2) / (state.path.length - 1);
  const sy = (h - pad*2) / (maxA - minA);
  ctxAlt.strokeStyle = "#58a6ff";
  ctxAlt.lineWidth = 2;
  ctxAlt.beginPath();
  state.path.forEach((p, i) => {
    const px = pad + i * sx;
    const py = h - pad - (-p.z - minA) * sy;
    if (i === 0) ctxAlt.moveTo(px, py); else ctxAlt.lineTo(px, py);
  });
  ctxAlt.stroke();
  ctxAlt.fillStyle = "#8a94a4";
  ctxAlt.font = "11px ui-monospace, Menlo, monospace";
  const last = state.path[state.path.length - 1];
  ctxAlt.fillText(`alt: ${(-last.z).toFixed(2)} m`, 8, 16);
}

el.play.addEventListener("click", () => {
  if (state.pos >= (state.stream?.length || 0)) reset();
  state.running = !state.running;
  el.play.textContent = state.running ? "❚❚  Pause" : "▶  Play";
  state.startedAt = performance.now();
  if (state.running) requestAnimationFrame(feedChunk);
});

el.reset.addEventListener("click", () => { reset(); state.running = false; el.play.textContent = "▶  Play"; });

el.trajectory.addEventListener("change", async () => {
  try { await loadStream(el.trajectory.value); }
  catch (err) { console.error(err); }
});

el.play.disabled = true;
init().then(() => {
  // Autoplay on load — the demo landing page should animate itself. Users who
  // want to pause can still hit the button.
  state.running = true;
  el.play.textContent = "❚❚  Pause";
  state.startedAt = performance.now();
  requestAnimationFrame(feedChunk);
}).catch((err) => {
  el.play.disabled = true;
  el.play.textContent = "load error";
  console.error(err);
});
