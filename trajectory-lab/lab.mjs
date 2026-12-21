import { demo, neutral, presets, readTrack, run, sweep, simulate, locate, gridTicks, defaultImu, parseImu, runFilter, filterEfficiency,
  outageRadius, outageHold } from "./model.mjs";
import { rmseInterval, suggestOffset } from "./metrics.mjs";
import { decodeTrack } from "../evaluation.mjs";
import { readResults, resultsTrack, streamKind } from "../openvins.mjs";

const el = id => document.getElementById(id);
const controls = [
  ["clock", "Clock offset", -1000, 1000, 5, "ms", "Timestamp shifts change the position used for comparison. A moving platform can show error even when its path looks unchanged."],
  ["noise", "Sensor noise", 0, 50, 1, "cm", "Gaussian position noise is added to each axis. The slider sets one standard deviation. The same seed replays the same noise."],
  ["loss", "Dropped samples", 0, 90, 1, "%", "Each pose has this probability of being discarded. Look at retention as well as RMSE. Missing samples contribute no error."],
  ["drift", "Accumulated drift", -15, 15, 0.5, "cm/s", "A constant velocity bias along X creates a position error that grows with elapsed time."],
  ["yaw", "Yaw misalignment", -90, 90, 1, "°", "Rotate the estimate around its first pose. Try fitting yaw and translation to isolate the residual error."],
  ["scale", "Scale error", -20, 20, 1, "%", "Every displacement from the first pose is stretched, as with an unresolved monocular scale. Rigid fits cannot remove it; a Sim(3) fit can."],
  ["outage", "Vision outage", 0, 10, 0.5, "s", "Vision drops for this long in the middle of the run and only the IMU propagates. Error grows from the loaded noise densities, starting from a perfect state. Position and heading errors remain after vision returns."],
  ["claimed", "Claimed uncertainty", 0, 50, 1, "cm", "The estimate reports this standard deviation per axis as its covariance. Mean NEES near 3 means the claim matches the actual error. Far above 3 means the filter is overconfident, below 3 that it is too cautious."],
];
let reference = demo(), source = reference, resets = [], origin = "", imu = defaultImu, filterRuns = null;
let names = ["Figure eight"], settings = {...neutral, ...presets.drift};
let report, cursor = 0, active = "drift", playing = false, last = 0, frame, queued;
const blue = "#087b86", orange = "#df512e";
const numeric = n => Math.abs(n) >= 10000 ? n.toExponential(2) : n.toFixed(3);
const formatTime = seconds => seconds.toFixed(2) + " s";
const percent = n => (100*n).toFixed(1) + "%";

for (const [key, label, min, max, step, unit] of controls) {
  const section = document.createElement("div");
  section.className = "effect";
  section.innerHTML = `<div class="row"><button title="Apply this preset alone"><span>0${el("controls").children.length+1}</span>${label}</button><output for="${key}"></output></div>
    <input id="${key}" aria-label="${label}" type="range" min="${min}" max="${max}" step="${step}">`;
  el("controls").append(section);
  section.querySelector("button").onclick = () => {
    active = key;
    settings = {...neutral, ...presets[key]};
    refresh();
  };
  el(key).oninput = event => {
    active = key;
    settings[key] = event.target.valueAsNumber;
    section.querySelector("output").value = settings[key] + " " + unit;
    cancelAnimationFrame(queued);
    queued = requestAnimationFrame(refresh);
  };
}
el("alignment").onchange = () => { settings.alignment = el("alignment").value; refresh(); };
el("window").onchange = () => { settings.fitWindow = Number(el("window").value); refresh(); };
el("imu-load").onclick = () => el("imu-file").click();
el("imu-file").onchange = async () => {
  const file = el("imu-file").files[0];
  if (!file) return;
  try { imu = parseImu(await file.text(), file.name); refresh(); }
  catch (error) { el("note").textContent = error.message; }
  el("imu-file").value = "";
};
el("apply-offset").onclick = () => {
  const value = Number(el("apply-offset").dataset.clock);
  if (Number.isFinite(value)) { settings.clock = value; active = "clock"; refresh(); }
};
el("reset").onclick = () => { settings = {...neutral}; active = ""; refresh(); };
el("restore").onclick = () => {
  source = reference = demo();
  resets = []; origin = ""; filterRuns = null;
  names = ["Figure eight"];
  settings = {...neutral, ...presets.drift};
  active = "drift";
  refresh();
};

function refresh() {
  pause();
  el("name").textContent = names.join(" / ");
  el("restore").hidden = names[0] === "Figure eight" && names.length === 1;
  el("meta").textContent = [
    el("restore").hidden ? "Synthetic" : source === reference ? "Simulated estimate" : "Paired recordings",
    source.length.toLocaleString() + " poses", formatTime(source.at(-1)[0]-source[0][0]),
    origin, resets.length ? resets.length + (resets.length === 1 ? " reset" : " resets") : ""
  ].filter(Boolean).join("  ·  ");
  for (const [key,,,,,unit] of controls) {
    const input = el(key);
    input.value = settings[key];
    input.parentNode.classList.toggle("active", settings[key] !== 0);
    input.parentNode.querySelector("output").value = settings[key] + " " + unit;
  }
  el("alignment").value = settings.alignment;
  el("window").value = String(settings.fitWindow || 0);
  el("imu-label").textContent = imu.label;
  if (el("imu-hold").dataset.for !== imu.label + imu.gyroscope_noise_density) {
    el("imu-hold").dataset.for = imu.label + imu.gyroscope_noise_density;
    const hold = metres => outageHold(imu, metres).toFixed(1) + " s";
    el("imu-hold").textContent = "95% within 10 cm for " + hold(0.1) + " · 1 m for " + hold(1);
  }
  el("suggestion").hidden = true;
  el("note").textContent = controls.find(row => row[0] === active)?.at(-1) ||
    "Start from the original positions. Select any experiment name to apply a preset.";
  try {
    report = run(reference, source, {...settings, imu}, resets);
  } catch (error) {
    report = null;
    el("plots").hidden = el("export").disabled = true;
    el("error").hidden = false;
    el("error").textContent = error.message;
    for (const key of ["rmse","p95","matched","kept","interval"]) el(key).textContent = key === "interval" ? "" : "—";
    el("quality").hidden = true;
    return;
  }
  el("plots").hidden = el("export").disabled = false;
  el("error").hidden = true;
  for (const key of ["rmse","p95"]) el(key).innerHTML = numeric(report[key]) + " <small>m</small>";
  el("matched").innerHTML = report.matched.toLocaleString() + " <small>/ " + report.original.toLocaleString() + "</small>";
  el("kept").textContent = percent(report.retained);
  const {rotation, consistency, segments, closure, drift} = report;
  el("gap").innerHTML = numeric(closure.gap) + " <small>m · " + (100*closure.share).toFixed(closure.share < 0.01 ? 2 : 1) + "%</small>";
  el("drift-rate").parentNode.hidden = !drift.length;
  const longest = drift.at(-1);
  el("drift-rate").innerHTML = longest ? (100*longest.share).toFixed(1) + " <small>% per " + longest.distance + " m</small>" : "";
  el("drift-windows").textContent = drift.slice(0, -1).map(row => (100*row.share).toFixed(1) + "% per " + row.distance + " m").join(" · ");
  el("rotation").parentNode.hidden = !rotation;
  if (rotation) el("rotation").innerHTML = rotation.rmse.toFixed(2) + " <small>° RMS</small>";
  el("nees").parentNode.hidden = el("inside").parentNode.hidden = !consistency;
  if (consistency) {
    el("nees").innerHTML = consistency.mean.toFixed(2) + " <small>/ 3</small>";
    el("inside").textContent = percent(consistency.inside);
  }
  el("segments").parentNode.hidden = segments.length < 2;
  el("efficiency").parentNode.hidden = !report.bound;
  if (report.bound) el("efficiency").innerHTML = report.bound.efficiency.toFixed(2) + " <small>× bound</small>";
  el("efficiency-runs").textContent = report.bound && filterRuns ?
    filterRuns.count + " seeds: " + filterRuns.efficiency.toFixed(2) + "×" : "";
  el("segments").textContent = segments.length;
  el("quality").hidden = false;
  if (settings.alignment !== "none") el("note").textContent += " Before fitting, RMSE was " + numeric(report.raw) + " m.";
  if (report.scale !== undefined && settings.alignment === "sim3") el("note").textContent += " Fitted scale " + report.scale.toFixed(4) + ".";
  if (report.outage) el("note").textContent += " The closed-form law puts 95% of outcomes within " +
    numeric(outageRadius(imu, report.outage[1] - report.outage[0])) + " m when vision returns.";
  if (report.fitWindow) el("note").textContent += " Fitted on the first " + report.fitWindow + " s of each segment, " +
    report.scored.toLocaleString() + " held-out poses scored. A whole-run fit would report " + numeric(report.wholeRun) + " m.";
  interval();
  render();
}

// Cache the two static plots. Playback draws only the synchronized markers.
function layer(canvas) {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  const dpr = Math.min(3, window.devicePixelRatio || 1);
  const image = document.createElement("canvas");
  canvas.width = image.width = Math.round(w*dpr);
  canvas.height = image.height = Math.round(h*dpr);
  const ctx = image.getContext("2d");
  ctx.scale(dpr,dpr);
  ctx.font = "11px ui-monospace, monospace";
  ctx.fillStyle = "#57717b";
  return {w,h,ctx,restore() {
    const c = canvas.getContext("2d");
    c.setTransform(1,0,0,1,0,0);
    c.clearRect(0,0,canvas.width,canvas.height);
    c.drawImage(image,0,0);
    c.scale(dpr,dpr);
    return c;
  }};
}

function line(ctx, x1,y1,x2,y2, color, width=1) {
  ctx.beginPath(); ctx.strokeStyle = color; ctx.lineWidth = width;
  ctx.moveTo(x1,y1); ctx.lineTo(x2,y2); ctx.stroke();
}

function trackLayer(samples) {
  const plot = layer(el("path"));
  const {w,h,ctx} = plot;
  const [a,b] = [...el("plane").value].map(c => "XYZ".indexOf(c));
  let x0=Infinity, x1=-Infinity, y0=Infinity, y1=-Infinity;
  for (const sample of samples) {
    for (const p of [sample.reference, sample.aligned]) {
      x0=Math.min(x0,p[a]); x1=Math.max(x1,p[a]); y0=Math.min(y0,p[b]); y1=Math.max(y1,p[b]);
    }
  }
  const scale = Math.min((w-78)/Math.max(.01,x1-x0),(h-64)/Math.max(.01,y1-y0));
  const X = x => w/2 + (x-(x0+x1)/2)*scale;
  const Y = y => h/2 - (y-(y0+y1)/2)*scale;
  for (const x of gridTicks((x0+x1)/2, w, scale)) {
    line(ctx,X(x),0,X(x),h,"#dce6e5");
    ctx.fillText(String(x),X(x)+4,h-9);
  }
  for (const y of gridTicks((y0+y1)/2, h, scale)) {
    line(ctx,0,Y(y),w,Y(y),"#dce6e5");
    ctx.fillText(String(y),6,Y(y)-4);
  }
  const stride = Math.max(1,Math.ceil(samples.length/6000));
  for (const [field,color] of [["reference",blue],["aligned",orange]]) {
    ctx.strokeStyle=ctx.fillStyle=color;
    ctx.lineWidth=field==="reference"?3:2.4;
    ctx.lineJoin="round";
    ctx.setLineDash(field==="reference"?[]:[7,4]);
    ctx.beginPath();
    let gap=true;
    for(let i=0;i<samples.length;i++) {
      if(i && broken(samples,i)) gap=true;
      if(i%stride && i!==samples.length-1) continue;
      const p=samples[i][field], x=X(p[a]), y=Y(p[b]);
      if(gap){ctx.moveTo(x,y);ctx.fillRect(x-1.5,y-1.5,3,3);}
      else ctx.lineTo(x,y);
      gap=false;
    }
    ctx.stroke();
  }
  ctx.fillStyle="#526872";
  ctx.fillText(el("plane").value+"  /  m",w-64,17);
  return sample => {
    const c=plot.restore(), p=sample.reference, q=sample.aligned;
    line(c,X(p[a]),Y(p[b]),X(q[a]),Y(q[b]),"#284455",1.5);
    for(const [v,color] of [[p,blue],[q,orange]]) {
      c.fillStyle=color; c.strokeStyle="white"; c.lineWidth=2;
      c.beginPath(); c.arc(X(v[a]),Y(v[b]),6,0,Math.PI*2); c.fill(); c.stroke();
    }
  };
}

// The RMSE range: seeds when random effects are on, otherwise a block bootstrap.
// Seed sweeps rerun the experiment, so they wait until the controls are idle.
let sweepTimer, sweepToken = 0;
function interval() {
  clearTimeout(sweepTimer);
  const token = ++sweepToken, scored = report.samples.filter(s => !s.fitted);
  const show = (low, high, label) => el("interval").textContent = el("interval").title =
    numeric(low) + "–" + numeric(high) + " m · " + label;
  el("interval").textContent = el("interval").title = "";
  const random = settings.noise || settings.loss || settings.outage;
  if (!random) {
    const range = report.rmse > 1e-9 && rmseInterval(scored);
    if (range) show(range.low, range.high, "block bootstrap");
  }
  const count = Math.max(8, Math.min(32, Math.floor(400000 / source.length)));
  const current = {...settings, imu};
  sweepTimer = setTimeout(() => {
    if (token !== sweepToken) return;
    const result = random && sweep(reference, source, current, resets, count);
    if (result) show(result.low, result.high, result.count + " seeds");
    suggest(current);
  }, 250);
}

// Offer the clock shift that lines up the speed profiles. Never applied silently.
function suggest(current) {
  const found = suggestOffset(simulate(source, current), reference);
  if (!found || found.edge || !(found.correlation >= 0.6) || Math.abs(found.offset) < 0.01) return;
  const clock = Math.round(current.clock + found.offset * 1000);
  if (Math.abs(clock) > 1000) return;
  // Audit before offering: the shift must cut the RMSE by at least 5%.
  let better;
  try { better = run(reference, source, {...current, clock}, resets).rmse; } catch { return; }
  if (!(better < 0.95 * report.rmse)) return;
  el("suggestion-text").textContent = "Speed profiles line up best " + (found.offset > 0 ? "+" : "−") +
    Math.abs(found.offset * 1000).toFixed(0) + " ms from here (r = " + found.correlation.toFixed(2) +
    "), which would bring RMSE to " + numeric(better) + " m.";
  el("apply-offset").dataset.clock = clock;
  el("suggestion").hidden = false;
}

// Lines break at reference gaps and at estimator resets.
const broken=(samples,i)=>samples[i].time-samples[i-1].time>report.maxGap+1e-6||samples[i].segment!==samples[i-1].segment;

let markTrack, markTrace;
function traceLayer(samples) {
  const plot=layer(el("trace")), {ctx,w,h}=plot;
  const bounded=samples.filter(s=>s.bound!==undefined);
  const widest=bounded.reduce((m,s)=>Math.max(m,s.bound),0);
  const law=report.outage?outageRadius(imu,report.outage[1]-report.outage[0]):0;
  const top=Math.max(report.max,Math.min(widest,4*report.max),law,0.01), t0=samples[0].time, duration=samples.at(-1).time-t0;
  const X=t=>56+(w-66)*(t-t0)/duration, Y=v=>h-17-(h-32)*Math.min(v,top*1.04)/top;
  for(const value of [0,top/2,top]) {
    line(ctx,56,Y(value),w-10,Y(value),"#dce6e5");
    ctx.fillText(numeric(value),0,Y(value)+3);
  }
  const fitted=samples.filter(s=>s.fitted);
  if(fitted.length) {
    ctx.fillStyle="rgba(8,123,134,.08)";
    let begin=null;
    for(let i=0;i<=samples.length;i++) {
      const on=i<samples.length&&samples[i].fitted;
      if(on&&begin===null) begin=samples[i].time;
      if(!on&&begin!==null) { ctx.fillRect(X(begin),5,X(samples[i-1].time)-X(begin),h-22); begin=null; }
    }
    ctx.fillStyle="#57717b"; ctx.fillText("fit",X(fitted[0].time)+4,h-21);
  }
  if(report.outage) {
    const [a,b]=report.outage.map(t=>Math.min(Math.max(t,t0),samples.at(-1).time));
    ctx.fillStyle="rgba(123,90,166,.10)"; ctx.fillRect(X(a),5,X(b)-X(a),h-22);
    ctx.fillStyle="#7b5aa6"; ctx.fillText("IMU only",X(a)+4,h-21);
  }
  for(const reset of report.resets) {
    if(reset<t0||reset>samples.at(-1).time) continue;
    ctx.setLineDash([2,3]); line(ctx,X(reset),5,X(reset),h-17,"#7b5aa6",1.2); ctx.setLineDash([]);
    ctx.fillStyle="#7b5aa6"; ctx.fillText("reset",X(reset)+4,12);
  }
  const trace=(field,color,width,dash)=>{
    ctx.beginPath();
    for(let i=0;i<samples.length;i++) {
      const {time}=samples[i], value=samples[i][field];
      if(value===undefined) continue;
      if(!i || broken(samples,i) || samples[i-1][field]===undefined) ctx.moveTo(X(time),Y(value));
      else ctx.lineTo(X(time),Y(value));
    }
    ctx.setLineDash(dash); ctx.lineWidth=width; ctx.strokeStyle=color; ctx.stroke(); ctx.setLineDash([]);
  };
  ctx.fillStyle=orange;
  for(let i=0;i<samples.length;i++) if(!i || broken(samples,i))
    ctx.fillRect(X(samples[i].time)-1,Y(samples[i].error)-1,2,2);
  trace("error",orange,1.7,[]);
  if(bounded.length) {
    ctx.globalAlpha=.85; trace("bound","#ffffff",3.2,[]); ctx.globalAlpha=1;
    trace("bound","#152c36",1.6,[6,4]);
  }
  if(report.outage) {
    // The closed-form 95% radius from the moment vision drops.
    const [a,b]=report.outage;
    ctx.beginPath();
    for(let i=0;i<=60;i++){const t=a+(b-a)*i/60, y=Y(outageRadius(imu,t-a)); i?ctx.lineTo(X(t),y):ctx.moveTo(X(t),y);}
    ctx.setLineDash([5,3]); ctx.lineWidth=1.6; ctx.strokeStyle="#7b5aa6"; ctx.stroke(); ctx.setLineDash([]);
  }
  el("keys").querySelector(".k-law").hidden=!report.outage;
  const crb=samples.some(s=>s.crb!==undefined);
  if(crb) trace("crb","#2f9e5b",1.8,[2,3]);
  el("keys").querySelector(".k-bound").hidden=!bounded.length;
  el("keys").querySelector(".k-crb").hidden=!crb;
  el("trace").onclick=e=>{
    pause(); el("seek").value=(e.offsetX-56)/(w-66); seek();
  };
  return sample=>{
    const c=plot.restore(), x=X(sample.time);
    line(c,x,5,x,h-7,"#152c36");
    c.beginPath(); c.arc(x,Y(sample.error),4,0,Math.PI*2); c.fillStyle=orange;c.fill();
  };
}

function render() {
  if(!report) return;
  markTrack=trackLayer(report.samples);
  markTrace=traceLayer(report.samples);
  seek();
}
function seek() {
  const rows=report.samples;
  const length=rows.at(-1).time-rows[0].time;
  cursor=el("seek").valueAsNumber*length;
  const sample=rows[locate(rows,rows[0].time+cursor)];
  markTrack(sample); markTrace(sample);
  el("at").textContent=numeric(sample.error)+" m"+
    (sample.bound===undefined?"":"  ·  95% bound "+numeric(sample.bound)+" m")+
    (sample.crb===undefined?"":"  ·  Cramér–Rao "+numeric(sample.crb)+" m")+
    (sample.rotation===undefined?"":"  ·  "+sample.rotation.toFixed(2)+"°");
  el("time").textContent=formatTime(cursor)+" / "+formatTime(length);
}
function pause() {
  playing=false;
  cancelAnimationFrame(frame);
  el("play").textContent="▶";
  el("play").setAttribute("aria-label","Play");
}
function tick(now) {
  const length=report.samples.at(-1).time-report.samples[0].time;
  cursor+=(now-last)*Number(el("speed").value)/1000;
  last=now;
  el("seek").value=cursor/length;
  seek();
  if(cursor>=length) pause();
  else frame=requestAnimationFrame(tick);
}
el("seek").oninput=()=>{pause();seek();};
el("play").onclick=()=>{
  if(playing) return pause();
  if(el("seek").valueAsNumber===1) {el("seek").value=0;seek();}
  playing=true;
  el("play").textContent="Ⅱ";
  el("play").setAttribute("aria-label","Pause");
  last=performance.now(); frame=requestAnimationFrame(tick);
};
el("plane").onchange=render;
window.addEventListener("resize",render);

el("load").onclick=()=>{el("problem").textContent="";el("files").reset();el("importer").showModal();};
el("close").onclick=()=>el("importer").close();
// WebAssembly modules load on first use. The offline build embeds them.
const modules = {};
function wasm(name, factory, label) {
  return modules[name] ??= new Promise((resolve, reject) => {
    const start = () => {
      const binary = window[name.toUpperCase() + "_WASM_BASE64"];
      resolve(window[factory](binary ? {wasmBinary: Uint8Array.from(atob(binary), c => c.charCodeAt(0))} : {}));
    };
    if (window[factory]) return start();
    const script = document.createElement("script");
    script.src = new URL("../" + name + "_wasm.js", location.href).href;
    script.onload = start;
    script.onerror = () => { delete modules[name]; reject(Error("Could not load the " + label + ".")); };
    document.head.append(script);
  });
}
const mavlink = () => wasm("mavlink", "createMavlinkModule", "MAVLink parser");
async function read(file) {
  // OpenVINS replay output (its stdout) can be long: tracks and points ride along with the poses.
  const head=new Uint8Array(await file.slice(0,4).arrayBuffer()), kind=streamKind(head);
  if(file.size>(kind==="OVVR"?256:16)*1024*1024) throw Error("Each recording must fit within "+(kind==="OVVR"?256:16)+" MiB.");
  if(kind==="OVSS") throw Error("That is the replay's input. Import what ov_msckf_replay wrote: its stdout (OVVR results) or its --tum file.");
  if(kind==="OVVR") {
    const track=resultsTrack(readResults(new Uint8Array(await file.arrayBuffer())));
    if(track.points.length<3) throw Error("Found "+track.points.length+" initialized OpenVINS poses: "+track.message+".");
    if(track.points.length>50000) throw Error("Use 3 to 50,000 poses.");
    return {...track, origin: track.message};
  }
  if(!/\.(bin|tlog|mavlink)$/i.test(file.name)) return {...readTrack(await file.text()), origin:""};
  const track=decodeTrack(new Uint8Array(await file.arrayBuffer()), await mavlink());
  if(track.points.length<3) throw Error("Found "+track.points.length+" usable MAVLink poses. Use LOCAL_POSITION_NED or ODOMETRY with at least 3.");
  if(track.points.length>50000) throw Error("Use 3 to 50,000 poses.");
  return {...track, origin: track.message+(track.failed?", "+track.failed+" failed poses excluded":"")};
}
// Run the error-state Kalman filter in the browser against its own truth,
// with the IMU noise loaded in the lab.
el("run-filter").onclick=async()=>{
  try {
    const value=id=>el(id).valueAsNumber;
    const options={fixRate:value("f-rate"),fixSigma:value("f-sigma")/100,outage:value("f-outage"),
      tuning:value("f-tuning"),seed:value("f-seed"),imu};
    if(!(options.fixRate>=0.5&&options.fixRate<=200&&options.fixSigma>0&&options.outage>=0&&options.outage<=30&&
         options.tuning>0&&Number.isInteger(options.seed)&&options.seed>=0))
      throw Error("Use 0.5 to 200 Hz fixes, a positive noise, an outage up to 30 s and a whole seed.");
    const module=await wasm("eskf","createEskfModule","filter");
    el("run-filter").textContent="Running 16 seeds…"; el("run-filter").disabled=true;
    await new Promise(requestAnimationFrame);
    // One run is one draw; 16 seeds estimate the filter's expected efficiency.
    const runs=Array.from({length:16},(_,k)=>runFilter(module,{...options,seed:options.seed+k}));
    const result=runs[0];
    filterRuns={count:runs.length,efficiency:filterEfficiency(runs)};
    reference=result.truth; source=result.estimate; resets=[];
    origin="error-state Kalman filter · "+options.fixRate+" Hz fixes"+(options.outage?" · "+options.outage+" s outage":"")+
      (options.tuning!==1?" · assumes "+options.tuning+"× IMU noise":"");
    names=["Filter truth","Filter estimate"];
    settings={...neutral};active="";
    el("importer").close();refresh();
  } catch(e) { el("problem").textContent=e.message; }
  finally { el("run-filter").textContent="Run filter"; el("run-filter").disabled=false; }
};
el("files").onsubmit=async event=>{
  event.preventDefault();
  const first=el("ref").files[0], second=el("est").files[0];
  try {
    const [a,b]=await Promise.all([read(first),second?read(second):null]);
    const estimate=b||a;
    run(a.points,estimate.points,neutral,estimate.resets);
    reference=a.points; source=estimate.points; resets=estimate.resets; origin=estimate.origin; filterRuns=null;
    names=second?[first.name,second.name]:[first.name];
    settings={...neutral};active="";
    el("importer").close();refresh();
  } catch(e) { el("problem").textContent=e.message; }
};
el("export").onclick=()=>{
  const link=document.createElement("a");
  const data={...report,names,reference,source:source===reference?null:source,sourceResets:resets,imu,
    model:"trajectory-lab/1", settingsUnits:{clock:"ms",noise:"cm",loss:"%",drift:"cm/s",yaw:"deg",scale:"%",claimed:"cm",outage:"s",fitWindow:"s"}};
  link.href=URL.createObjectURL(new Blob([JSON.stringify(data)],{type:"application/json"}));
  link.download="trajectory-lab.json";link.click();
  setTimeout(()=>URL.revokeObjectURL(link.href),1000);
};
refresh();
