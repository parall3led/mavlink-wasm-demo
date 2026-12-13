import { demo, neutral, presets, readRecording, run, locate } from "./model.mjs";

const el = id => document.getElementById(id);
const controls = [
  ["clock", "Clock offset", -1000, 1000, 5, "ms", "Timestamp shifts change the position used for comparison. A moving platform can show error even when its path looks unchanged."],
  ["noise", "Sensor noise", 0, 50, 1, "cm", "Gaussian position noise is added to each axis. The slider sets one standard deviation. The same seed replays the same noise."],
  ["loss", "Dropped samples", 0, 90, 1, "%", "Each pose has this probability of being discarded. Look at retention as well as RMSE. Missing samples contribute no error."],
  ["drift", "Accumulated drift", -15, 15, 0.5, "cm/s", "A constant velocity bias along X creates a position error that grows with elapsed time."],
  ["yaw", "Yaw misalignment", -90, 90, 1, "°", "Rotate the estimate around its first pose. Try fitting yaw and translation to isolate the residual error."],
];
let reference = demo(), source = reference;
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
el("reset").onclick = () => { settings = {...neutral}; active = ""; refresh(); };
el("restore").onclick = () => {
  source = reference = demo();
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
    source.length.toLocaleString() + " poses", formatTime(source.at(-1)[0]-source[0][0])
  ].join("  ·  ");
  for (const [key,,,,,unit] of controls) {
    const input = el(key);
    input.value = settings[key];
    input.parentNode.classList.toggle("active", settings[key] !== 0);
    input.parentNode.querySelector("output").value = settings[key] + " " + unit;
  }
  el("alignment").value = settings.alignment;
  el("note").textContent = controls.find(row => row[0] === active)?.at(-1) ||
    "Start from the original positions. Select any experiment name to apply a preset.";
  try {
    report = run(reference, source, settings);
  } catch (error) {
    report = null;
    el("plots").hidden = el("export").disabled = true;
    el("error").hidden = false;
    el("error").textContent = error.message;
    for (const key of ["rmse","p95","matched","kept"]) el(key).textContent = "—";
    return;
  }
  el("plots").hidden = el("export").disabled = false;
  el("error").hidden = true;
  for (const key of ["rmse","p95"]) el(key).innerHTML = numeric(report[key]) + " <small>m</small>";
  el("matched").innerHTML = report.matched.toLocaleString() + " <small>/ " + report.original.toLocaleString() + "</small>";
  el("kept").textContent = percent(report.retained);
  if (settings.alignment !== "none") el("note").textContent += " Before fitting, RMSE was " + numeric(report.raw) + " m.";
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
  // At extreme zoom the `.find` can return undefined → step=NaN → every
  // subsequent grid-line and label math produces NaN and paints nothing.
  // Fall back to 10*base so axis labels keep drawing at the outer edge.
  const base = 10 ** Math.floor(Math.log10(60/scale));
  const step = ([1,2,5,10].find(n=>n*base*scale>=60) || 10) * base;
  const label = n => String(Number(n.toPrecision(5)));
  for(let x=Math.ceil((x0-40/scale)/step)*step; X(x)<w; x+=step) {
    line(ctx,X(x),0,X(x),h,"#dce6e5");
    ctx.fillText(label(x),X(x)+4,h-9);
  }
  for(let y=Math.ceil((y0-40/scale)/step)*step; Y(y)>0; y+=step) {
    line(ctx,0,Y(y),w,Y(y),"#dce6e5");
    ctx.fillText(label(y),6,Y(y)-4);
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
      if(i && samples[i].time-samples[i-1].time>report.maxGap+1e-6) gap=true;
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

let markTrack, markTrace;
function traceLayer(samples) {
  const plot=layer(el("trace")), {ctx,w,h}=plot;
  const top=Math.max(report.max,0.01), t0=samples[0].time, duration=samples.at(-1).time-t0;
  const X=t=>56+(w-66)*(t-t0)/duration, Y=v=>h-17-(h-32)*v/top;
  for(const value of [0,top/2,top]) {
    line(ctx,56,Y(value),w-10,Y(value),"#dce6e5");
    ctx.fillText(numeric(value),0,Y(value)+3);
  }
  ctx.fillStyle=orange;
  ctx.beginPath();
  for(let i=0;i<samples.length;i++) {
    const {time,error}=samples[i];
    if(!i || time-samples[i-1].time>report.maxGap+1e-6) {
      ctx.moveTo(X(time),Y(error)); ctx.fillRect(X(time)-1,Y(error)-1,2,2);
    } else ctx.lineTo(X(time),Y(error));
  }
  ctx.lineWidth=1.7; ctx.strokeStyle=orange; ctx.stroke();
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
  el("at").textContent=numeric(sample.error)+" m";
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
async function read(file) {
  if(file.size>16*1024*1024) throw Error("Each recording must fit within 16 MiB.");
  return readRecording(await file.text());
}
el("files").onsubmit=async event=>{
  event.preventDefault();
  const first=el("ref").files[0], second=el("est").files[0];
  try {
    const [a,b]=await Promise.all([read(first),second?read(second):null]);
    run(a,b||a,neutral);
    reference=a; source=b||a;
    names=second?[first.name,second.name]:[first.name];
    settings={...neutral};active="";
    el("importer").close();refresh();
  } catch(e) { el("problem").textContent=e.message; }
};
el("export").onclick=()=>{
  const link=document.createElement("a");
  const data={...report,names,reference,source:source===reference?null:source,
    model:"trajectory-lab/1", settingsUnits:{clock:"ms",noise:"cm",loss:"%",drift:"cm/s",yaw:"deg"}};
  link.href=URL.createObjectURL(new Blob([JSON.stringify(data)],{type:"application/json"}));
  link.download="trajectory-lab.json";link.click();
  setTimeout(()=>URL.revokeObjectURL(link.href),1000);
};
refresh();
