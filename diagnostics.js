// diagnostics.js — isolated read-only telemetry diagnostics.
(() => {
  "use strict";
  const $ = (id) => document.getElementById(id);
  const ui = {
    connect: $("serial-connect"), disconnect: $("serial-disconnect"),
    baud: $("serial-baud"), serialState: $("serial-state"),
    faultEvery: $("fault-every"), dropEvery: $("drop-every"),
    faultRun: $("fault-run"), faultResult: $("fault-result"),
    meta: $("frame-meta"), hex: $("payload-hex"),
    length: $("payload-length"), count: $("inspect-count")
  };
  if (!ui.connect || typeof createMavlinkModule !== "function") return;
  let modulePromise = null, serialPort = null, reader = null, readTask = null;
  let inspected = 0;
  const messageNames = {0:"HEARTBEAT",4:"PING",32:"LOCAL_POSITION_NED",253:"STATUSTEXT"};
  const parser = () => modulePromise;
  function setSerialState(message) { ui.serialState.textContent = message; }
  function wasmCall(mod, name, types = [], values = []) {
    return mod.ccall(name, "number", types, values);
  }
  function resetParser(mod) { mod.ccall("mv_reset", "void", [], []); }
  function frameDetails(mod) {
    const id = wasmCall(mod,"mv_msgid"), seq = wasmCall(mod,"mv_seq");
    const sys = wasmCall(mod,"mv_sysid"), comp = wasmCall(mod,"mv_compid");
    const len = wasmCall(mod,"mv_payload_len"), ptr = wasmCall(mod,"mv_payload_ptr");
    const bytes = Array.from(mod.HEAPU8.slice(ptr, ptr + len));
    const view = new DataView(new Uint8Array(bytes).buffer);
    const fields = [];
    const add = (name, value) => fields.push([name, value]);
    if (id === 0 && len >= 9) {
      add("custom_mode", view.getUint32(0,true));
      add("type", bytes[4]); add("autopilot", bytes[5]);
      add("base_mode", bytes[6]); add("system_status", bytes[7]);
      add("mavlink_version", bytes[8]);
    } else if (id === 4 && len >= 14) {
      add("time_usec", view.getBigUint64(0,true).toString());
      add("seq", view.getUint32(8,true));
      add("target_system", bytes[12]); add("target_component", bytes[13]);
    } else if (id === 32 && len >= 28) {
      add("time_boot_ms", view.getUint32(0,true));
      for (const [name, offset] of [["x",4],["y",8],["z",12],["vx",16],["vy",20],["vz",24]]) add(name, view.getFloat32(offset,true).toFixed(4));
    }
    return {id,seq,sys,comp,len,bytes,fields};
  }
  function renderFrame(frame) {
    const entries = [
      ["Message", messageNames[frame.id] || "MSGID_"+frame.id],
      ["Message ID",frame.id],["Sequence",frame.seq],["System",frame.sys],
      ["Component",frame.comp],["Payload length",frame.len+" B"]
    ];
    for (const [k,v] of frame.fields) entries.push([k,v]);
    ui.meta.replaceChildren(...entries.map(([k,v]) => {
      const box=document.createElement("div"), dt=document.createElement("dt"), dd=document.createElement("dd");
      dt.textContent=k; dd.textContent=String(v); box.append(dt,dd); return box;
    }));
    ui.hex.textContent=frame.bytes.length ? frame.bytes.map(b=>b.toString(16).padStart(2,"0")).join(" ") : "(empty payload)";
    ui.length.textContent=frame.len+" B";
    ui.count.textContent=inspected.toLocaleString()+" frames inspected";
  }
  function feed(mod, byte) {
    if (wasmCall(mod,"mv_feed",["number"],[byte])) {
      inspected++;
      renderFrame(frameDetails(mod));
      return true;
    }
    return false;
  }
  async function getModule() {
    if (!modulePromise) modulePromise=createMavlinkModule();
    return modulePromise;
  }
  async function connectSerial() {
    if (!("serial" in navigator)) throw new Error("Web Serial is unavailable. Use a supported Chromium browser over HTTPS or localhost.");
    const mod=await getModule();
    serialPort=await navigator.serial.requestPort();
    await serialPort.open({baudRate:Number(ui.baud.value)});
    reader=serialPort.readable.getReader();
    resetParser(mod); inspected=0;
    ui.connect.disabled=true; ui.disconnect.disabled=false;
    setSerialState("Connected · receiving bytes · read-only");
    readTask=(async()=>{
      try {
        while(true) {
          const {value,done}=await reader.read();
          if(done) break;
          for(const byte of value) feed(mod,byte);
        }
      } catch(error) {
        if(error.name!=="AbortError") setSerialState("Serial read error: "+error.message);
      } finally {
        ui.connect.disabled=false; ui.disconnect.disabled=true;
        setSerialState("Disconnected");
      }
    })();
  }
  async function disconnectSerial() {
    try { if(reader) { await reader.cancel(); reader.releaseLock(); } } catch {}
    try { if(serialPort) await serialPort.close(); } catch {}
    reader=null; serialPort=null;
    if(readTask) await readTask;
  }
  async function runFaultTest() {
    ui.faultRun.disabled=true; ui.faultResult.textContent="Running clean and damaged replays…";
    try {
      const name=document.getElementById("trajectory").value;
      const response=await fetch(name);
      if(!response.ok) throw new Error("Could not load "+name+" ("+response.status+")");
      const original=new Uint8Array(await response.arrayBuffer());
      const damaged=original.slice();
      const flipEvery=Math.max(0,Math.min(100000,Number(ui.faultEvery.value)||0));
      const dropEvery=Math.max(0,Math.min(100000,Number(ui.dropEvery.value)||0));
      if(!flipEvery && !dropEvery) throw new Error("Set a corruption or drop interval greater than zero.");
      let flips=0,drops=0;
      if(flipEvery) for(let i=flipEvery-1;i<damaged.length;i+=flipEvery) { damaged[i]^=0x01; flips++; }
      let input=damaged;
      if(dropEvery) {
        const kept=[];
        for(let i=0;i<damaged.length;i++) { if((i+1)%dropEvery===0) { drops++; continue; } kept.push(damaged[i]); }
        input=Uint8Array.from(kept);
      }
      const cleanMod=await createMavlinkModule(), testMod=await createMavlinkModule();
      let cleanFrames=0,recovered=0;
      for(const b of original) if(wasmCall(cleanMod,"mv_feed",["number"],[b])) cleanFrames++;
      const start=performance.now();
      for(const b of input) if(wasmCall(testMod,"mv_feed",["number"],[b])) recovered++;
      const elapsed=performance.now()-start;
      const lost=Math.max(0,cleanFrames-recovered);
      ui.faultResult.textContent=`Clean: ${cleanFrames} frames · recovered: ${recovered} · not recovered: ${lost} · flipped bytes: ${flips} · dropped bytes: ${drops} · parse time: ${elapsed.toFixed(2)} ms`;
    } catch(error) { ui.faultResult.textContent="Test error: "+error.message; }
    finally { ui.faultRun.disabled=false; }
  }
  ui.connect.addEventListener("click",()=>connectSerial().catch(error=>setSerialState(error.message)));
  ui.disconnect.addEventListener("click",disconnectSerial);
  ui.faultRun.addEventListener("click",runFaultTest);
  window.addEventListener("beforeunload",()=>{ if(reader) reader.cancel(); if(serialPort) serialPort.close(); });
})();
