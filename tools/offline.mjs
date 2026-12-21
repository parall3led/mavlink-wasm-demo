// Inline the small, dependency-free lab modules for file:// use. The MAVLink
// parser glue and its WebAssembly binary are embedded too, so recordings
// import without fetching anything.
import { readFileSync, writeFileSync, mkdirSync } from "node:fs";
const read = name => readFileSync(new URL("../" + name, import.meta.url), "utf8");
const js = ["evaluation.mjs", "trajectory-lab/metrics.mjs", "trajectory-lab/model.mjs", "trajectory-lab/lab.mjs"]
  .map(name => read(name).replace(/^import .*;$/gm, "").replace(/^export /gm, ""))
  .join("\n");
const wasm = readFileSync(new URL("../mavlink_wasm.wasm", import.meta.url)).toString("base64");
const parser = `<script>window.MAVLINK_WASM_BASE64=${JSON.stringify(wasm)};</script>\n` +
  "<script>\n" + read("mavlink_wasm.js").replaceAll("</script", "<\\/script") + "\n</script>\n";
const html = read("trajectory-lab/index.html")
  .replace('<link rel="stylesheet" href="lab.css">', () => "<style>" + read("trajectory-lab/lab.css") + "</style>")
  .replace('<script type="module" src="lab.mjs"></script>', () => parser + '<script type="module">\n' + js + "\n</script>");
mkdirSync("build", { recursive: true });
writeFileSync("build/trajectory-lab.html", html);
