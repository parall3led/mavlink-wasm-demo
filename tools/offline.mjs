// Inline the small, dependency-free lab modules for file:// use. The MAVLink
// parser glue and its WebAssembly binary are embedded too, so recordings
// import without fetching anything.
import { readFileSync, writeFileSync, mkdirSync } from "node:fs";
const read = name => readFileSync(new URL("../" + name, import.meta.url), "utf8");
const js = ["evaluation.mjs", "openvins.mjs", "trajectory-lab/metrics.mjs", "trajectory-lab/model.mjs", "trajectory-lab/lab.mjs"]
  .map(name => read(name).replace(/^import\b[^;]*;/gm, "").replace(/^export /gm, ""))
  .join("\n");
const embed = name => {
  const binary = readFileSync(new URL(`../${name}_wasm.wasm`, import.meta.url)).toString("base64");
  return `<script>window.${name.toUpperCase()}_WASM_BASE64=${JSON.stringify(binary)};</script>\n` +
    "<script>\n" + read(`${name}_wasm.js`).replaceAll("</script", "<\\/script") + "\n</script>\n";
};
const parser = embed("mavlink") + embed("eskf");
const html = read("trajectory-lab/index.html")
  .replace('<link rel="stylesheet" href="lab.css">', () => "<style>" + read("trajectory-lab/lab.css") + "</style>")
  .replace('<script type="module" src="lab.mjs"></script>', () => parser + '<script type="module">\n' + js + "\n</script>");
mkdirSync("build", { recursive: true });
writeFileSync("build/trajectory-lab.html", html);
