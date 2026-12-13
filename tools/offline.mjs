// Inline the small, dependency-free lab modules for file:// use.
import { readFileSync, writeFileSync, mkdirSync } from "node:fs";
const read = name => readFileSync(new URL("../" + name, import.meta.url), "utf8");
const js = ["evaluation.mjs", "trajectory-lab/model.mjs", "trajectory-lab/lab.mjs"]
  .map(name => read(name).replace(/^import .*;$/gm, "").replace(/^export /gm, ""))
  .join("\n");
const html = read("trajectory-lab/index.html")
  .replace('<link rel="stylesheet" href="lab.css">', () => "<style>" + read("trajectory-lab/lab.css") + "</style>")
  .replace('<script type="module" src="lab.mjs"></script>', () => '<script type="module">\n' + js + "\n</script>");
mkdirSync("build", { recursive: true });
writeFileSync("build/trajectory-lab.html", html);
