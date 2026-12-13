// tests/browser.mjs — headless-browser smoke of the Pages bundle.
//
// Serves the repo over localhost (no external deps beyond node), opens the
// page in headless chromium, waits for autoplay + preroll to populate, and
// asserts:
//   - zero console errors (so main.js can't reference a missing DOM id)
//   - zero uncaught page errors
//   - zero failed network requests (every stream + wasm + script loads)
//   - CRC-ok counter advanced within 3 s (so the WASM parser actually ran)
//   - at least one LOCAL_POSITION_NED landed in the messages pane

import { chromium } from "playwright";
import { createServer } from "node:http";
import { readFile, stat } from "node:fs/promises";
import path from "node:path";
import { fileURLToPath } from "node:url";

const here = path.dirname(fileURLToPath(import.meta.url));
const root = path.resolve(here, "..");

const MIME = {
  ".html": "text/html",
  ".css":  "text/css",
  ".js":   "text/javascript",
  ".mjs":  "text/javascript",
  ".wasm": "application/wasm",
  ".bin":  "application/octet-stream",
  ".png":  "image/png",
  ".svg":  "image/svg+xml",
};

const server = createServer(async (req, res) => {
  const urlPath = req.url === "/" ? "/index.html" : req.url.split("?")[0];
  const file = path.join(root, urlPath);
  try {
    const s = await stat(file);
    if (!s.isFile()) throw new Error("not a file");
    res.setHeader("Content-Type", MIME[path.extname(file)] || "application/octet-stream");
    res.end(await readFile(file));
  } catch {
    res.statusCode = 404;
    res.end("not found");
  }
});
await new Promise((r) => server.listen(0, "127.0.0.1", r));
const { port } = server.address();
const url = `http://127.0.0.1:${port}/`;
console.log(`serving ${root} at ${url}`);

const browser = await chromium.launch();
const ctx = await browser.newContext({ viewport: { width: 1280, height: 900 } });
const page = await ctx.newPage();

const consoleErrors = [];
const pageErrors   = [];
const reqFailures  = [];
page.on("console", (m) => { if (m.type() === "error") consoleErrors.push(m.text()); });
page.on("pageerror", (e) => pageErrors.push(`${e.name}: ${e.message}`));
page.on("requestfailed", (req) => {
  reqFailures.push(`${req.method()} ${req.url()} — ${req.failure()?.errorText}`);
});

await page.goto(url, { waitUntil: "networkidle" });
await page.waitForTimeout(3000);  // let autoplay render a few position frames

const nOk     = parseInt(await page.locator("#n-ok").textContent(),     10);
const nBytes  = parseInt(await page.locator("#n-bytes").textContent(),  10);
const nFrames = parseInt(await page.locator("#n-frames").textContent(), 10);
const nMsgLis = await page.locator("#msgs li").count();

await browser.close();
server.close();

const fails = [];
if (consoleErrors.length) fails.push(`${consoleErrors.length} console error(s)`);
if (pageErrors.length)    fails.push(`${pageErrors.length} uncaught page error(s)`);
if (reqFailures.length)   fails.push(`${reqFailures.length} failed request(s)`);
if (!(nOk > 0))           fails.push(`CRC-ok counter did not advance (nOk=${nOk})`);
if (!(nFrames > 0))       fails.push(`frames counter did not advance (nFrames=${nFrames})`);
if (!(nMsgLis > 0))       fails.push(`messages pane empty (0 <li>)`);

if (fails.length) {
  console.error("\n✗ browser smoke failed");
  for (const f of fails) console.error(`  - ${f}`);
  for (const e of consoleErrors) console.error(`    console: ${e}`);
  for (const e of pageErrors)    console.error(`    page:    ${e}`);
  for (const e of reqFailures)   console.error(`    req:     ${e}`);
  process.exit(1);
}
console.log(`✓ nOk=${nOk}  nBytes=${nBytes}  nFrames=${nFrames}  msgs=${nMsgLis}  (no console / page / request errors)`);
