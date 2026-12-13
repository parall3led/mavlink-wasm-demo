import assert from "node:assert/strict";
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
  const urlPath = new URL(req.url, url).pathname;
  const file = path.join(root, urlPath === "/" ? "index.html" : urlPath);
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

let browser;
try {
  browser = await chromium.launch();
  const page = await browser.newPage({ viewport: { width: 1280, height: 900 } });
  page.setDefaultTimeout(10000);
  const errors = [];
  page.on("pageerror", error => errors.push(error.message));
  page.on("console", message => {
    if (message.type() === "error") errors.push(message.text());
  });
  page.on("response", response => {
    if (response.status() >= 400) errors.push(response.url());
  });
  page.on("requestfailed", request => errors.push(request.url()));

  await page.goto(url);
  const play = page.locator("#play");
  const waitForPlayback = () => page.waitForFunction(() =>
    document.querySelector("#play").getAttribute("aria-pressed") === "true" &&
    document.querySelector("#msgs .pos") &&
    Number(document.querySelector("#n-ok").textContent) > 0);
  await waitForPlayback();
  const start = Number(await page.textContent("#n-bytes"));
  await page.waitForFunction(n => Number(document.querySelector("#n-bytes").textContent) > n, start);
  await play.click();
  assert.equal(await play.getAttribute("aria-pressed"), "false");
  await page.click("#reset");
  assert.equal(await page.textContent("#n-frames"), "0");
  assert.equal(await page.locator("#msgs li").count(), 0);

  for (const profile of ["waypoints", "hover"]) {
    await page.selectOption("#trajectory", `stream_${profile}.bin`);
    await waitForPlayback();
  }

  await page.setInputFiles("#local-file", { name: "empty.bin", mimeType: "application/octet-stream", buffer: Buffer.alloc(0) });
  await page.getByText("The stream is empty.").waitFor();
  assert.ok(await play.isDisabled());
  await page.setInputFiles("#local-file", path.join(root, "stream_figure8.bin"));
  await waitForPlayback();
  assert.equal(await page.textContent("#status"), "stream_figure8.bin");
  await page.click(".evaluation summary");
  const reference = Buffer.from("0 0 0 0 0 0 0 1\n1 1 0 0 0 0 0 1\n");
  for (const name of ["estimate", "truth"]) {
    await page.setInputFiles(`input[name=${name}]`, {
      name: name + ".tum", mimeType: "text/plain", buffer: reference,
    });
  }
  await page.click("#evaluation button");
  await page.waitForSelector("#comparison:visible");
  assert.match(await page.textContent("#metrics"), /RMSE 0.0000 m.*2\/2 matched/);
  const download = page.waitForEvent("download");
  await page.click("#download-report");
  const report = JSON.parse(await readFile(await (await download).path(), "utf8"));
  assert.equal(report.inputs.estimate.sha256, report.inputs.reference.sha256);
  assert.equal(report.rmse, 0);
  await page.fill("input[name=offset]", "10");
  await page.click("#evaluation button");
  await page.getByText(/Insufficient overlap/).waitFor();
  assert.ok(await page.isHidden("#download-report"));
  assert.deepEqual(errors, []);
  console.log("Playback, controls, profiles, and local file recovery passed");
} finally {
  await browser?.close();
  server.close();
}
