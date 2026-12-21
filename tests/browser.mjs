import assert from "node:assert/strict";
import { chromium } from "playwright";
import { createServer } from "node:http";
import { readFile, stat } from "node:fs/promises";
import path from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";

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
  const urlPath = new URL(req.url, "http://127.0.0.1").pathname;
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
await new Promise((resolve, reject) => {
  server.once("error", reject);
  server.listen(0, "127.0.0.1", resolve);
});
const url = `http://127.0.0.1:${server.address().port}/`;
console.log(`serving ${root} at ${url}`);

let browser;
try {
  // CHROME_PATH runs the suite against an installed Chrome instead of the Playwright download.
  browser = await chromium.launch(process.env.CHROME_PATH ? { executablePath: process.env.CHROME_PATH } : {});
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
  await page.goto(url + "trajectory-lab/index.html");
  await page.waitForSelector("#stats #rmse:not(:empty)");
  const preset = name => page.locator(".effect button").filter({hasText: name}).click();
  await preset("Clock offset");
  await page.waitForSelector("#suggestion:not([hidden])");
  await page.click("#apply-offset");
  assert.ok(Math.abs(Number(await page.inputValue("#clock"))) <= 10, "the suggestion undoes the 400 ms shift");
  assert.ok(parseFloat(await page.textContent("#rmse")) < 0.02);
  await preset("Scale error");
  await page.selectOption("#alignment", "se3");
  assert.ok(parseFloat(await page.textContent("#rmse")) > 0.1, "a rigid fit cannot remove scale");
  await page.selectOption("#alignment", "sim3");
  assert.equal(await page.textContent("#rmse"), "0.000 m");
  assert.match(await page.textContent("#note"), /Fitted scale 0\.9259\./);
  await preset("Vision outage");
  assert.ok(parseFloat(await page.textContent("#rmse")) > 0.1);
  assert.match(await page.textContent("#imu-hold"), /^95% within 10 cm for 1\.5 s · 1 m for 4\.1 s$/);
  assert.match(await page.textContent("#note"), /closed-form law puts 95% of outcomes within 1\.62\d m/);
  await page.setInputFiles("#imu-file", {name: "imu.yaml", mimeType: "text/yaml", buffer: Buffer.from(
    "accelerometer_noise_density: 2e-3\naccelerometer_random_walk: 3e-5\ngyroscope_noise_density: 2e-4\ngyroscope_random_walk: 2e-6\n")});
  await page.getByText("imu.yaml").waitFor();
  assert.ok(parseFloat(await page.textContent("#rmse")) < 0.05, "a better IMU drifts less");
  await preset("Dropped samples");
  assert.equal(await page.textContent("#rmse"), "0.000 m");
  assert.notEqual(await page.textContent("#kept"), "100.0%");
  await preset("Yaw misalignment");
  assert.ok(parseFloat(await page.textContent("#rmse")) > 0);
  await page.selectOption("#alignment", "yaw");
  assert.equal(await page.textContent("#rmse"), "0.000 m");
  assert.equal(await page.textContent("#rotation"), "0.00 ° RMS");
  await page.selectOption("#window", "5");
  assert.equal(await page.textContent("#rmse"), "0.000 m");
  assert.match(await page.textContent("#note"), /held-out poses scored/);
  await preset("Claimed uncertainty");
  await page.waitForFunction(() => /seeds/.test(document.querySelector("#interval").textContent));
  assert.ok(parseFloat(await page.textContent("#nees")) > 20, "4 cm claimed against 12 cm noise is overconfident");
  assert.ok(await page.isVisible("#inside"));
  await page.click("#play");
  await page.waitForSelector('[aria-label="Pause"]');
  await page.click("#play");
  await page.selectOption("#plane", "XZ");
  await page.click("#load");
  await page.click("#run-filter");
  await page.locator("#meta", {hasText: "error-state Kalman filter"}).waitFor();
  const nees = parseFloat(await page.textContent("#nees"));
  assert.ok(nees > 2 && nees < 6, `filter NEES ${nees}`);
  const seeds = parseFloat((await page.textContent("#efficiency-runs")).split(":")[1]);
  assert.ok(seeds > 0.8 && seeds < 1.25, `16-seed Cramér–Rao efficiency ${seeds}`);
  await page.click("#load");
  await page.fill("#f-tuning", "0.25");
  await page.click("#run-filter");
  await page.locator("#meta", {hasText: "assumes 0.25× IMU noise"}).waitFor();
  const greedy = parseFloat(await page.textContent("#nees"));
  // The lab still holds the quiet IMU YAML loaded above, so fixes dominate and the gap is smaller.
  assert.ok(greedy > 1.3 * nees, `an overconfident filter: ${greedy} vs ${nees}`);
  await page.click("#load");
  await page.setInputFiles("#ref", {
    name: "sample.csv", mimeType: "text/csv",
    buffer: Buffer.from("timestamp,x,y,z\n0,0,0,0\n0.05,1,0,0\n0.1,2,0,0\n"),
  });
  await page.click("#files .primary");
  await page.getByText("sample.csv").waitFor();
  const exported = page.waitForEvent("download");
  await page.click("#export");
  const lab = JSON.parse(await readFile(await (await exported).path(), "utf8"));
  assert.equal(lab.model, "trajectory-lab/1");
  assert.equal(lab.matched, 3);
  assert.ok(await page.isHidden("#rotation"));
  assert.match(await page.textContent("#gap"), /^2\.000 m/);
  const odometry = path.join(root, "tests/fixtures/odometry_pymavlink.bin");
  const importOdometry = async () => {
    await page.click("#load");
    await page.setInputFiles("#ref", odometry);
    await page.click("#files .primary");
    await page.getByText(/ODOMETRY, 1 failed poses excluded/).waitFor();
    assert.equal(await page.textContent("#segments"), "2");
    assert.equal(await page.textContent("#rotation"), "0.00 ° RMS");
  };
  await importOdometry();
  // The replay's stdout, as recorded: poses, standard deviations and zero-velocity updates.
  const importResults = async () => {
    await page.click("#load");
    await page.setInputFiles("#ref", path.join(root, "tests/fixtures/openvins_results.ovvr"));
    await page.click("#files .primary");
    await page.getByText(/OpenVINS results · zero-velocity \d+\.\d s/).waitFor();
    assert.match(await page.textContent("#gap"), /^\d+\.\d{3} m/);
  };
  await importResults();
  await page.setViewportSize({width: 390, height: 844});
  await page.goto(pathToFileURL(path.join(root, "build/trajectory-lab.html")).href);
  await page.waitForSelector("#rmse:not(:empty)");
  await preset("Sensor noise");
  await importOdometry();
  await importResults();
  await page.click("#load");
  await page.click("#run-filter");
  await page.locator("#meta", {hasText: "error-state Kalman filter"}).waitFor();
  assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
  assert.deepEqual(errors, []);
  console.log("Playback, controls, profiles, and local file recovery passed");
} finally {
  await browser?.close();
  server.close();
}
