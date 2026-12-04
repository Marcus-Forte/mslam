// Headless check of the streaming demo (web-demo/run.sh serves it). Needs playwright-core and a
// Chromium; in the dev container: `npm install playwright-core@1` in a scratch directory, then
//   node browser_check.js http://host.docker.internal:8080 <screenshot dir> [node-reference.json]
// Checks, on living_room_garden: step advances one scan; play at 4x advances; pause stops; reset returns to
// scan 0; the whole recording at max speed reaches the last scan with the expected final pose. On
// neighboorhood: loads, plays at 1x for a while, runs at max to the end and reports the time and the
// final map pose (against the node replay of the same chunks, when the reference file is given, and
// against the native replay). Follow modes: switching never moves the sensor on screen or the camera;
// following keeps the sensor where it was anchored. WASD moves the camera; keys typed into the dropdown
// do not. Speeds below real time: sim time advances at the speed times wall time, and the lookahead keeps the
// buffer and the downloads bounded. The default follow mode (Position + yaw) starts on load, with the camera
// behind and above the sensor. No console error or warning anywhere.
const fs = require("fs");
const { chromium } = require("playwright-core");

const LIVING_FINAL = [0.042952313, -0.000577927, 0.001069972, -0.003671951, 0.002157509, 0.487196007];
// Native replay of the same 2 mm chunks with pose graph (wasm/replay.cc, the web config): map frame.
const NEIGHBOR_NATIVE_MAP = [-0.281880660, 0.839457862, -0.145943188, 0.069684151, 0.140787590, 1.267686392];
const POSE_TOLERANCE = 1e-6;

const base = process.argv[2] || "http://localhost:8080";
const shots = process.argv[3];
const nodeReference = process.argv[4] ? JSON.parse(fs.readFileSync(process.argv[4], "utf8")) : null;
const failures = [];
const check = (ok, what) => { console.log(`${ok ? "ok  " : "FAIL"} ${what}`); if (!ok) failures.push(what); };
const near = (a, b, eps) => a && b && a.length === b.length && a.every((v, i) => Math.abs(v - b[i]) <= eps);
const fmt = (v) => (v ? v.map((x) => x.toFixed(9)).join(" ") : "none");

(async () => {
  const browser = await chromium.launch({
    executablePath: process.env.CHROMIUM || "/usr/bin/chromium",
    args: ["--no-sandbox", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"],
  });
  const problems = [];
  const watch = (page) => {
    page.on("console", (m) => {
      // Chrome's GL driver notes on a headless Mac ("GPU stall due to ReadPixels"): the same on the build
      // before the speed and follow changes, so they are not the demo's. Everything else counts.
      if (m.text().includes("GL Driver Message")) return;
      if (m.type() === "error" || m.type() === "warning") problems.push(`${m.type()}: ${m.text()}`);
    });
    page.on("pageerror", (e) => problems.push(`pageerror: ${e.message}`));
  };
  const state = (page) => page.evaluate(() => window.mslamDemo);
  const overlay = (page) => page.evaluate(() => document.getElementById("stats").innerText);
  const loaded = (page) => page.waitForFunction(() => window.mslamDemo && !document.getElementById("play").disabled, null, { timeout: 300000 });

  // ---- living_room_garden: step, play, pause, reset, max ----
  const page = await browser.newPage({ viewport: { width: 1280, height: 800 } });
  watch(page);
  await page.goto(`${base}/demo.html?recording=living_room_garden`);
  await loaded(page);
  await page.click("#step");
  await page.waitForFunction(() => window.mslamDemo.scansDone === 1, null, { timeout: 120000 });
  check((await state(page)).scansDone === 1, "step processes one scan");
  // Default follow: Position + yaw from the first pose, the camera 3 m behind and 1.5 m above the sensor.
  const first = await state(page);
  const cam = first.camera;
  const sensorAt = first.sensorOnScreen;
  const behind = Math.hypot(cam[0] - sensorAt[0], cam[1] - sensorAt[1]);
  check(first.follow === "position-yaw" && (await page.inputValue("#follow")) === "position-yaw",
    `default follow on load is Position + yaw (${first.follow})`);
  check(Math.abs(behind - 3) < 0.05 && Math.abs(cam[2] - sensorAt[2] - 1.5) < 0.05,
    `camera starts behind and above the sensor (${behind.toFixed(2)} m horizontal, ${(cam[2] - sensorAt[2]).toFixed(2)} m up)`);
  if (shots) await page.screenshot({ path: `${shots}/browser-check-default-follow.png` });
  await page.selectOption("#speed", "4");
  await page.click("#play");
  await page.waitForTimeout(2000);
  await page.click("#pause");
  await page.waitForTimeout(300);
  const paused = await state(page);
  await page.waitForTimeout(700);
  const stillPaused = await state(page);
  check(paused.scansDone > 1 && paused.simS > 1, `play at 4x advances the replay (scan ${paused.scansDone}, ${paused.simS.toFixed(2)} s)`);
  check(stillPaused.scansDone === paused.scansDone, "pause stops the replay");
  await page.click("#reset");
  await page.waitForTimeout(300);
  check((await state(page)).scansDone === 0, "reset returns to scan 0");
  check((await page.inputValue("#follow")) === "position-yaw", "reset restores the default follow in the dropdown");
  if (shots) await page.screenshot({ path: `${shots}/browser-check-stepped.png` });

  // ---- speeds below real time: sim time follows wall time times the speed; the buffer stays bounded ----
  for (const speed of ["0.25", "0.5"]) {
    await page.selectOption("#speed", speed);
    await page.click("#play");
    await page.waitForTimeout(500);
    const clock = () => page.evaluate(() => ({ simS: window.mslamDemo.simS, ms: performance.now(), buffered: window.mslamDemo.bufferedS }));
    const a = await clock();
    await page.waitForTimeout(4000);
    const b = await clock();
    await page.click("#pause");
    const rate = (b.simS - a.simS) / ((b.ms - a.ms) / 1000);
    const downloaded = (await state(page)).downloadedBytes;
    console.log(`${speed}x: sim ${a.simS.toFixed(3)} -> ${b.simS.toFixed(3)} s in ${((b.ms - a.ms) / 1000).toFixed(2)} s wall, ` +
      `rate ${rate.toFixed(4)}, buffered ${b.buffered.toFixed(2)} s, downloaded ${(downloaded / 1e6).toFixed(2)} MB`);
    check(Math.abs(rate - Number(speed)) < 0.03 * Number(speed), `${speed}x advances sim time at ${speed} of wall time (measured ${rate.toFixed(4)})`);
    check(b.buffered < 16, `${speed}x keeps the buffer bounded (${b.buffered.toFixed(1)} s ahead of the replay)`);
    // The 10 s lookahead needs the chunks up to about 11 s of replay: 3 of the 11 chunks (about 10 MB).
    check(downloaded < 12e6, `${speed}x downloads only the chunks in the lookahead (${(downloaded / 1e6).toFixed(2)} MB of 36 MB)`);
    await page.click("#reset");
    await page.waitForTimeout(200);
  }

  // ---- follow modes and WASD on living_room_garden (paused, so the sensor is still) ----
  await page.selectOption("#speed", "1");
  await page.click("#play");
  await page.waitForFunction(() => window.mslamDemo.scansDone >= 40, null, { timeout: 120000 });
  await page.click("#pause");
  await page.waitForTimeout(300);
  const anchorState = await state(page);
  let previous = anchorState;
  for (const mode of ["position", "position-yaw", "full", "off"]) {
    await page.selectOption("#follow", mode);
    await page.waitForTimeout(200);
    const after = await state(page);
    check(near(after.sensorOnScreen, previous.sensorOnScreen, 1e-6) && near(after.camera, previous.camera, 1e-9) &&
      near(after.target, previous.target, 1e-9), `switching to "${mode}" does not move the sensor or the camera`);
    previous = after;
  }
  for (const mode of ["position", "position-yaw", "full"]) {
    await page.selectOption("#follow", mode);
    await page.waitForTimeout(200);
    const anchored = await state(page);
    await page.click("#play");
    await page.waitForFunction(() => window.mslamDemo.scansDone >= 80, null, { timeout: 120000 });
    await page.click("#pause");
    await page.waitForTimeout(300);
    const moved = await state(page);
    check(near(moved.sensorOnScreen, anchored.sensorOnScreen, 1e-4),
      `following "${mode}" keeps the sensor where it was anchored (sensor ${moved.pose.slice(0, 3).map((v) => v.toFixed(3)).join(" ")})`);
  }
  await page.selectOption("#follow", "off");
  // WASD: forward moves the camera, and the orbit centre moves with it when not following.
  const before = await state(page);
  await page.mouse.move(640, 400);
  await page.keyboard.down("KeyW");
  await page.waitForTimeout(600);
  await page.keyboard.up("KeyW");
  await page.waitForTimeout(200);
  const flown = await state(page);
  const distance = Math.hypot(...flown.camera.map((v, i) => v - before.camera[i]));
  check(distance > 0.05, `W moves the camera (${distance.toFixed(2)} m in 0.6 s)`);
  // Focus in a dropdown: the same key does not fly.
  await page.focus("#speed");
  const beforeKeys = await state(page);
  await page.keyboard.down("KeyW");
  await page.waitForTimeout(400);
  await page.keyboard.up("KeyW");
  const afterKeys = await state(page);
  check(near(afterKeys.camera, beforeKeys.camera, 1e-9), "keys are ignored while a dropdown has focus");
  if (shots) await page.screenshot({ path: `${shots}/browser-check-follow.png` });

  await page.click("#reset");
  await page.selectOption("#speed", "max");
  await page.click("#play");
  await page.waitForFunction(() => window.mslamDemo.finished || window.mslamDemo.errors.length > 0, null, { timeout: 900000, polling: 250 });
  const final = await state(page);
  check(final.finished && final.scansDone === final.scansTotal, `living_room_garden at max replays all ${final.scansTotal} scans`);
  check(near(final.pose, LIVING_FINAL, POSE_TOLERANCE), `living final pose matches the node replay of the chunks (${fmt(final.pose)})`);
  await page.close();

  // ---- neighboorhood: 1x for a while, then max to the end ----
  const nb = await browser.newPage({ viewport: { width: 1280, height: 800 } });
  watch(nb);
  await nb.goto(`${base}/demo.html?recording=neighboorhood`);
  await loaded(nb);
  check((await state(nb)).scansTotal === 5954, "neighboorhood loads (5954 scans)");
  await nb.click("#step");
  await nb.waitForFunction(() => window.mslamDemo.scansDone === 1, null, { timeout: 120000 });
  check((await state(nb)).follow === "position-yaw", "neighboorhood starts in Position + yaw");
  if (shots) await nb.screenshot({ path: `${shots}/browser-check-neighboorhood-first.png` });
  await nb.click("#reset");
  await nb.waitForTimeout(300);
  await nb.selectOption("#speed", "1");
  await nb.click("#play");
  const playStart = Date.now();
  await nb.waitForTimeout(30000);
  await nb.click("#pause");
  const realtime = await state(nb);
  const wall = (Date.now() - playStart) / 1000;
  console.log(`1x: ${realtime.scansDone} scans, sim ${realtime.simS.toFixed(1)} s in ${wall.toFixed(1)} s wall`);
  console.log("overlay at 1x:\n" + (await overlay(nb)));
  check(realtime.simS > 0.8 * wall && realtime.scansDone > 0, "neighboorhood plays at 1x for 30 s (keeps up with real time)");
  if (shots) await nb.screenshot({ path: `${shots}/browser-check-neighboorhood-1x.png` });
  await nb.click("#reset");
  await nb.selectOption("#speed", "max");
  const maxStart = Date.now();
  await nb.click("#play");
  await nb.waitForFunction(() => window.mslamDemo.finished || window.mslamDemo.errors.length > 0, null, { timeout: 1800000, polling: 500 });
  const maxSeconds = (Date.now() - maxStart) / 1000;
  const nbFinal = await state(nb);
  console.log(`max speed: ${nbFinal.scansDone} scans in ${maxSeconds.toFixed(1)} s, map ${nbFinal.mapPoints} points`);
  // Memory at the end of the run: the page's JS heap (CDP), the SLAM's wasm heap is in the overlay.
  const jsHeap = await nb.evaluate(() => (performance.memory ? performance.memory.usedJSHeapSize : null));
  console.log(`page JS heap used: ${jsHeap === null ? "not reported" : (jsHeap / 1e6).toFixed(0) + " MB"}`);
  check(nbFinal.finished && nbFinal.scansDone === nbFinal.scansTotal, "neighboorhood at max replays all scans");
  console.log("overlay at the end:\n" + (await overlay(nb)));
  console.log(`final map pose (browser): ${fmt(nbFinal.pose)}`);
  console.log(`  native replay of the same chunks: ${fmt(NEIGHBOR_NATIVE_MAP)}`);
  if (nodeReference) console.log(`  node replay of the same chunks:   ${fmt(nodeReference)}`);
  const native = nbFinal.pose && NEIGHBOR_NATIVE_MAP.map((v, i) => Math.abs(v - nbFinal.pose[i]));
  console.log(`  browser minus native (abs): ${native ? native.map((v) => v.toExponential(2)).join(" ") : "none"}`);
  check(nbFinal.pose !== null && Math.hypot(nbFinal.pose[0] + 0.2853, nbFinal.pose[1] - 0.8364, nbFinal.pose[2] + 0.1534) < 0.02,
    "neighboorhood map pose is within 2 cm of the float reference position");
  if (nodeReference) check(near(nbFinal.pose, nodeReference, POSE_TOLERANCE), "neighboorhood browser pose equals the node replay");
  if (shots) await nb.screenshot({ path: `${shots}/browser-check-neighboorhood-final.png` });

  check(problems.length === 0, `no console errors or warnings (${problems.length})`);
  for (const p of problems) console.log("   " + p);
  await browser.close();
  if (failures.length > 0) {
    console.log(`${failures.length} check(s) failed`);
    process.exit(1);
  }
  console.log("all checks passed");
})().catch((e) => { console.error(e); process.exit(1); });
