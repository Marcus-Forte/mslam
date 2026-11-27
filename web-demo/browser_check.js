// Headless check of the streaming demo (web-demo/run.sh serves it). Needs playwright-core and a
// Chromium; in the dev container: `npm install playwright-core@1` in a scratch directory, then
//   node browser_check.js http://host.docker.internal:8080 <screenshot dir>
// Checks: step advances one scan, play/pause stop the replay, reset returns to scan 0, the whole
// recording at max speed reaches the last scan with the expected final pose (the node and the
// browser replay of the same chunks), and no console error or warning is logged.
const { chromium } = require("playwright-core");

// Final pose of living_room_garden from the quantized chunks (node replay of the manifest).
const EXPECTED_POSE = [0.042952313, -0.000577927, 0.001069972, -0.003671951, 0.002157509, 0.487196007];
const POSE_TOLERANCE = 1e-6;

const base = process.argv[2] || "http://localhost:8080";
const shots = process.argv[3];
const failures = [];
const check = (ok, what) => { console.log(`${ok ? "ok  " : "FAIL"} ${what}`); if (!ok) failures.push(what); };

(async () => {
  const browser = await chromium.launch({
    executablePath: process.env.CHROMIUM || "/usr/bin/chromium",
    args: ["--no-sandbox", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"],
  });
  const problems = [];
  const watch = (page) => {
    page.on("console", (m) => { if (m.type() === "error" || m.type() === "warning") problems.push(`${m.type()}: ${m.text()}`); });
    page.on("pageerror", (e) => problems.push(`pageerror: ${e.message}`));
  };
  const demoState = (page) => page.evaluate(() => window.mslamDemo);

  const page = await browser.newPage({ viewport: { width: 1280, height: 800 } });
  watch(page);
  await page.goto(`${base}/demo.html?recording=living_room_garden`);
  await page.waitForFunction(() => document.getElementById("play") && !document.getElementById("play").disabled, null, { timeout: 120000 });

  await page.click("#step");
  await page.waitForFunction(() => window.mslamDemo.scansDone === 1, null, { timeout: 120000 });
  check((await demoState(page)).scansDone === 1, "step processes one scan");

  await page.selectOption("#speed", "4");
  await page.click("#play");
  await page.waitForTimeout(2000);
  await page.click("#pause");
  await page.waitForTimeout(300);
  const paused = await demoState(page);
  await page.waitForTimeout(700);
  const stillPaused = await demoState(page);
  check(paused.scansDone > 1 && paused.simS > 1, `play at 4x advances the replay (scan ${paused.scansDone}, ${paused.simS.toFixed(2)} s)`);
  check(stillPaused.scansDone === paused.scansDone, "pause stops the replay");

  await page.click("#reset");
  await page.waitForTimeout(300);
  check((await demoState(page)).scansDone === 0, "reset returns to scan 0");
  if (shots) await page.screenshot({ path: `${shots}/browser-check-stepped.png` });

  const fresh = await browser.newPage({ viewport: { width: 1280, height: 800 } });
  watch(fresh);
  await fresh.goto(`${base}/demo.html?recording=living_room_garden&autoplay=max`);
  const started = Date.now();
  await fresh.waitForFunction(() => window.mslamDemo && (window.mslamDemo.finished || window.mslamDemo.errors.length > 0), null, { timeout: 900000, polling: 250 });
  const final = await demoState(fresh);
  console.log(`max speed: ${final.scansDone} scans in ${((Date.now() - started) / 1000).toFixed(1)} s (page time after load)`);
  check(final.finished && final.scansDone === final.scansTotal, `max speed replays all ${final.scansTotal} scans`);
  check(final.pose !== null && final.pose.every((v, i) => Math.abs(v - EXPECTED_POSE[i]) < POSE_TOLERANCE),
    `final pose matches the node replay of the chunks (${final.pose ? final.pose.map((v) => v.toFixed(9)).join(" ") : "none"})`);
  console.log("overlay:\n" + (await fresh.evaluate(() => document.getElementById("stats").innerText)));
  if (shots) await fresh.screenshot({ path: `${shots}/browser-check-final.png` });

  check(problems.length === 0, `no console errors or warnings (${problems.length})`);
  for (const p of problems) console.log("   " + p);
  await browser.close();
  if (failures.length > 0) {
    console.log(`${failures.length} check(s) failed`);
    process.exit(1);
  }
  console.log("all checks passed");
})().catch((e) => { console.error(e); process.exit(1); });
