// Headless check of the streaming demo (web-demo/run.sh serves it). Needs playwright-core and a
// Chromium; in the dev container: `npm install playwright-core@1` in a scratch directory, then
//   node browser_check.js http://host.docker.internal:8080 <screenshot dir> [node-reference.json]
// Checks, on full-house: step advances one scan; play at 4x advances; pause stops; reset returns to
// scan 0; the whole recording at max speed reaches the last scan with the expected final pose. On
// neighboorhood: loads, plays at 1x for a while, runs at max to the end and reports the time and the
// final map pose (against the node replay of the same chunks, when the reference file is given, and
// against the native replay). Follow modes: switching never moves the sensor on screen or the camera;
// following keeps the sensor where it was anchored. WASD moves the camera; keys typed into the dropdown
// do not. Speeds below real time: sim time advances at the speed times wall time, and the lookahead keeps the
// buffer and the downloads bounded. The default follow mode (Position) starts on load, with the camera
// behind and above the sensor (the spot is per recording, in recordings.json). No console error or warning anywhere.
// Layout (phone and desktop, the first section; `CHECK=layout` runs only it, in about a minute; `CHECK=legacy` skips it): at 375x812 with
// touch emulation the settings panel starts collapsed, Play works from the collapsed bar, expanding shows every
// control, the stats are one line that opens on a tap, the touch hint is shown, one finger orbits and two
// fingers pinch and pan without scrolling or zooming the page; at 1280x800 the panel starts expanded and the
// full stats show; the toggle works from the keyboard and is remembered; the status chip, the stats and the
// panel never overlap, at widths from 320 to 1280 px.
const fs = require("fs");
const path = require("path");
const { chromium } = require("playwright-core");

// Map pose at the end of full-house (pose graph, the site's configuration) from the node replay of the same chunks:
//   node mslam_replay.js config/full-house.jsonc data/full-house/manifest.json
const HOUSE_FINAL = [0.011766002, 0.011622059, -0.000157906, 0.000897712, -0.002215343, 0.043450838];
const HOUSE_SCANS = 2219;
// Native replay of the same 2 mm chunks with pose graph (wasm/replay.cc, the web config): map frame.
const NEIGHBOR_NATIVE_MAP = [-0.281880660, 0.839457862, -0.145943188, 0.069684151, 0.140787590, 1.267686392];
const POSE_TOLERANCE = 1e-6;

// Python's colours for reflectivity 0..255 (client/points.py intensity_to_colors): a fixture of the viewer's tests.
const FIXTURE_DIR = process.env.FIXTURE_DIR || path.join(__dirname, "..", "viewer", "src", "demo");
const PYTHON_FULL = JSON.parse(fs.readFileSync(path.join(FIXTURE_DIR, "fixtures", "python_reflectivity_full.json"), "utf8")).colors;

/** The viewer's rainbow (colormap.ts rainbowInto), in doubles, rounded to 8 bits. */
function rainbow(value) {
  const v = Math.max(0, Math.min(1, value));
  const h = v * 5 + 1;
  const i = Math.floor(h);
  let f = h - i;
  if ((i & 1) === 0) f = 1 - f;
  const n = 1 - f;
  const c = i <= 1 ? [n, 0, 1] : i === 2 ? [0, n, 1] : i === 3 ? [0, 1, n] : i === 4 ? [n, 1, 0] : [1, n, 0];
  return c.map((x) => Math.round(x * 255));
}
/** The same in float32 with numpy's truncation, as client/colormap.py computes it (float32 arrays). */
function rainbowFloat32(value) {
  const f32 = Math.fround;
  const v = f32(Math.max(0, Math.min(1, value)));
  const h = f32(f32(v * 5) + 1);
  const i = Math.floor(h);
  let f = f32(h - i);
  if ((i & 1) === 0) f = f32(1 - f);
  const n = f32(1 - f);
  const c = i <= 1 ? [n, 0, 1] : i === 2 ? [0, n, 1] : i === 3 ? [0, 1, n] : i === 4 ? [n, 1, 0] : [1, n, 0];
  return c.map((x) => Math.floor(f32(x * 255)));
}
const WHITE = [255, 255, 255];
const AMBER = [255, 210, 63];
const GREY_FLOOR = 0.2;
/** The colour a map point should have, from the spec (not from the viewer's code). */
function expectedColor(mode, range, z, intensity) {
  if (mode === "height") return rainbow((z + 0.5) / 3);
  if (range === "sensor" && intensity > 150) return mode === "reflectivity" ? WHITE : AMBER;
  const t = Math.min(1, intensity / (range === "sensor" ? 150 : 255));
  if (mode === "reflectivity") return range === "full" ? PYTHON_FULL[intensity] : rainbowFloat32(Math.fround(1 - Math.fround(intensity / 150)));
  const g = Math.round(255 * (GREY_FLOOR + (1 - GREY_FLOOR) * t));
  return [g, g, g];
}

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

  /** Time to switch the colour mode and range with the map on screen: the handler (uniforms only) and the render. */
  const colorSwitchTiming = async (page, label) => {
    const mapPoints = (await state(page)).mapPoints;
    // One timed step: set a control and fire its change event, then wait for two frames (the first one draws the
    // change). `value` null fires the event of the "Sensor axes" box, which only asks for a render: the baseline.
    const timed = (id, value) => page.evaluate(([control, v]) => new Promise((resolve) => {
      const el = document.getElementById(control);
      if (v !== null) el.value = v;
      const t0 = performance.now();
      el.dispatchEvent(new Event("change"));
      const handler = performance.now() - t0;
      requestAnimationFrame(() => requestAnimationFrame(() => resolve({ handler, frames: performance.now() - t0 })));
    }), [id, value]);
    const baseline = [];
    for (let k = 0; k < 5; k += 1) baseline.push((await timed("axes", null)).frames);
    const rows = [];
    for (const [id, value] of [["color", "reflectivity"], ["range", "full"], ["color", "reflectivity-grey"], ["range", "sensor"], ["color", "height"]]) {
      rows.push({ id, value, ...(await timed(id, value)) });
    }
    // The median: a single render-only sample is noisy (a frame can be cut short, 88 ms in one run, 286 in the next).
    const floor = [...baseline].sort((a, b) => a - b)[2];
    console.log(`colour switching with ${mapPoints.toLocaleString("en-US")} map points (${label}): render-only baseline, 2 frames, ${baseline.map((v) => v.toFixed(0)).join("/")} ms; ` +
      rows.map((r) => `${r.id}=${r.value}: handler ${r.handler.toFixed(2)} ms, 2 frames ${r.frames.toFixed(0)} ms`).join("; "));
    check(rows.every((r) => r.handler < 5), `colour switching (${label}, ${mapPoints} points): the handler takes under 5 ms (max ${Math.max(...rows.map((r) => r.handler)).toFixed(2)} ms), no pass over the points`);
    check(rows.every((r) => r.frames < floor * 1.5 + 50), `colour switching (${label}): a switch costs one render like any other redraw (max ${Math.max(...rows.map((r) => r.frames)).toFixed(0)} ms for 2 frames, render-only baseline ${floor.toFixed(0)} ms)`);
  };

  // ---- layout: phone and desktop ----
  const rect = (page, selector) => page.evaluate((sel) => {
    const el = document.querySelector(sel);
    if (!el) return null;
    const r = el.getBoundingClientRect();
    const shown = r.width > 0 && r.height > 0 && getComputedStyle(el).visibility !== "hidden";
    return shown ? { x: r.x, y: r.y, w: r.width, h: r.height, r: r.right, b: r.bottom } : null;
  }, selector);
  const visible = async (page, selector) => (await rect(page, selector)) !== null;
  const overlap = (a, b) => Math.max(0, Math.min(a.r, b.r) - Math.max(a.x, b.x)) * Math.max(0, Math.min(a.b, b.b) - Math.max(a.y, b.y));
  const gapOf = (a, b) => Math.max(b.x - a.r, a.x - b.r, b.y - a.b, a.y - b.b);
  const everyControl = ["#recording", "#play", "#pause", "#step", "#reset", "#speed", "#follow", "#axes", "#edl", "#color"];
  const runLayout = process.env.CHECK !== "legacy"; // CHECK=legacy skips the layout section
  const phoneOptions = { viewport: { width: 375, height: 812 }, deviceScaleFactor: 2, hasTouch: true, isMobile: true };
  if (shots) fs.mkdirSync(shots, { recursive: true });

  if (runLayout) {
    const context = await browser.newContext(phoneOptions);
    const phone = await context.newPage();
    watch(phone);
    await phone.goto(`${base}/demo.html?recording=full-house`);
    await loaded(phone);
    const coarse = await phone.evaluate(() => matchMedia("(pointer: coarse)").matches);
    check(coarse, "touch emulation reports a coarse pointer");
    check((await phone.getAttribute("#panel-toggle", "aria-expanded")) === "false", "phone: the settings panel starts collapsed");
    check((await phone.getAttribute("#panel-toggle", "aria-controls")) === "panel-body", "phone: the toggle has aria-controls");
    const bar = await rect(phone, "#panel");
    check(bar && bar.h < 80 && bar.r <= 375, `phone: the collapsed panel is a compact bar (${bar && bar.w.toFixed(0)} x ${bar && bar.h.toFixed(0)} px)`);
    check(await visible(phone, "#panel h1") && (await phone.innerText("#panel h1")) === "MSLAM", "phone: the collapsed bar shows the short title");
    check(await visible(phone, "#play") && await visible(phone, "#pause") && await visible(phone, "#panel-toggle"),
      "phone: the collapsed bar keeps Play, Pause and the toggle");
    for (const id of ["#recording", "#step", "#reset", "#speed", "#follow", "#axes", "#edl", "#color", "#hint-touch"]) {
      check(!(await visible(phone, id)), `phone: ${id} is hidden while collapsed`);
    }
    // The view gets every touch outside the bar: the element under a point in the middle is the canvas.
    check(await phone.evaluate(() => document.elementFromPoint(187, 400)?.id === "view"), "phone: the canvas receives touches outside the bar");

    // Play and Pause from the collapsed bar.
    const stats0 = await phone.innerText("#stats");
    check(new RegExp(`^scan 0/${HOUSE_SCANS} · 0\\.0 s · 0\\.0 ms$`).test(stats0), `phone: the stats are one line (${JSON.stringify(stats0)})`);
    check(!(await visible(phone, "#stats-body")) && (await phone.getAttribute("#stats-toggle", "aria-expanded")) === "false",
      "phone: the full stats list is closed");
    await phone.tap("#play");
    await phone.waitForFunction(() => window.mslamDemo.scansDone >= 30, null, { timeout: 120000 });
    check((await state(phone)).playing, "phone: Play from the collapsed bar plays");
    check(await phone.isEnabled("#pause"), "phone: Pause is enabled while playing");
    const line = await phone.innerText("#stats");
    check(new RegExp(`^scan \\d+/${HOUSE_SCANS} · \\d+\\.\\d s · \\d+(\\.\\d)? ms$`).test(line), `phone: the compact line follows the replay (${JSON.stringify(line)})`);
    const hud = { status: await rect(phone, "#status"), stats: await rect(phone, "#stats") };
    const collapsedOverlap = overlap(hud.status, hud.stats);
    console.log(`phone, stats closed: status ${JSON.stringify(hud.status)}, stats ${JSON.stringify(hud.stats)}, gap ${gapOf(hud.status, hud.stats).toFixed(1)} px`);
    check(collapsedOverlap === 0, `phone: the status chip and the stats do not overlap (overlap ${collapsedOverlap} px^2, gap ${gapOf(hud.status, hud.stats).toFixed(1)} px)`);
    if (shots) await phone.screenshot({ path: `${shots}/phone-collapsed-playing.png` });
    await phone.tap("#pause");
    await phone.waitForFunction(() => !window.mslamDemo.playing);
    check(!(await state(phone)).playing, "phone: Pause from the collapsed bar stops the replay");

    // Stats: tap opens the list, tap closes it.
    await phone.tap("#stats-toggle");
    const open = { status: await rect(phone, "#status"), stats: await rect(phone, "#stats") };
    const openText = await phone.innerText("#stats-body");
    check(await visible(phone, "#stats-body") && openText.split("\n").length === 7 && openText.includes("map ") && openText.includes("SLAM heap"),
      "phone: a tap on the stats line opens the full list (7 lines)");
    check((await phone.getAttribute("#stats-toggle", "aria-expanded")) === "true", "phone: the stats toggle reports aria-expanded=true");
    check(overlap(open.status, open.stats) === 0 && open.stats.y >= 0 && open.stats.r <= 375,
      `phone: open stats do not overlap the chip and stay on screen (gap ${gapOf(open.status, open.stats).toFixed(1)} px, top ${open.stats.y.toFixed(0)})`);
    console.log(`phone, stats open: status ${JSON.stringify(open.status)}, stats ${JSON.stringify(open.stats)}`);
    await phone.tap("#stats-toggle");
    check(!(await visible(phone, "#stats-body")), "phone: a second tap closes the list");

    // Gestures on the canvas, with real touch events (CDP): one finger orbits, a pinch zooms, two fingers pan.
    const cdp = await context.newCDPSession(phone);
    const touch = (type, points) => cdp.send("Input.dispatchTouchEvent", { type, touchPoints: points.map(([x, y], id) => ({ x, y, id })) });
    const gesture = async (from, to, steps = 12) => {
      await touch("touchStart", from);
      for (let i = 1; i <= steps; i += 1) {
        await touch("touchMove", from.map(([x, y], k) => [x + ((to[k][0] - x) * i) / steps, y + ((to[k][1] - y) * i) / steps]));
        await phone.waitForTimeout(16);
      }
      await touch("touchEnd", []);
      await phone.waitForTimeout(250);
    };
    const view = async () => {
      const st = await state(phone);
      const d = st.camera.map((v, i) => v - st.target[i]);
      return { dist: Math.hypot(...d), azimuth: Math.atan2(d[1], d[0]), target: st.target };
    };
    const v0 = await view();
    await gesture([[130, 420]], [[250, 420]]);
    const v1 = await view();
    check(Math.abs(v1.azimuth - v0.azimuth) > 0.1 && Math.abs(v1.dist - v0.dist) < 1e-3,
      `phone: a one-finger drag orbits (azimuth ${v0.azimuth.toFixed(2)} -> ${v1.azimuth.toFixed(2)} rad, distance ${v0.dist.toFixed(3)} -> ${v1.dist.toFixed(3)} m)`);
    await gesture([[137, 450], [237, 450]], [[87, 450], [287, 450]]);
    const v2 = await view();
    check(v2.dist < v1.dist * 0.8, `phone: pinching out zooms in (distance ${v1.dist.toFixed(2)} -> ${v2.dist.toFixed(2)} m)`);
    await gesture([[137, 450], [237, 450]], [[137, 520], [237, 520]]);
    const v3 = await view();
    const panned = Math.hypot(...v3.target.map((v, i) => v - v2.target[i]));
    check(panned > 0.05 && Math.abs(v3.dist - v2.dist) < 0.05 * v2.dist, `phone: a two-finger drag pans (orbit centre moved ${panned.toFixed(2)} m)`);
    const page0 = await phone.evaluate(() => ({ scale: visualViewport.scale, x: scrollX, y: scrollY, sw: document.documentElement.scrollWidth, sh: document.documentElement.scrollHeight, iw: innerWidth, ih: innerHeight, ta: getComputedStyle(document.getElementById("view")).touchAction }));
    check(page0.scale === 1 && page0.x === 0 && page0.y === 0 && page0.sw <= page0.iw && page0.sh <= page0.ih && page0.ta === "none",
      `phone: the gestures neither zoomed nor scrolled the page (scale ${page0.scale}, scroll ${page0.x},${page0.y}, canvas touch-action ${page0.ta})`);

    // Expanded: every control, the touch hint, and the speed list.
    await phone.tap("#panel-toggle");
    check((await phone.getAttribute("#panel-toggle", "aria-expanded")) === "true", "phone: the toggle expands the panel (aria-expanded=true)");
    for (const id of everyControl) check(await visible(phone, id), `phone: ${id} is visible when expanded`);
    check(await visible(phone, "#hint-touch") && !(await visible(phone, "#hint-pointer")), "phone: the touch hint replaces the mouse and keyboard hint");
    const touchHint = await phone.innerText("#hint-touch");
    console.log(`touch hint: ${JSON.stringify(touchHint)}`);
    check(/one finger/i.test(touchHint) && /pinch/i.test(touchHint) && /two fingers/i.test(touchHint), "phone: the touch hint names one-finger orbit, pinch zoom and two-finger pan");
    check(!/wheel|right-drag|W \/ S/.test(touchHint), "phone: the touch hint has no mouse or keyboard words");
    await phone.selectOption("#color", "reflectivity");
    await phone.waitForTimeout(250);
    const legendBox = await rect(phone, "#legend");
    const panelBox = await rect(phone, "#panel");
    check(legendBox !== null && legendBox.x >= panelBox.x && legendBox.r <= panelBox.r && await visible(phone, "#range-label") && await visible(phone, "#legend-highlight"),
      `phone: the legend (${legendBox && legendBox.w.toFixed(0)} px wide) and the Range menu fit the panel at 375 px`);
    check(await phone.evaluate(() => { const p = document.getElementById("panel"); return p.scrollWidth <= p.clientWidth; }), "phone: the panel has no horizontal overflow with the legend");
    await phone.evaluate(() => document.getElementById("legend").scrollIntoView({ block: "nearest" }));
    if (shots) await phone.screenshot({ path: `${shots}/colors-phone-reflectivity-legend.png` });
    await phone.selectOption("#color", "height");
    await phone.evaluate(() => document.getElementById("panel").scrollTo(0, 0));
    const speeds = await phone.$$eval("#speed option", (o) => o.map((x) => x.textContent));
    check(speeds.join("|") === "0.25x|0.5x|1x real time|2x|4x|Max", `phone: the speed list is intact (${speeds.join(", ")})`);
    check(await phone.evaluate(() => { const h = document.querySelector("#panel h1"); return h.scrollWidth <= h.clientWidth; }),
      "phone: the expanded title is not clipped by the toggle");
    const toggleBox = await rect(phone, "#panel-toggle");
    check(toggleBox.w < 60, `phone: the expanded toggle is just the chevron (${toggleBox.w.toFixed(0)} px wide)`);
    // Stats open and panel expanded together: the panel gives way (it scrolls) rather than lying under the stats.
    await phone.tap("#stats-toggle");
    await phone.waitForTimeout(200); // the panel's height follows the stats through a ResizeObserver
    const panel = await rect(phone, "#panel");
    const hudOpen = { status: await rect(phone, "#status"), stats: await rect(phone, "#stats") };
    check(panel.b <= hudOpen.stats.y && panel.b <= hudOpen.status.y && panel.r <= 375,
      `phone: the expanded panel (bottom ${panel.b.toFixed(0)} px) stays above the open stats (top ${hudOpen.stats.y.toFixed(0)} px) and the chip`);
    await phone.tap("#stats-toggle");
    await phone.waitForTimeout(200);
    const panelClosed = await rect(phone, "#panel");
    check(panelClosed.h > panel.h, `phone: the panel grows back when the stats close (${panel.h.toFixed(0)} -> ${panelClosed.h.toFixed(0)} px)`);
    await phone.tap("#step");
    const stepped = (await state(phone)).scansDone;
    await phone.waitForFunction((n) => window.mslamDemo.scansDone > n, stepped, { timeout: 60000 });
    check(true, "phone: Step works from the expanded panel");
    if (shots) await phone.screenshot({ path: `${shots}/phone-expanded.png` });
    await phone.tap("#stats-toggle");
    await phone.waitForTimeout(200);
    if (shots) await phone.screenshot({ path: `${shots}/phone-expanded-stats-open.png` });
    await phone.tap("#stats-toggle");
    await phone.waitForTimeout(200);

    // A choice of the user wins over the default and is remembered.
    await phone.reload();
    await loaded(phone);
    check((await phone.getAttribute("#panel-toggle", "aria-expanded")) === "true", "phone: the expanded choice is remembered after a reload");
    await phone.tap("#panel-toggle");
    check(!(await visible(phone, "#recording")) && await visible(phone, "#play"), "phone: collapsing again keeps only the bar");
    await context.close();
  }

  if (runLayout) {
    const context = await browser.newContext({ viewport: { width: 1280, height: 800 } });
    const desk = await context.newPage();
    watch(desk);
    await desk.goto(`${base}/demo.html?recording=full-house`);
    await loaded(desk);
    check(!(await desk.evaluate(() => matchMedia("(pointer: coarse)").matches)), "desktop: the pointer is fine");
    check((await desk.getAttribute("#panel-toggle", "aria-expanded")) === "true", "desktop: the settings panel starts expanded");
    for (const id of everyControl) check(await visible(desk, id), `desktop: ${id} is visible`);
    check(await desk.evaluate(() => { const h = document.querySelector("#panel h1"); return h.scrollWidth <= h.clientWidth; }),
      "desktop: the title is not clipped by the toggle");
    check(await visible(desk, "#hint-pointer") && !(await visible(desk, "#hint-touch")), "desktop: the mouse and keyboard hint stays");
    check((await desk.innerText("#hint-pointer")).includes("W / S"), "desktop: the hint still describes W A S D");
    check(await visible(desk, "#stats-body") && !(await visible(desk, "#stats-toggle")), "desktop: the full stats show, with no compact line");
    const lines = (await desk.innerText("#stats")).split("\n");
    check(lines.length === 7 && lines[0].startsWith("scan ") && lines[6].startsWith("map "), `desktop: the stats keep their ${lines.length} lines`);
    const ds = { status: await rect(desk, "#status"), stats: await rect(desk, "#stats") };
    check(overlap(ds.status, ds.stats) === 0, `desktop: the status chip and the stats do not overlap (gap ${gapOf(ds.status, ds.stats).toFixed(0)} px)`);
    if (shots) await desk.screenshot({ path: `${shots}/desktop.png` });
    // The toggle from the keyboard: focus, Enter, Space.
    await desk.focus("#panel-toggle");
    await desk.keyboard.press("Enter");
    check((await desk.getAttribute("#panel-toggle", "aria-expanded")) === "false" && !(await visible(desk, "#recording")), "desktop: Enter on the focused toggle collapses the panel");
    await desk.keyboard.press("Space");
    check((await desk.getAttribute("#panel-toggle", "aria-expanded")) === "true" && await visible(desk, "#recording"), "desktop: Space on the focused toggle expands it again");
    // Keys: W flies while the toggle (a button) has the focus; a dropdown keeps its keys.
    await desk.selectOption("#follow", "off");
    const k0 = (await state(desk)).camera;
    await desk.focus("#panel-toggle");
    await desk.keyboard.down("KeyW");
    await desk.waitForTimeout(500);
    await desk.keyboard.up("KeyW");
    await desk.waitForTimeout(200);
    check(Math.hypot(...(await state(desk)).camera.map((v, i) => v - k0[i])) > 0.05, "desktop: W flies after the toggle was used");
    await desk.keyboard.press("Enter");
    await desk.waitForTimeout(300); // the chevron's turn
    if (shots) await desk.screenshot({ path: `${shots}/desktop-collapsed.png` });
    await desk.reload();
    await loaded(desk);
    check((await desk.getAttribute("#panel-toggle", "aria-expanded")) === "false", "desktop: the collapsed choice is remembered after a reload");
    await context.close();
  }

  // ---- colours: the GPU colouring read back from the screen, and the legend ----
  if (runLayout) {
    const context = await browser.newContext({ viewport: { width: 1280, height: 800 } });
    const page = await context.newPage();
    watch(page);
    await page.goto(`${base}/demo.html?recording=full-house&testhooks=1`);
    await loaded(page);
    await page.waitForFunction(() => window.mslamTest);
    const frames = (count = 2) => page.evaluate((n) => new Promise((resolve) => {
      const step = (left) => (left === 0 ? resolve() : requestAnimationFrame(() => step(left - 1)));
      step(n);
    }), count);
    // 256 points on a 16 x 16 grid of the plane z = 0.05 (or at other heights), spaced 0.3 m apart.
    const gridXY = (k) => [((k % 16) - 7.5) * 0.3, (Math.floor(k / 16) - 7.5) * 0.3];
    const place = async (zOf, intensityOf) => {
      const xyzi = [];
      for (let k = 0; k < 256; k += 1) xyzi.push(...gridXY(k), zOf(k), intensityOf(k));
      await page.evaluate((points) => window.mslamTest.setMapPoints(points), xyzi);
      await frames();
    };
    const readBack = async (zOf) => {
      const spots = await page.evaluate((pts) => pts.map((p) => window.mslamTest.screenOf(p)),
        Array.from({ length: 256 }, (_, k) => [...gridXY(k), zOf(k)]));
      const data = (await page.screenshot()).toString("base64");
      const pixels = await page.evaluate(async ({ png, points }) => {
        const bitmap = await createImageBitmap(await (await fetch(`data:image/png;base64,${png}`)).blob(), { colorSpaceConversion: "none" });
        const canvas = new OffscreenCanvas(bitmap.width, bitmap.height);
        const g = canvas.getContext("2d", { willReadFrequently: true });
        g.drawImage(bitmap, 0, 0);
        return points.map(([x, y]) => Array.from(g.getImageData(Math.floor(x), Math.floor(y), 1, 1).data.slice(0, 3)));
      }, { png: data, points: spots });
      // A point within 4 px of another one is ambiguous (the nearer one is drawn over it): not compared.
      // Nor is one under the panel, the stats or the status chip (translucent, with a shadow of about 40 px).
      const covers = [await rect(page, "#panel"), await rect(page, "#stats"), await rect(page, "#status")].filter(Boolean);
      const alone = spots.map((a, i) => spots.every((b, j) => i === j || Math.hypot(a[0] - b[0], a[1] - b[1]) > 4) &&
        covers.every((r) => a[0] < r.x - 40 || a[0] > r.r + 40 || a[1] < r.y - 40 || a[1] > r.b + 40));
      return { pixels, alone, spots };
    };
    const compare = async (label, mode, range, zOf, intensityOf, tolerance) => {
      const { pixels, alone, spots } = await readBack(zOf);
      const compared = alone.filter(Boolean).length;
      let exact = 0, worst = 0, worstAt = 0;
      for (let k = 0; k < 256; k += 1) {
        if (!alone[k]) continue;
        const want = expectedColor(mode, range, zOf(k), intensityOf(k));
        const diff = Math.max(...want.map((c, i) => Math.abs(c - pixels[k][i])));
        if (diff === 0) exact += 1;
        if (diff > worst) { worst = diff; worstAt = k; }
      }
      const detail = worst ? `; worst point ${worstAt} at ${spots[worstAt].map((v) => v.toFixed(1))}: got ${pixels[worstAt]}, want ${expectedColor(mode, range, zOf(worstAt), intensityOf(worstAt))}` : "";
      console.log(`  ${label}: ${exact}/${compared} pixels exact, worst channel difference ${worst}${detail}`);
      check(compared >= 240 && worst <= tolerance, `colour readback, ${label}: ${compared} points within ${tolerance} of the expected colour (${exact} exact)`);
    };
    const choose = async (mode, range) => {
      await page.selectOption("#color", mode);
      if (range && mode !== "height") await page.selectOption("#range", range); // hidden in Height mode
      await frames();
    };
    const flat = () => 0.05;
    const byIndex = (k) => k;
    // From just above the ground grid (a point below its lines is darkened by the EDL shading) to above the scale's
    // end, in a scrambled order so that no point sits right behind or under another on screen.
    const heightOf = (k) => 0.02 + (2.68 * ((k * 37) % 256)) / 255;
    console.log("colour readback at 1280x800 (a known map, SwiftShader; each of the 256 points is read at its own screen position):");
    // The default is Reflectivity with the Sensor range, drawn from the first load: the Range menu and the legend are
    // there before anything is touched, and the served HTML itself starts in that state (no flash of another one).
    const html = await (await fetch(`${base}/demo.html`)).text();
    check(/<option value="reflectivity" selected>/.test(html) && /<option value="sensor" selected>/.test(html) && !/id="range-label"[^>]*hidden/.test(html),
      "colour: the page's HTML starts in Reflectivity, Sensor range, with the Range menu shown");
    const first = { mode: await page.inputValue("#color"), range: await page.inputValue("#range"), menu: await visible(page, "#range-label"),
      min: await page.innerText("#legend-min"), max: await page.innerText("#legend-max"), highlight: await visible(page, "#legend-highlight"), legend: await visible(page, "#legend") };
    check(first.mode === "reflectivity" && first.range === "sensor" && first.menu && first.legend && first.min === "0 dull" && first.max === "150 shiny" && first.highlight,
      `colour: Reflectivity, Sensor 0-150 is the default from the first load, legend and Range menu shown (${JSON.stringify(first)})`);

    await place(flat, byIndex);
    for (const [mode, range, tolerance, label] of [
      ["reflectivity", "sensor", 0, "Reflectivity, Sensor 0-150 (reflectivity k at point k, 151-255 highlighted)"],
      ["reflectivity", "full", 0, "Reflectivity, Full 0-255, against Python's table"],
      ["reflectivity-grey", "sensor", 1, "Grey, Sensor 0-150"],
      ["reflectivity-grey", "full", 1, "Grey, Full 0-255"],
    ]) {
      await choose(mode, range);
      await compare(label, mode, range, flat, byIndex, tolerance);
    }
    // EDL shading darkens a point next to a nearer one, so the heights are read with it off (the reflectivity
    // grid above is flat and is read with it on, and again off below).
    await page.uncheck("#edl");
    await place(heightOf, () => 99);
    await choose("height");
    await compare("Height, z from 0.02 to 2.7 m (2.5 m and above is red)", "height", "sensor", heightOf, () => 99, 1);
    // The follow root moves the scene: the height colour is the point's map-frame z, not the view's.
    await page.evaluate(() => window.mslamTest.setWorldPose([0.5, -0.4, 0.8], 0.6));
    await frames();
    await compare("Height with the scene root moved (translation 0.5 -0.4 0.8, yaw 0.6)", "height", "sensor", heightOf, () => 99, 1);
    await page.evaluate(() => window.mslamTest.setWorldPose([0, 0, 0], 0));
    // EDL shading off: the colours go through three's direct output path instead of the EDL pass.
    await place(flat, byIndex);
    await choose("reflectivity", "full");
    await compare("Reflectivity Full with EDL shading off, against Python's table", "reflectivity", "full", flat, byIndex, 0);
    await choose("reflectivity", "sensor");
    await compare("Reflectivity Sensor with EDL shading off", "reflectivity", "sensor", flat, byIndex, 0);
    await page.check("#edl");

    // The legend follows the mode and the range.
    const legend = async () => ({
      min: await page.innerText("#legend-min"),
      max: await page.innerText("#legend-max"),
      range: await visible(page, "#range-label"),
      highlight: (await visible(page, "#legend-highlight")) ? await page.innerText("#legend-highlight-label") : null,
      swatch: await page.evaluate(() => getComputedStyle(document.getElementById("legend-swatch")).backgroundColor),
      bar: await page.evaluate(() => document.getElementById("legend-bar").style.background),
      barWidth: (await rect(page, "#legend-bar"))?.w ?? 0,
    });
    const seen = [];
    for (const [mode, range] of [["height", "sensor"], ["reflectivity", "sensor"], ["reflectivity", "full"], ["reflectivity-grey", "sensor"], ["reflectivity-grey", "full"]]) {
      await choose(mode, range);
      const l = await legend();
      seen.push(l);
      console.log(`  legend ${mode}/${range}: ${l.min} .. ${l.max}, range menu ${l.range}, highlight ${l.highlight} ${l.highlight ? l.swatch : ""}`);
    }
    // Reset and another recording keep the colour the visitor chose (they only reset the follow mode).
    await choose("reflectivity-grey", "full");
    await page.selectOption("#follow", "full");
    await page.click("#reset");
    await frames();
    check((await page.inputValue("#follow")) === "position", "follow: Reset restores the default (Position)");
    check((await page.inputValue("#color")) === "reflectivity-grey" && (await page.inputValue("#range")) === "full", "colour: Reset keeps the chosen colour mode and range");
    await page.selectOption("#follow", "off");
    await page.selectOption("#recording", "neighboorhood");
    await page.waitForFunction(() => window.mslamDemo.status.startsWith("neighboorhood"), null, { timeout: 60000 });
    check((await page.inputValue("#follow")) === "position", "follow: switching the recording restores the default (Position)");
    check((await page.inputValue("#color")) === "reflectivity-grey" && (await page.inputValue("#range")) === "full" && (await legend()).min === "0 dull",
      "colour: switching the recording keeps the chosen colour mode and range");
    check(seen[0].min === "-0.5 m" && seen[0].max === "2.5 m" && !seen[0].range && seen[0].highlight === null, "legend: Height shows -0.5 m to 2.5 m, no Range menu, no highlight");
    check(seen[1].max.startsWith("150") && seen[1].range && seen[1].highlight !== null && seen[1].swatch === "rgb(255, 255, 255)", "legend: Reflectivity Sensor shows 0 to 150 and the white reflector swatch");
    check(seen[2].max.startsWith("255") && seen[2].range && seen[2].highlight === null, "legend: Reflectivity Full shows 0 to 255 and no highlight");
    check(seen[3].highlight !== null && seen[3].swatch === "rgb(255, 210, 63)", "legend: Grey Sensor shows the amber reflector swatch");
    check(seen[4].highlight === null && seen[4].max.startsWith("255"), "legend: Grey Full has no highlight");
    // Sensor and Full draw the same rainbow (and grey ramp) over their own ranges, so only the labels differ there.
    check(new Set([seen[0].bar, seen[1].bar, seen[3].bar]).size === 3, "legend: the colour bar differs between height, reflectivity and grey");
    check(seen.every((l) => l.barWidth > 150), "legend: the bar is wide enough to read");
    await choose("height", "sensor");
    await context.close();
  }

  // ---- a broken chunk in the browser cache: the owner's case ("chunk_0018.mslc: not an mslam chunk (bad magic)") ----
  if (runLayout) {
    const context = await browser.newContext({ viewport: { width: 1280, height: 800 } });
    const page = await context.newPage();
    const manifest = await (await fetch(`${base}/data/full-house/manifest.json`)).json();
    const problemsHere = [];
    page.on("console", (m) => {
      if (m.text().includes("GL Driver Message")) return;
      if (m.type() === "error" || m.type() === "warning") problemsHere.push(`${m.type()}: ${m.text()}`);
    });
    page.on("pageerror", (e) => problemsHere.push(`pageerror: ${e.message}`));
    const requested = [];
    page.on("request", (r) => { if (/chunk_\d+\.mslc/.test(r.url())) requested.push(r.url()); });
    // The first request of chunk 1 gets an empty body (what the Pi's empty .br gave, kept by the cache) and the first
    // request of chunk 2 a body of the right size with the wrong magic; later requests go through.
    const first = new Set();
    await page.route(/chunk_000[12]\.mslc/, async (route) => {
      const url = route.request().url();
      if (first.has(url)) { await route.continue(); return; }
      first.add(url);
      if (url.includes("chunk_0001")) await route.fulfill({ status: 200, headers: { "content-type": "application/octet-stream" }, body: Buffer.alloc(0) });
      else await route.fulfill({ status: 200, headers: { "content-type": "application/octet-stream" }, body: Buffer.alloc(manifest.chunks[2].bytes, 0x41) });
    });
    await page.goto(`${base}/demo.html?recording=full-house&autoplay=max`);
    await page.waitForFunction(() => window.mslamDemo && (window.mslamDemo.finished || window.mslamDemo.errors.length > 0), null, { timeout: 300000, polling: 250 });
    const end = await state(page);
    check(end.errors.length === 0 && end.finished && end.scansDone === end.scansTotal,
      `broken chunks (empty chunk 1, wrong magic chunk 2) are refetched and the replay finishes (${end.scansDone} of ${end.scansTotal} scans, errors: ${JSON.stringify(end.errors)})`);
    check(near(end.pose, HOUSE_FINAL, POSE_TOLERANCE), `the replay after the retries ends at the usual final pose (${fmt(end.pose)})`);
    const warnings = problemsHere.filter((p) => p.startsWith("warning"));
    check(warnings.length === 2 && warnings.every((w) => /chunk_000[12]\.mslc/.test(w) && w.includes("fetching it again")) && problemsHere.length === 2,
      `the retry logs one console warning per broken chunk and nothing else (${JSON.stringify(problemsHere)})`);
    const count = (name) => requested.filter((u) => u.includes(name)).length;
    check(count("chunk_0001.mslc") === 2 && count("chunk_0002.mslc") === 2 && count("chunk_0003.mslc") === 1,
      `a broken chunk is requested twice and a good one once (chunk 1: ${count("chunk_0001.mslc")}, chunk 2: ${count("chunk_0002.mslc")}, chunk 3: ${count("chunk_0003.mslc")})`);
    const byFile = new Map(manifest.chunks.map((c) => [c.file, c.hash]));
    const wellFormed = requested.every((u) => {
      const { pathname, search } = new URL(u);
      return /^\/data\/full-house\/chunk_\d+\.mslc$/.test(pathname) && search === `?v=${byFile.get(pathname.split("/").pop())}` && /^\?v=[0-9a-f]{12}$/.test(search);
    });
    check(requested.length > 0 && manifest.chunks.every((c) => /^[0-9a-f]{12}$/.test(c.hash)) && wellFormed,
      `every chunk request is chunk_NNNN.mslc?v=<the manifest's hash> (${requested.length} requests, e.g. ${requested[0].split("/").pop()})`);
    await context.close();

    // An old manifest without hashes still plays: no query.
    const old = await browser.newContext({ viewport: { width: 1280, height: 800 } });
    const oldPage = await old.newPage();
    const oldRequests = [];
    oldPage.on("request", (r) => { if (/chunk_\d+\.mslc/.test(r.url())) oldRequests.push(r.url()); });
    await oldPage.route("**/data/full-house/manifest.json", async (route) => {
      const stripped = { ...manifest, chunks: manifest.chunks.map(({ hash, ...rest }) => rest) };
      await route.fulfill({ status: 200, contentType: "application/json", body: JSON.stringify(stripped) });
    });
    await oldPage.goto(`${base}/demo.html?recording=full-house&autoplay=max`);
    await oldPage.waitForFunction(() => window.mslamDemo && (window.mslamDemo.finished || window.mslamDemo.errors.length > 0), null, { timeout: 300000, polling: 250 });
    const oldEnd = await state(oldPage);
    check(oldEnd.finished && oldEnd.errors.length === 0 && near(oldEnd.pose, HOUSE_FINAL, POSE_TOLERANCE) && oldRequests.length === manifest.chunks.length && oldRequests.every((u) => !u.includes("?")),
      `a manifest without hashes plays to the usual final pose with plain chunk URLs (${oldRequests.length} requests, no query)`);
    await old.close();

    // A chunk that stays broken after the retry is an error that names it.
    const broken = await browser.newContext({ viewport: { width: 1280, height: 800 } });
    const brokenPage = await broken.newPage();
    let brokenRequests = 0;
    await brokenPage.route(/chunk_0001\.mslc/, (route) => { brokenRequests += 1; return route.fulfill({ status: 200, body: Buffer.alloc(0) }); });
    await brokenPage.goto(`${base}/demo.html?recording=full-house&autoplay=max`);
    await brokenPage.waitForFunction(() => window.mslamDemo && window.mslamDemo.errors.length > 0, null, { timeout: 120000, polling: 250 });
    const shown = await brokenPage.innerText("#status");
    check(brokenRequests === 2 && shown.startsWith("Error:") && shown.includes("chunk_0001.mslc"),
      `a chunk that is still broken after one retry is reported, naming it (${JSON.stringify(shown)}, ${brokenRequests} requests)`);
    await broken.close();
  }

  // Overlap sweep: the longest chip text (neighboorhood, desktop note) against the open stats and the expanded panel.
  if (runLayout) {
    const rows = [];
    for (const width of [320, 375, 414, 600, 700, 701, 768, 1024, 1280]) {
      const context = await browser.newContext({ viewport: { width, height: width < 700 ? 812 : 800 } });
      const page = await context.newPage();
      watch(page);
      await page.goto(`${base}/demo.html?recording=neighboorhood`);
      await loaded(page);
      if ((await page.getAttribute("#panel-toggle", "aria-expanded")) === "false") await page.click("#panel-toggle");
      if (await visible(page, "#stats-toggle")) await page.click("#stats-toggle");
      await page.waitForTimeout(250); // the panel's height follows the stats through a ResizeObserver
      const status = await rect(page, "#status");
      const stats = await rect(page, "#stats");
      const panel = await rect(page, "#panel");
      const inside = (b) => b.x >= 0 && b.y >= 0 && b.r <= width && b.b <= (width < 700 ? 812 : 800);
      const worst = Math.max(overlap(status, stats), overlap(status, panel), overlap(stats, panel));
      rows.push(`${width}: chip ${status.w.toFixed(0)}x${status.h.toFixed(0)}@${status.x.toFixed(0)},${status.y.toFixed(0)} stats ${stats.w.toFixed(0)}x${stats.h.toFixed(0)}@${stats.x.toFixed(0)},${stats.y.toFixed(0)} panel bottom ${panel.b.toFixed(0)} overlap ${worst}`);
      check(worst === 0 && inside(status) && inside(stats) && inside(panel), `width ${width}: chip, open stats and expanded panel do not overlap and stay on screen`);
      await context.close();
    }
    console.log("overlap sweep (px; boxes are w x h @ x,y):\n  " + rows.join("\n  "));
  }
  if (process.env.CHECK === "layout") {
    check(problems.length === 0, `no console errors or warnings (${problems.length})`);
    for (const p of problems) console.log("   " + p);
    await browser.close();
    if (failures.length > 0) {
      console.log(`${failures.length} check(s) failed`);
      process.exit(1);
    }
    console.log("all checks passed");
    return;
  }

  // ---- full-house: step, play, pause, reset, max ----
  const page = await browser.newPage({ viewport: { width: 1280, height: 800 } });
  watch(page);
  await page.goto(`${base}/demo.html?recording=full-house`);
  await loaded(page);
  await page.click("#step");
  await page.waitForFunction(() => window.mslamDemo.scansDone === 1, null, { timeout: 120000 });
  check((await state(page)).scansDone === 1, "step processes one scan");
  // Default follow: Position from the first pose, the camera behind (along the first heading) and above the sensor.
  const first = await state(page);
  const cam = first.camera;
  const sensorAt = first.sensorOnScreen;
  const behind = Math.hypot(cam[0] - sensorAt[0], cam[1] - sensorAt[1]);
  check(first.follow === "position" && (await page.inputValue("#follow")) === "position",
    `default follow on load is Position (${first.follow})`);
  const spot = (await (await fetch(`${base}/data/recordings.json`)).json()).find((r) => r.name === "full-house").followCamera;
  check(Math.abs(behind - spot.backM) < 0.05 && Math.abs(cam[2] - sensorAt[2] - spot.upM) < 0.05,
    `camera starts behind and above the sensor as recordings.json says (${behind.toFixed(2)} m horizontal of ${spot.backM}, ${(cam[2] - sensorAt[2]).toFixed(2)} m up of ${spot.upM})`);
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
  check((await page.inputValue("#follow")) === "position", "reset restores the default follow in the dropdown");
  if (shots) await page.screenshot({ path: `${shots}/browser-check-stepped.png` });

  const lookahead = await (await fetch(`${base}/data/full-house/manifest.json`)).json();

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
    // The worker reads chunks while the data it has ends less than LOOKAHEAD_S (10 s, slam.worker.ts) after the
    // replay, so up to the first chunk that ends at or after sim time + 10 s. The browser reports the bytes
    // that crossed the network: the gzip copies when the Chromium does not accept br (the dev container's
    // does not), the brotli ones otherwise. The limit is the larger of the two per chunk, from the manifest.
    const needed = lookahead.chunks.findIndex((c) => c.last_s >= b.simS + 10) + 1;
    const limit = lookahead.chunks.slice(0, needed).reduce((sum, c) => sum + Math.max(c.gz_bytes || 0, c.br_bytes || 0, 0), 0);
    check(needed > 0 && needed < lookahead.chunks.length && downloaded <= limit * 1.01,
      `${speed}x downloads only the chunks in the lookahead (${(downloaded / 1e6).toFixed(2)} MB; ${needed} of ${lookahead.chunks.length} chunks need at most ${(limit / 1e6).toFixed(2)} MB)`);
    await page.click("#reset");
    await page.waitForTimeout(200);
  }

  // ---- follow modes and WASD on full-house (paused, so the sensor is still) ----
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
  check(final.finished && final.scansDone === final.scansTotal, `full-house at max replays all ${final.scansTotal} scans`);
  check(near(final.pose, HOUSE_FINAL, POSE_TOLERANCE), `full-house final pose matches the node replay of the chunks (${fmt(final.pose)})`);
  await colorSwitchTiming(page, "full-house, finished");
  await page.close();

  // ---- neighboorhood: 1x for a while, then max to the end ----
  const nb = await browser.newPage({ viewport: { width: 1280, height: 800 } });
  watch(nb);
  await nb.goto(`${base}/demo.html?recording=neighboorhood`);
  await loaded(nb);
  check((await state(nb)).scansTotal === 5954, "neighboorhood loads (5954 scans)");
  await nb.click("#step");
  await nb.waitForFunction(() => window.mslamDemo.scansDone === 1, null, { timeout: 120000 });
  check((await state(nb)).follow === "position", "neighboorhood starts in Position");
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
  await colorSwitchTiming(nb, "neighboorhood, finished");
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
