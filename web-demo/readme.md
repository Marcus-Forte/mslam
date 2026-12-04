# Streaming SLAM demo in the browser

The SLAM (odometry or pose graph, per recording) runs in a Web Worker as WebAssembly, replaying `full-house` or
`neighboorhood` in chunks that are streamed to the page. The page draws the map, the trajectory, the current scan
and the sensor axes with three.js (EDL shading from `viewer/`).

## Build the site, or run it locally

`web-demo/build_site.sh <out dir>` builds the complete site into a folder and exits: the page (`index.html`,
also `demo.html`), the viewer's assets, the WebAssembly SLAM, each recording's configuration, the recordings
(chunks with their `.br` and `.gz` copies) and `data/recordings.json`. The folder is the site root, so
`https://slam.facanhaforte.com/` serves it as it is (see `server/readme.md`, "SLAM demo"):

```sh
web-demo/build_site.sh ~/workspace/tmp/slam-demo-public
```

`web-demo/run.sh [port]` builds the same site into `tmp/mslam-web-site` and serves it locally:

```sh
web-demo/run.sh            # serves on http://localhost:8080/
web-demo/run.sh 9000       # another port
```

Needs Docker. The first build takes a while: it starts the dev container (`mdnf1992/cpp-dev`) if it is not
running, converts both recordings and compresses their chunks (brotli -q 11 is the slow part, run in
parallel), fetches the wasm dependencies, builds the WebAssembly SLAM in the pinned `emscripten/emsdk`
image (7.0.1), builds the viewer and assembles the site. Later builds skip the conversion and the
dependency fetch. `RECORDING=neighboorhood` (before either script) converts only that recording.
Ctrl-C stops the local server.

Open http://localhost:8080/ (the site root is the page; `demo.html` is the same page). Add `?autoplay=max`
to start at full speed once the recording has loaded.

Large files stay out of the repository, in the workspace tmp directory
(`../../tmp` relative to the repository, override with `MSLAM_WORK_DIR`):

| Path | What |
|---|---|
| `tmp/mslam-web-data/full-house/` | chunks, `manifest.json`, `.gz` and `.br` copies |
| `tmp/mslam-wasm-web/wasm/` | `mslam_web.js` and `.wasm` (the browser module) |
| `tmp/mslam-web-site/` | the served site (demo page, viewer assets, wasm, config, data) |
| `tmp/mslam-wasm-web.log` | the wasm build log |

The recordings and their settings are the table at the top of `web-demo/build_site.sh`: name, configuration
(`test/integration/mslam_pose_graph.jsonc` for `full-house`; `test/integration/mslam_neighborhood.jsonc`
for `neighboorhood`; both pose graph with loop closure, synchronous, with `num_threads` 1 in the site), fly speed, setting,
measured peak SLAM memory, and whether it needs a desktop browser. The build writes them, with the download
size of each recording (its brotli copies), into `data/recordings.json`; the selector text is built from
those fields, so `neighboorhood` reads like `neighboorhood (outdoor, 214 m walk, ~154 MB download, ~919 MB
memory, desktop)`. The first recording is the default.

Memory: the wasm module is built with `-sMAXIMUM_MEMORY=2GB` (the wasm32 default; `MSLAM_WASM_MAXIMUM_MEMORY`
changes it). The `neighboorhood` replay peaks at about 0.9 GB of the SLAM's WebAssembly heap. When the
memory cannot grow, the page shows an out-of-memory message (the worker turns the abort into it, and the
next selection starts a new module) rather than stopping silently.

## What to expect

- **Controls:** Play / Pause, Step (one scan), Reset, speed 0.25x / 0.5x / 1x real time / 2x / 4x / Max, the
  recording selector, Follow (Off, Position, Position + yaw, Full pose), "Sensor axes", "EDL shading", Colour
  (Height, Reflectivity, Reflectivity (grey)) with its Range and legend. A new start (page load, Reset, another recording) selects Position; the
  camera then starts behind and above the sensor, looking at it: 4 m back and 2.5 m up for `full-house`,
  9 m and 5 m for `neighboorhood` (`followCamera` of the entry in `data/recordings.json`, set in the table of
  `build_site.sh`; 5 and 3 for an entry without one). "Behind" is relative to the sensor's heading at the first pose
  (its x axis, horizontal); both recordings start at the identity pose, so that is looking along +x. Position then keeps
  the view orientation, so the view does not turn when the sensor does (use Position + yaw for that).
- **Settings panel:** the toggle in its header (a chevron, "Settings" when collapsed; `aria-expanded`,
  `aria-controls`, works with Enter and Space) collapses it to a bar with the short title "MSLAM", Play, Pause
  and the toggle, so a phone can start and stop without opening it. It starts collapsed on a small screen
  (`max-width: 700px` or `max-height: 500px`, so a phone in landscape too) or when the primary pointer is a
  finger (`pointer: coarse`, which includes tablets), and expanded elsewhere. A choice made with the toggle
  wins over that default and is remembered in `localStorage` (`mslam-demo-panel`). The decision is in
  `viewer/src/demo/ui.ts` (tested in `ui.test.ts`). A tall panel scrolls and stops above the status chip and
  the stats.
- **Touch:** one finger drags to orbit; two fingers pinch to zoom and drag together to pan (OrbitControls'
  default `touches`: `ONE: ROTATE`, `TWO: DOLLY_PAN`, three.js 0.180). The canvas has `touch-action: none`, so
  the page does not scroll or zoom under the gestures. On a coarse pointer the hint says this instead of the
  mouse and keyboard text; there is no fly on a phone (no keys), follow does the moving.
- **Camera:** orbit with the mouse (drag), pan with right-drag, zoom with the wheel. Fly with
  **W / S** forward and back along the view, **A / D** strafe left and right, **E** up, **Q** down;
  hold **Shift** to go four times faster. The speed is per recording (2 m/s indoors, 12 m/s on the
  outdoor walk). Keys are ignored while a dropdown has the focus, and choosing from a dropdown moves
  the focus away. With the Follow mode Off, flying moves the orbit centre too; while following, the
  camera keeps its offset from the sensor.
- **Follow** (ported from `client/follow.py`, the math and its tests are in `viewer/src/demo/follow.ts`
  and `follow.test.ts`): the whole scene sits under one root group, and following sets that root so the
  followed part of the sensor pose stays where it was when the mode was chosen. The camera is never
  moved by following, so orbit, pan, zoom and fly keep working, and switching modes does not jump.
  Position (the default) keeps the view orientation, so the camera stays where the first view put it, behind the first heading, and the sensor can turn away from it; Position + yaw follows the heading only (roll and pitch do not
  swing the view; the last heading is kept when the sensor's x axis is vertical); Full pose follows the
  whole attitude. The first view of a followed run places the camera (see Controls); later mode changes
  never move the camera.
- **Speeds below real time:** the replay time follows the wall clock times the speed, so 0.25x advances
  one second of recording in four seconds. The worker reads a chunk only while the replay is less than
  10 s behind the data it has, so the buffer stays at 10 to 15 s and the page downloads no more than that
  ahead of the replay (about 10 MB of the 67 MB of the house after 4 s at 0.25x).
- **Pose graph (neighboorhood):** the loop closures are applied as the back end publishes them. The
  map is shown in the corrected (map) frame; when an optimization moves it, the back end re-sends the
  map and the page drops the shown map before the re-sent increments (48 corrections in the run).
- **Overlay:** scan i / N, recording time, SLAM ms per scan (last and mean), MB downloaded, seconds
  of data buffered ahead of the replay, map points. On a small screen it is one line (`scan 208/5954 · 9.9 s
  · 17 ms`) that a tap opens into the full list. The status chip and the stats share one strip at the bottom
  (stacked on a narrow screen, wrapping when they do not fit side by side), so they cannot overlap.
- **Point size:** points keep three's size attenuation (nearer is bigger) but the rendered size is clamped in
  screen space to 1.25 to 3.5 CSS px for the map and 2 to 5 CSS px for the red scan, times the renderer's pixel
  ratio (`viewer/src/demo/pointSize.ts`, injected after the attenuation in the points vertex shader), so the
  map reads as a fine cloud at every distance on every screen. Without it a followed camera, a few metres
  from the floor, drew points 20 to 40 px wide.
- **Colours:** Reflectivity with the Sensor range is the default. The page's HTML starts in that state (the
  selected options, the Range menu shown), and the legend stays invisible until the script has drawn it, so no other
  legend flashes on load. A colour choice is kept by Reset and by switching the recording (those only reset the
  follow mode). Height stays in the menu: the rainbow over a fixed -0.5 to 2.5 m (the map-frame z of the
  point, so following does not change it). The two reflectivity modes show the Mid360 reflectivity (0 to 255;
  diffuse surfaces reach 150, retro-reflectors such as signs and tape are 151 to 255) and add a Range menu:
  - **Sensor 0-150, reflectors highlighted** (the default range): 0 to 150 over the whole scale, everything above
    150 in one highlight colour, white over the rainbow and amber (#ffd23f, 255 210 63) over the grey ramp.
  - **Full 0-255 (as the SLAM viewer)**: `client/points.py` `intensity_to_colors`, to the last bit (below).
  - **Reflectivity** is the rainbow of `client/colormap.py` in the SLAM viewer's direction, inverted: `1 - i / max`,
    so dull surfaces are red and yellow and shiny ones blue and magenta. **Reflectivity (grey)** is a grey ramp over
    the same range, dull dark (20 % brightness, black would vanish on the dark background) to shiny white.
  - A colour bar under the menus shows the scale, its end labels and the highlight swatch.
  - The colour is computed on the GPU. A map point is a position (3 floats) and its reflectivity as one normalized
    byte; the vertex shader (`viewer/src/demo/mapColor.ts`, one `onBeforeCompile` hook together with the
    point-size clamp) turns them into a colour from uniforms (mode, range, height bounds), so switching mode or
    range is a uniform change and no pass over the points (1.8 M on the walk). The per-point RGB and float
    intensity arrays are gone: 13 bytes per point in the CPU array and in the GPU buffer instead of 19 and 15, 8
    bytes less per point (14.7 MB for the 1.84 M points of the walk, 16.8 MB with the buffer's doubling).
  - The same arithmetic exists in three forms that the tests compare: the GLSL, `pointColor` (JS in float32,
    written like the GLSL) and `rainbowInto`. `mapColor.test.ts` checks `pointColor` against a table produced by
    `client/colormap.py` (`fixtures/python_reflectivity_full.json`, all 256 values, exact: the shader truncates to
    8 bits like numpy's `astype(uint8)`, where `rainbowInto` rounds, a difference of one level at most), and
    `browser_check.js` reads the real rendering back from the screen (256 points, one per reflectivity, in each
    mode and range, with the EDL shading on and off, with the scene root moved) with `?testhooks=1`.
  - The colours are sRGB bytes; the points material drops three's colour-space conversion so they appear as they
    are with and without the EDL shading.
  The last scan is red; the dark line is the sensor path.
- **Timing:** at 1x the replay takes the recording's duration. At Max, `full-house` takes about
  10 s of SLAM (all 2219 scans, 4.6 ms per scan on average in the browser; the node replay of the same chunks 9.7 s),
  and `neighboorhood` about 118 s (all
  5954 scans, about 19 ms per scan on average, 17 ms at 1x). Measured in headless Chromium on a 11-core
  Apple Silicon host with the machine under load: treat as indicative.
- **Backpressure:** the worker fetches a chunk only when the replay is less than 10 s behind the
  data it has. Pausing stops the fetches.

## Checking it

`web-demo/browser_check.js` drives the page in headless Chromium (step, pause, reset, the whole
recording at max speed, the final pose, console errors). It needs `playwright-core` and a Chromium
next to it, for example in the dev container:

```sh
docker exec mslam-claude bash -lc 'mkdir -p /workspaces/tmp/e2e && cd /workspaces/tmp/e2e && \
  npm install playwright-core@1 && cp /workspaces/mslam/web-demo/browser_check.js . && \
  node browser_check.js http://host.docker.internal:8080 /workspaces/tmp/mslam-web-data'
```

(The dev container has Debian's `chromium`: `apt-get install chromium`.)

The first section of the check is the layout: a 375x812 touch-emulated phone (collapsed panel, Play from the
bar, compact stats, touch hint, one-finger orbit and two-finger pinch and pan with real touch events through
CDP, no page scroll or zoom), a 1280x800 desktop (expanded panel, full stats, keyboard toggle) and an overlap
sweep of the status chip, stats and panel from 320 to 1280 px. It also reads the map colours back from the screen (the check copies Python's table from
`viewer/src/demo/fixtures/`: run it with `FIXTURE_DIR=/workspaces/mslam/viewer/src/demo` when the script is
copied elsewhere), and times a colour switch on the finished recordings in the second part. `CHECK=layout node browser_check.js ...` runs
only that section (about a minute).

## Format and sizes

`wasm/pbscan_to_chunks.cc` writes the chunks; the format is in `wasm/ChunkFormat.hh`. A chunk holds
about 5 s of records in recording order. Points are int16 multiples of 2 mm (the range is ±65.5 m,
the Mid360 reaches 70 m). A point with a coordinate beyond that is written as a miss (all zero, which
the range filter drops like the sensor's own misses) and counted; intensity is uint8, IMU samples and
timestamps are unchanged. The step is stored in each chunk's header, so `pbscan_to_chunks` takes a
different step when asked (4 mm covers ±131 m).

`full-house` (106.5 s, 2219 scans, 21 311 IMU samples, 21.3 M points, 22 chunks, no point beyond ±65.5 m):

| Copy | Bytes | Average rate for real-time playback |
|---|---|---|
| chunks, raw | 149.9 MB | 11.3 Mbit/s |
| chunks, gzip -9 | 91.0 MB | 6.8 Mbit/s |
| chunks, brotli -q 11 | 67.0 MB | 5.0 Mbit/s |

(The earlier indoor sample, `living_room_garden`, 54.2 s and 10.8 M points, was 35.8 MB in brotli, 5.3 Mbit/s;
it is no longer in the demo, the recording is still in `test/data/`.)

`neighboorhood` (285.7 s, 5954 scans, 57.2 M points, 58 chunks): raw 402.3 MB (11.3 Mbit/s), gzip
211.1 MB (5.9 Mbit/s), brotli 153.6 MB (4.3 Mbit/s). 385 points (0.0007 %) lie beyond ±65.5 m and are
written as misses. The 4 mm alternative (no misses, max error 2 mm) moves the native map pose by about
as much as the 2 mm chunks differ from the float run, so the 2 mm chunks with misses are kept.

Quantization changed no intensity and moved every coordinate by at most 1.0 mm (2.0 mm at 4 mm).

Cache safety: Caddy sends the chunks with `Cache-Control: public, max-age=31536000, immutable`, so a browser that
once received a broken body of a chunk keeps it for a year (it happened: an interrupted brotli run left an empty
`chunk_0018.mslc.br` on the server for 40 minutes, and the page then failed with "not an mslam chunk (bad magic)"
for every visitor who had fetched it, whatever a reload did). Two layers prevent it from coming back:

- **Content-versioned URLs.** `wasm/add_chunk_hashes.py` (run by `precompress.sh` and on every `build_site.sh`)
  writes `hash` into each chunk of `manifest.json`: the first 12 hex digits of the SHA-256 of the raw chunk file
  (it refuses a chunk whose size differs from the manifest's, so an empty or cut file never gets a hash). The page
  fetches `chunk_NNNN.mslc?v=<hash>`. The path is unchanged, so the server's rules need no change: the immutable
  header (`path_regexp` on the path) and `precompressed br gzip` (file lookup by path) ignore the query. The
  browser's cache key includes the query, so a copy cached under the plain name, or under an older body, is
  never used again, and a changed chunk gets a new URL. `manifest.json` is `no-cache`, so new hashes reach
  browsers on their next visit. A manifest without hashes (an old build) works, with plain URLs.
- **A retry in the worker.** A fetched chunk is checked against the manifest (decoded size equals `bytes`, first
  bytes `MSCHUNK1`). If it fails, the worker logs a console warning and fetches it once more with
  `cache: "reload"` (which also replaces the cached entry); a second failure is the error as before, naming the
  chunk and the reason.

`web-demo/caddy_check.sh <site dir> <server Caddyfile>` runs the `slam.facanhaforte.com` block of the server's
Caddyfile unchanged (address `:8090`) in `caddy:2.11.9-alpine` and checks a `?v=` chunk URL: status 200,
`Content-Encoding: br` (or gzip when asked), the immutable `Cache-Control`, the size of the `.br` copy, the
decoded body's hash, the copies' own names 404, and `manifest.json` `no-cache`. `browser_check.js` serves a broken
body (empty, wrong magic) for the first request of two chunks and checks that the replay recovers.

Serving: `web-demo/serve.py` mirrors Caddy's `precompressed br gzip`: a request for `X` gets `X.br`
when the client accepts br, else `X.gz`. The demo does not change the Caddy configuration of the
server; deploying it is a separate step.

## Limits

- Single-threaded WebAssembly (no pthreads, so no COOP/COEP headers).
- The pose graph runs on both recordings (the configurations are synchronous, so no thread is started);
  `full-house` runs it too. The page shows the map as the back end publishes it.
- Memory: the SLAM's WebAssembly heap grows to about 0.9 GB on `neighboorhood` (919 MB at the end of
  the max run; 155 MB after 30 s at 1x). The native replay of the same chunks peaks at 621 MB with the
  pose graph and 507 MB with odometry, so most of it is the SLAM itself (the registration map and the
  loop-closure keyframe views), not the chunks. The page's JS heap was 76 MB and the displayed map is
  1.84 M points. Nothing is bounded: that needs a choice in the SLAM configuration (`map.max_range` or
  `map.max_voxels` change the results and would need the same checks as before). Phones will not hold
  0.9 GB. `full-house` is small by comparison: the heap was 88 MB at the end of the max run, the page's JS
  heap 21 MB and the displayed map 132 378 points, so it has no `desktopOnly` flag.
- Tested in headless Chromium only (SwiftShader WebGL). Other browsers are unverified. The phone layout and
  gestures are checked with Chromium's touch and mobile emulation, not on a device: iOS Safari (its dynamic
  toolbar, `touch-action`, `100dvh`) and real memory limits are unverified.
- The page shows the map increments and the scans the SLAM publishes; it does not show the
  raw points before deskew.
- `full-house` with `mslam_pose_graph.jsonc` (109 of 141 loop attempts accepted, 228 keyframes): the browser
  map pose equals the node replay of the chunks to the last digit (`0.011766002 0.011622059 -0.000157906`),
  0.0166 m from the origin, and is 3.7 mm in x from the native replay of the unquantized recording
  (`0.008036728 0.011884053 -0.000632587`, 0.0144 m). The odometry alone is not stable against the 2 mm
  quantization on this recording: its final pose is `0.2695` in x natively with floats and `0.4467` in the
  node replay of the chunks (the walk is not a closed trajectory in odometry, it drifts about 0.3 to 0.45 m), and
  the pose graph pulls both back to within 17 mm of the start, which is why the demo uses the pose-graph
  configuration. Each accepted loop re-sends the map (109 times, 130 000 points at the end), which the page
  takes in one frame. The native chunk replay was not run for this recording.
- On `neighboorhood` the WebAssembly and native builds drift apart over the 214 m walk: the odometry
  differs by about 7 cm in z between the node and the native replay of the same chunks, and the loop
  corrected map pose by 1.4 mm in x and 2.2 mrad in yaw. The browser equals the node replay exactly.
  The float (unquantized) reference is 8 mm away from the browser map position.
- Frame rate was not measured: the headless browser renders with SwiftShader (software), so frame
  times say nothing about a GPU. The per-scan SLAM time and the replay pace were measured.
- Each loop correction re-sends the whole map (about 1 M points), which the page takes in one frame.
  Not measured frame by frame.
