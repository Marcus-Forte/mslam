# Streaming SLAM demo in the browser

The odometry SLAM runs in a Web Worker as WebAssembly, replaying `living_room_garden` in
chunks that are streamed to the page. The page draws the map, the trajectory, the current scan
and the sensor axes with three.js (EDL shading from `viewer/`).

## Run it

From the repository root (any directory works):

```sh
web-demo/run.sh            # serves on http://localhost:8080/
web-demo/run.sh 9000       # another port
```

Needs Docker. The first run takes several minutes: it starts the dev container (`mdnf1992/cpp-dev`)
if it is not running, converts the recording, compresses the chunks (brotli -q 11 is the slow part),
fetches the wasm dependencies, builds the WebAssembly SLAM in the pinned `emscripten/emsdk` image
(7.0.1), builds the viewer and assembles the site. Later runs skip the conversion and the
dependency fetch. Ctrl-C stops the server.

Open http://localhost:8080/ (the page is `demo.html`; `/` redirects to it). Add `?autoplay=max` to
start at full speed once the recording has loaded.

Large files stay out of the repository, in the workspace tmp directory
(`../../tmp` relative to the repository, override with `MSLAM_WORK_DIR`):

| Path | What |
|---|---|
| `tmp/mslam-web-data/living_room_garden/` | chunks, `manifest.json`, `.gz` and `.br` copies |
| `tmp/mslam-wasm-web/wasm/` | `mslam_web.js` and `.wasm` (the browser module) |
| `tmp/mslam-web-site/` | the served site (demo page, viewer assets, wasm, config, data) |
| `tmp/mslam-wasm-web.log` | the wasm build log |

`RECORDING=<name> web-demo/run.sh` converts another `test/data/<name>.pbscan` (the page lists the
recordings it finds in `tmp/mslam-web-data`).

## What to expect

- **Controls:** Play / Pause, Step (one scan), Reset, speed 1x / 2x / 4x / Max, the recording
  selector, "Follow sensor", "Sensor axes", "EDL shading", colour by height or intensity. Drag to
  orbit, right-drag to pan, wheel to zoom.
- **Overlay:** scan i / N, recording time, SLAM ms per scan (last and mean), MB downloaded, seconds
  of data buffered ahead of the replay, map points.
- **Colours:** the map is coloured by height (fixed scale -0.5 to 2.5 m) or intensity (0 to 255);
  the last scan is red; the dark line is the sensor path.
- **Timing:** at 1x the replay takes the recording's 54 s. At Max it takes a few seconds (measured
  3.5 s after load, all 1129 scans), and the SLAM costs about 2.4 ms per scan in the browser.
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

## Format and sizes

`wasm/pbscan_to_chunks.cc` writes the chunks; the format is in `wasm/ChunkFormat.hh`. A chunk holds
about 5 s of records in recording order. Points are int16 multiples of 2 mm (the range is ±65.5 m,
the Mid360 reaches 70 m; points beyond it are clamped and counted), intensity is uint8, IMU samples
and timestamps are unchanged. A miss (0,0,0) stays exactly zero.

`living_room_garden` (54.2 s, 1129 scans, 10 846 IMU samples, 10.8 M points, 11 chunks):

| Copy | Bytes | Average rate for real-time playback |
|---|---|---|
| flat float (`.flat`, the v1 format) | 173.8 MB | 25.6 Mbit/s |
| chunks, raw | 76.3 MB | 11.3 Mbit/s |
| chunks, gzip -9 | 48.0 MB | 7.1 Mbit/s |
| chunks, brotli -q 11 | 35.8 MB | 5.3 Mbit/s |

The largest chunk is 7.1 MB raw (5.7 Mbit/s as brotli, over its 5 s). Quantization changed no
intensity, clamped no point and moved every coordinate by at most 1.0 mm.

Serving: `web-demo/serve.py` mirrors Caddy's `precompressed br gzip`: a request for `X` gets `X.br`
when the client accepts br, else `X.gz`. The demo does not change the Caddy configuration of the
server; deploying it is a separate step.

## Limits

- Single-threaded WebAssembly (no pthreads, so no COOP/COEP headers).
- Odometry strategy only (`test/integration/mslam.jsonc`, copied to the site as `config/mslam.jsonc`).
  The pose-graph back end is compiled in but not wired to the page.
- Tested in headless Chromium only (SwiftShader WebGL). Other browsers are unverified.
- The page shows the map increments and the scans the SLAM publishes; it does not show the
  raw points before deskew.
- Quantization moves the final pose of `living_room_garden` by about 0.46 mm in x (native float flat
  `0.043684327`, native chunks `0.043219952`; both pass the 0.1 m gate). The browser replay gives the
  same pose as the node replay of the same chunks (`0.042952313`), which differs from the native
  chunk replay by 0.27 mm: compiler and libm differences, not measured further.
