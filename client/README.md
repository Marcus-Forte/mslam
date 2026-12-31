# MSLAM client

This client subscribes to the mslam gRPC server and renders map snapshots,
transformed scans and poses in viser.

`viewer.py` wires the parts: the scene objects (`scene.py`), the pose on screen and the follow view (`pose_view.py`),
the GUI controls (`control_panel.py` and the `*_panel.py` folders) and the stream consumers (`stream_consumers.py`).

The LED at the top of the panel shows the connection to the SLAM server (`connection.py`): green when connected,
amber while connecting, red when unreachable (retried every 1 to 2 s, so it turns green within about 2 s of the
server coming back). It watches the gRPC channel state (an HTTP/2 connection to the address is up). It does not
check which RPCs the server implements, and it does not notice a server that stops answering without closing the
connection, such as a pulled cable.

The second LED shows the SLAM server's own link to its sensor server (`sensor_status.py`), which the SLAM server reports
through the `GetStatus` RPC (polled once a second):

- **green, streaming**: connected, and both LiDAR and IMU samples are arriving (the last of each is at most 2 s old);
- **amber, connected, no data**: connected, but samples are not arriving on both streams, for example a
  `playback_publisher` that is paused (it starts paused) or a sensor that is idle;
- **red, disconnected**: the sensor server is unreachable (the SLAM server keeps retrying every second);
- **grey, on-board sensor**: `remote_scanner` is `"local"`, so there is no link to report;
- **grey, unknown**: the viewer cannot ask (the SLAM server is unreachable, see the first LED) or the SLAM server is too
  old to implement `GetStatus`; everything else in the viewer still works against an old server.

A further row says whether the SLAM server receives the camera ("Camera", below).

The **Follow** dropdown keeps the sensor still on screen and moves the world around it, as rviz does with a target
frame (`follow.py`). It is on from the start, with the sensor at the centre of the view:

- **Off**: nothing moves (the view stays where following left it).
- **Position** (rviz Orbit view), the default: only the position is followed; the view keeps its orientation.
- **Position + yaw** (rviz ThirdPersonFollower): position and heading; roll and pitch of a hand-held sensor do not
  swing the view.
- **Full pose**: position and full attitude (first person).

Turning following on points the camera at the sensor, so orbiting pivots around it; after that the camera is never
moved by the viewer, so orbit, pan and zoom work while following. Every visual sits under one `/world` frame, and
following moves that frame. The pose axes and `/world` are redrawn together at 30 Hz from the latest pose, because
poses arrive in bursts (one per IMU sample, about 10 per scan). The old Follow Pose moved the camera itself. That
shook, because viser animates a camera position set by the server over 50 ms but applies its look-at at once. It
also dragged behind the sensor, because the camera state the browser reports back lags behind what was set.

Generate Python stubs when the SLAM or lidar proto files change. When only `slam.proto` changed (a new RPC or
message, as `SetPose` and `SetMode` were), regenerate only `slam_pb2*`, passing just `../grpc/slam.proto`, so the lidar
and header stubs do not change:

```bash
uv run python -m grpc_tools.protoc -I../grpc -I../third_party/msensor/proto --python_out=proto_gen --grpc_python_out=proto_gen --pyi_out=proto_gen ../grpc/slam.proto
```

All three, when `lidar.proto` or `header.proto` changed:

```bash
uv run python -m grpc_tools.protoc -I../grpc -I../third_party/msensor/proto --python_out=proto_gen --grpc_python_out=proto_gen --pyi_out=proto_gen ../third_party/msensor/proto/header.proto ../third_party/msensor/proto/lidar.proto ../grpc/slam.proto
```

(`lidar.proto` imports `header.proto`, so all three are generated.)

The camera stubs, when `camera.proto` changed (it needs the `header_pb2*` above):

```bash
uv run python -m grpc_tools.protoc -I../third_party/msensor/proto --python_out=proto_gen --grpc_python_out=proto_gen --pyi_out=proto_gen ../third_party/msensor/proto/camera.proto
```

Run the viewer from the repo root:

```bash
uv run slam_client   # --server-addr host:port, default 127.0.0.1:50052
```

The command is defined in the root `pyproject.toml`, which takes the dependencies from this folder's. From this folder it
is `uv run slam_client.py`. After changing the dependencies here, run `uv lock` here and in the root.

## Runs

After launch `mslam` waits. **Start** makes a run folder on the SLAM server and begins a fresh run; **Stop** ends it and
saves it into that folder. The state comes from the server (`GetStatus`), so it is the same after a page refresh, in
every tab and after a viewer restart, whichever client started the run.

| State | Start | Stop | Raw sensor data (.pbscan) |
| --- | --- | --- | --- |
| stopped, saved, failed | on | off | free |
| running | off | on | locked, shows what this run stores |
| saving | off | off | locked, shows what this run stores |
| no answer, or an older server | off | off | locked |

**Folder prefix** says how the name of the run's folder begins; the local time follows: `kitchen_2026-12-30_17-38-55`. It
is `scan` at first, and also when the field is empty. Blanks become `-`. The field is free and locked together with the
checkbox, and keeps its text for the next run.

The checkbox is off at first. Ticked, the run also stores the LiDAR, IMU and camera data as `recording.pbscan` in its
folder. `dense_cloud` then needs only that folder. It takes up to about 14 GB per hour.

The line under the checkbox:

- green dot, `Running: <folder>`;
- amber dot, `Running, will not be saved: <reason>`;
- grey, `Saving <folder>` (`Stopping` for a run without a folder);
- green, `Saved <folder>`, or amber with what is missing in the folder;
- red, `Not saved: <reason>`;
- nothing before the first run.

After a click both buttons stay off until a status from after the request. A refused or unanswered request shows
`Start failed: <reason>` or `Stop failed: <reason>` in red, until the status changes.

Without a run the 3D view shows the raw LiDAR scan at the origin and no map. `run_status.py` is the view (no viser),
`RunControls` in `control_panel.py` the viser glue.

## Camera

```bash
uv run slam_client.py --server-addr 127.0.0.1:50052
```

The image comes from the SLAM server, which relays the camera of its sensor server (`"camera": true` in mslam's config),
so the viewer needs no access to the sensor server. The Camera folder is hidden, and no image stream is opened, until
`GetStatus` reports a camera feed (receiving or no frames). Once shown it stays; an older SLAM server shows nothing.

`--camera host:port` reads from that **sensor server** instead (`CameraService.getCameraFrame`; msim with `serve
--camera`, `playback_publisher` on a recording with frames, or `sensor_publisher`), with the folder shown from the start.

A status row under the sensor LED says whether the **SLAM server** receives the camera (`camera_status.py`). It comes
from `GetStatus`, not from the image stream, so frames that do not reach the server can be told from frames that do not
reach the viewer:

- **green, receiving**: with the rate, the size and the frames lost, if any;
- **amber, no frames**: nothing in the last 2 s; with the age of the last frame, if there was one;
- **grey, off**: the server relays no camera (off in its config, or an on-board sensor);
- no row: the SLAM server is unreachable or from before the relay.

The **Camera** folder, below the run controls, has an LED, the image and one line of text:

- **green, streaming**: frames are arriving;
- **amber, connecting** or **connected, no frames**: no answer yet, or the call is open and nothing newer than 2 s can be
  shown (a paused playback server, frames that cannot be decoded);
- **grey, server without a camera**: it answers `UNAVAILABLE` "Camera not available", or is too old to have the service;
- **red, unreachable** or **error**: no connection, or another gRPC error (its code is in the line).

The line gives the size, the rate and the age, both on **this computer's clock**: the rate is that of arrival, and the
age is the time since the frame on screen arrived, not since it was captured (the header stamp is on the sensor's clock:
simulated time or a device clock). An image that is no longer live turns grey with `STALE` across it. The stream is
retried every 5 s.

Only the newest frame is decoded and shown, at most 15 times a second, and viser drops pending updates for a slow
browser, so the image never falls behind. Only MJPEG is shown; other or broken frames are skipped and counted. viser
takes pixels rather than JPEG bytes, so each shown frame is encoded once more (quality 85). `camera_stream.py` is the
gRPC side, `camera_view.py` what is shown (no viser in either), `camera_panel.py` the viser glue.

## Localization controls

Needs a SLAM server with localization (`SetPose`, `SetMode`, `SlamStatus.localization`; contract in the readme,
"Control requests"). Against an older server none of this is shown or works: the viewer looks as before, and the tools
report the `UNIMPLEMENTED` error.

**Tools.** Both take `--server host:port` (default `127.0.0.1:50052`) and `--timeout` seconds (default 30), send the
request, print its id, then poll `GetStatus` (2 Hz) until the status shows the outcome of that id. The shared logic is
`localization_control.py` (`send_set_pose`, `send_set_mode`, `await_outcome`); `tests/test_localization_control.py`
drives it with a fake stub.

```bash
uv run python tools/set_pose.py --server 127.0.0.1:50052 --x 1.2 --y -0.5 --heading 90 [--z 0.0] [--position-sigma 0.5] [--heading-sigma 14.9]
uv run python tools/set_mode.py localization   # or mapping
```

- `set_pose.py`: the pose is in the map's frame, metres; `--heading` and `--heading-sigma` are in **degrees** on the
  command line and go on the wire in radians. The sigmas default to the config's `initial_position_sigma` (0.5 m) and
  `initial_heading_sigma` (0.26 rad, 14.9 deg). Without `--z` the server keeps its current z. The sensor must be still for
  the window (`init_scans` still scans, `init_attempts` windows). The outcome is the state of the initialization that
  request started: `Tracking` with an accepted alignment is accepted; `Waiting for pose` after the attempts is rejected,
  with the alignment reason, matched fraction and RMS. A request that is refused (with the server's reason), superseded
  by a newer one or overtaken by a mode switch says so. Both need a run that is going on.
- `set_mode.py`: reports applied, no-op (already in that mode) or refused (with the reason: the map is still seeding,
  nothing published yet, the localizer is not Tracking when leaving localization).
- Exit status of both: 0 accepted, applied or no-op; 1 rejected, refused, superseded, or an error answer of the server
  (`INVALID_ARGUMENT`, `FAILED_PRECONDITION` such as without a run or `SetPose` in the mapping mode, `UNAVAILABLE` while
  no control is attached to the server), with its details printed; 2 timeout, or the server unreachable.

**Viewer.** The controls are there while the server's status has a localization part, below the run controls: only during
a run, in either mode. Every run begins in the configured mode. A server from before localization has no such part, and
the viewer then shows none of them. The controls:

- A row under the LEDs, `Mode: mapping`, or `Mode: localization, <state>` with the state Initializing, Tracking, Lost
  or Waiting for pose (the last two in bold), and a second row with the last alignment (reason, matched fraction, RMS)
  once a window has been aligned (`localization_status.py`).
- **Mode** buttons (Mapping, Localization) send `SetMode` and show the request pending, then its outcome. A refusal's
  reason stays until the next request.
- **Set pose** folder (`localization_panel.py`, the geometry in `placement.py`). It is disabled with a hint in the
  mapping mode. Tick **Place**: the position and heading start at the pose on screen. Click a point in the scene for the
  position (the click is taken on the horizontal plane at the sensor's height, through the follow view's frame), set the
  heading with the slider (degrees) or type x and y. The latest scan is drawn in orange moved to that pose, with an axis
  triad: undo the pose the server drew the scan at (the pose stream's), apply the candidate (the prior's roll and pitch,
  the asked heading, its z). The two sigma fields (metres, degrees) default as above. **Send** sends `SetPose` and shows
  the outcome as the tool does; an accepted one unticks Place.
- viser limits: a scene click gives a ray, not a point, so the position is the ray's hit on the horizontal plane at the
  sensor's z (a wall or the floor under a different z is not picked); one click callback serves the whole scene, so it
  does nothing unless Place is ticked. The heading is a slider, not a drag handle: viser's transform-control gizmo is
  there but was not used, since it moves in 3D and the request has no roll, pitch or z. The tool needs a browser to
  click, so the click and the preview were exercised through the viewer's handlers (see docs/localization_history.md),
  not by hand.

**Walk-through (a map, a start, a switch, a pose).** The user guide is the readme's section "Localization" (making a
map, the origin, the states, the limits); this is the client side of it. After launch `mslam` waits for **Start** in the
viewer; with `--save-run` it starts a run at once.

1. Make a map, which is a run folder (readme, "Localization", "Making a map"): `build/gcc/mslam -c config/mslam.jsonc
   --save-run runs/garden` while the replay runs, stopped with Ctrl-C. Or Start and Stop in the viewer.
2. Start `mslam` in localization with a hint, then the replay (the recording stands still for its first 3 s, which is
   the window the initialization needs; a slower replay, `-s 0.25`, gives you 12 s):
   ```bash
   build/gcc/mslam -c config/mslam.jsonc --map runs/garden --initial-pose 0,0,0,0
   build/gcc/playback_publisher -f test/data/living_room_garden.pbscan -s 0.25 --autoplay
   ```
3. Start the viewer, `uv run slam_client.py --server-addr 127.0.0.1:50052`, open `http://localhost:8080` and click
   **Start**. The mode row shows `Mode: localization, Initializing`, then `Tracking` and the last alignment; the loaded
   map arrives through `StreamMap` like any map.
4. Give the sensor a pose when it is lost or the hint was wrong: tick **Place** in the **Set pose** folder, click the
   position, set the heading, check that the orange scan lies on the map's walls, **Send**. The tool does the same:
   `uv run python tools/set_pose.py --x 0 --y 0 --heading 0`. With a far start hint (`--initial-pose 6,4,0,2.6`) the
   first window is rejected (`low_matched_fraction`), and a `set_pose.py` with the right pose is accepted. Keep the
   sensor still while the window fills: during motion the request times out (exit 2).
5. Switch mode with the **Mode** buttons or `uv run python tools/set_mode.py mapping` (applied, then `localization`
   applied; a second `mapping` says `no-op`). Switching to mapping extends the loaded map from the current pose; it is
   refused unless the state is Tracking.

## Trust in the pose

The row under the pose-graph one says how far the pose of the latest registered scan can be trusted (`SlamStatus.trust`,
meaning in the readme, "Trust in the pose"; `trust_status.py`, shown by `control_panel.py`). The figures are one
standard deviation in the worst direction: how tightly the scan fixes the pose on the map, which is taken as exact, so
they are not an absolute error. They are in mm below 1 m, else m, and in mrad below 0.1 rad, else degrees.

- **green**: `Trust: position ±0.7 mm, rotation ±0.3 mrad`;
- **amber**, `poorly_constrained`: `Trust: low, too little structure around the sensor (position ±12 mm, rotation
  ±2.1 mrad)`;
- **grey**: a figure is infinite (the scan leaves a direction free or matched nothing) but the server does not yet call
  the pose poorly constrained; an infinite figure reads `unknown`, in the amber row too;
- no row: the status has no `trust` (an older server, without a run, before the first registered scan, in localization
  unless Tracking), or the SLAM server is unreachable.

## Map stream

The viewer builds its map from `StreamMap` (contract in `../grpc/slam.proto` and the "Map stream" section of
`../readme.md`). There is no fallback to `GetMap` / `GetMapIncrements`: against a server without `StreamMap` the
viewer logs one error ("too old for this viewer") and keeps retrying at the normal interval.

- `map_store.py` is the model (no viser, no gRPC). `MapStore.apply(chunk)` implements the client side of the
  contract and returns a `MapChange`. Points live in blocks of 200,000: points are appended to one open block, a full
  block is sealed and never modified again, so an append costs time proportional to the appended points.
- `map_stream.py` runs one `StreamMap` call against a store (`stream_map`); `resumable_stream.py` is the loop it shares
  with the keyframe stream (stop, protocol violation, server too old).
- `map_renderer.py` shows a store in viser (the dirty flag and flush loop are `store_renderer.py`'s, shared with the
  keyframe renderer). Each sealed block is one point-cloud node, created once. The open block is
  one node, re-sent when it changed, at most twice per second (a flush thread; many chunks between two flushes cause one
  update), so the data sent per update is bounded by the block size however large the map is. Points and colours of
  the open node are assigned inside `ViserServer.atomic()` (viser, as of 1.1.1, has no single-message update).
- Colours are per point and independent of how the stream was chunked: intensity over the fixed range 0 to 255
  (`points.INTENSITY_RANGE`), or, without intensity, height over a fixed range (`points.HEIGHT_RANGE_M`).

Pose-graph strategy: the viewer asks `GetStatus` for `strategy` when it (re)connects. For `POSE_GRAPH` it streams
`StreamKeyframes` instead of `StreamMap`; for odometry, or a server too old to implement `GetStatus`, it streams the map
exactly as described here. The choice is made once per viewer run (a server restarted with another strategy needs the
viewer restarted; it logs this).

- `keyframe_store.py` is the model (no viser, no gRPC): one `KeyframeView` per keyframe (points in the keyframe's own
  frame, colours, `position` and `wxyz`), and `apply(message)` implements the `StreamKeyframes` contract in
  `grpc/slam.proto`: the epoch announcement clears, an added keyframe must be the next id, a pose table only replaces
  poses (the point arrays are shared, never copied or re-sent), a protocol violation clears and asks for epoch 0.
- `keyframe_stream.py` runs one `StreamKeyframes` call against a store (`stream_keyframes`) and decides the stream
  (`uses_pose_graph`).
- `keyframe_renderer.py` shows the store in viser: one point-cloud node per keyframe at `<prefix>/kf_<id>`, created
  once with its `position` and `wxyz`. A pose update only assigns `position` and `wxyz` of the nodes that moved, in one
  `ViserServer.atomic()` window, so a loop closure sends poses and no points. Flushes are rate limited like the map's.
- Each keyframe also gets a small axis triad (`add_frame`, `axes_length` 0.18 m, `axes_radius` 0.006 m) named
  `<prefix>/axes_<id>`, placed by the same pose under `/world`. It is created with the keyframe's cloud, moved with it
  in the same atomic window on a pose update, and removed on an epoch change. The **Keyframe axes** checkbox (default
  on, shown only on this path) toggles the axes' `visible` without re-creating them.
- The open keyframe (the scans since the last keyframe, up to about 0.5 m of travel) is not in the stream. The live
  transformed scan, which the server publishes in the map frame, stays on screen and covers that gap.
- The status panel shows `Pose graph: N keyframes, M loop closures` (from `GetStatus`) when the strategy is the pose
  graph.

Resume and new epochs:

- Every request carries the stored `(epoch, next_offset)`. After a stream error the viewer reconnects (every 5 s) and
  continues from there; the local map stays on screen while disconnected. A new server process or the end of a run
  changes the epoch, and the map is cleared when the stream announces it, in every connected viewer.
- A chunk of the same epoch that starts before the offset already applied is a protocol violation: it is logged once,
  the map is cleared and the stream restarts from offset 0 (epoch 0 in the request).
- Per-chunk and per-scan messages are logged at DEBUG (`--log-level DEBUG`); connection messages stay at INFO.

Tests (pytest, no server or browser needed; 220 on 2026-12-30), from this directory. They are `unittest.TestCase`
classes, which pytest runs as they are; new ones can be plain pytest:

```bash
uv run pytest
```

End-to-end check against a running mslam, headless (map model and generated stub only). The server must not have a run
going on: the tool starts one (without raw data), and the run is saved like any other. It starts consumer A at
once, B when A is about half way, and C at once with a disconnect and resume part-way. It prints "ready", then you
start the playback; at the end A, B and C must hold the same epoch, offset, point count and checksums, and after its
`Stop` all must see a new epoch and an empty map. Exit status 0 means it passed.

```bash
uv run python tools/check_map_stream.py --server 127.0.0.1:50052 [--half-offset 500] [--disconnect-offset 200]
```

Press `R` in the browser (or click "Reset camera (R)") to put the camera back at the default viewpoint looking at the
origin. viser has no keyboard API, so the key is a small page-level listener installed through a hidden HTML element
(`RESET_CAMERA_KEY_HTML`) that clicks that button; it ignores `R` while a text field has focus. The button below it,
"Reset camera to sensor", does the same around the sensor (no key).
