# msim

MuJoCo-based Livox Mid360 + IMU simulator (and, optionally, a camera) that acts as a remote sensor server for mslam, like
`playback_publisher`: set `remote_scanner` in the mslam config to `host:port` (default port 50051).
Draw rooms in YAML, fly the sensor with the keyboard or a scripted path, get ground truth for drift measurements.

Python 3.13+, uv project. Everything runs on the host.

## Setup and tests

    cd simulator
    uv sync                 # mujoco, numpy, grpcio, protobuf, pyyaml, pillow (+ pytest, grpcio-tools in the dev group)
    uv run pytest           # 160 tests, ~20 s, includes the end-to-end gRPC tests; the camera ones skip without OpenGL

The gRPC stubs are generated from `third_party/msensor/proto` on first use (`uv run msim gen-proto` to force); they are not checked in.

## Run

Headless, scripted, deterministic (waits for the LiDAR and the IMU stream to have a client, then runs flat out and loses nothing):

    uv run msim serve --scene scenes/two_rooms.yaml --headless --trajectory trajectories/two_rooms_loop.yaml \
        --unpaced --gt-log gt.csv --exit-when-done --port 50051
    uv run msim check localhost:50051          # in another terminal: rates, counts, timestamps, sequence gaps (and the camera, if there is one)

Real time (what mslam sees on a live sensor; slow clients lose the OLDEST samples, as the real server does): drop `--unpaced`.

Viewer with keyboard flight. The MuJoCo passive viewer needs `mjpython` on macOS; `msim serve` re-runs itself under it
(and links `libpython3.13.dylib` into `.venv/lib/` if uv's standalone Python lacks it), so this is enough:

    uv run msim serve --scene scenes/two_rooms.yaml

`--headless` never needs `mjpython`. (`src/msim/launcher.py`; `uv run mjpython -m msim serve ...` still works.)

Keys (WASD is not used: MuJoCo's viewer binds every letter to a display toggle, e.g. W wireframe, S shadows, R reflections. S, W, R, L, K and G cannot be undone from Python, so the controls avoid them; the other display toggles are restored every frame):

| Key | Action |
|---|---|
| Up / Down | forward / back |
| Z / X | strafe left / right |
| E / Q | up / down |
| Left / Right | turn left / right (yaw) |
| Y / H | look up / down (pitch) |
| U / O | roll left / right |
| N (hold) | level the sensor: z axis back to world up (roll and pitch to 0), heading kept |
| B | toggle translation mode `level` / `body` (printed on the console) |
| P | hide / show the people (also while a `--trajectory` plays) |
| Space | brake (release all keys) |
| Enter | reset to the start pose and attitude |
| Tab / Shift+Tab | the viewer's own show/hide of the left / right panel (reserved, not used by msim) |

The left and right MuJoCo panels are hidden at start; `--show-ui` shows them.

MuJoCo forwards key presses and repeats but not releases, so a key counts as held for 0.45 s after the first press and 0.18 s after each repeat. Motion is jerk-limited (2 m/s, 2 m/s^2, 8 m/s^3 and 1.2 / 0.8 / 0.8 rad/s for yaw / pitch / roll by default) and the sensor slides along walls (0.25 m sphere). Mouse look is not implemented. The green dots are the last scan (400 points, not deskewed). `--trajectory` in viewer mode just plays the path.
The viewer was only smoke-tested (it starts and runs for 10 to 15 s without errors); the keys could not be pressed in that test and have not been driven by hand. They are covered by unit tests.

### Attitude model and translation modes

The interactive sensor has the full 3D attitude: no pitch limit, any orientation including inverted. The controller keeps the rotation matrix `R` (body to world) and three jerk-limited body-frame angular-rate channels (about x = roll, y = pitch, z = yaw). Each 1 ms tick updates the rates first and then `R <- R Exp(w dt)`; the same `w` goes to the gyro, so integrating the gyro reproduces the attitude (test: below 1e-6 rad after a 12 s mixed manoeuvre).

* `level` mode (default): forward/left follow the horizontal heading of the body x axis, up/down is world z. When x is within 1e-3 of vertical the last heading is kept. Past 90 degrees of pitch the horizontal projection of x reverses, so forward then goes the other way.
* `body` mode (press B): forward/left/up are along the body axes, like flying.
* Collisions slide in both: the blocked world velocity component is removed and the channel velocities are re-derived from what is left (`M^T v`, `M` the orthonormal channel-to-world matrix), accelerations cleared.
* The level key commands body rates `k * log(R^T Rz(heading))` (k = 2 /s) through the same jerk/acceleration limits: smooth and physical. From roll 40 / pitch -50 the z axis component reached above 0.999 in 1.5 s with a 1 degree heading change; it also works from exactly upside down.
* Scripted trajectories use Euler angles `R = Rz(yaw) Ry(-pitch_up) Rx(roll)`: pitch positive = nose up, roll positive = right-hand rotation about x (left side up). Waypoints take `yaw_deg`, `pitch_deg`, `roll_deg` (see `trajectories/tumble.yaml`). With roll 0 the output is bit-identical to the version without roll (tested against hashes captured before the change).
* The ground-truth CSV roll/pitch/yaw columns use that ZYX convention; the quaternion is the primary attitude. `msim compare` works on rotation matrices and handles mslam's Rx Ry Rz Euler angles; it only assumes the first ground-truth pose is level (it removes the initial yaw and position, like mslam's gravity alignment).

mslam side: copy a config, set `"remote_scanner": "host:50051"` (`host.docker.internal:50051` from a container) and keep `preprocessor.points_per_second` at 200000.

Other commands: `gen-scene scene.yaml -o scene.xml --check`, `gen-trajectory rect --center 0,0 --size 3,2 --z 1 -o t.yaml`, `compare gt.csv estimate`, `gt-to-tum gt.csv -o gt.tum` (below).
`serve --record x.pbscan` writes an msensor recording (same framing as `ScanRecorder`; with `--camera` it holds the frames too), replayable with `bench_slam` / `playback_publisher`.
Noise (all off by default, seeded by `--seed`): `--range-noise`, `--intensity-noise` (relative, e.g. 0.1), `--imu-accel-noise`, `--imu-gyro-noise`, `--imu-accel-bias-walk`, `--imu-gyro-bias-walk`, `--imu-accel-bias`, `--imu-gyro-bias`.

## People

A scene can have people walking through it (`people:` in the scene file, format at the top of `src/msim/scene.py`); `scenes/office.yaml` has five. `serve --no-people` starts with them hidden: the output is then byte for byte that of the scene without them.

    people:
      - {name: ann, path: [[1, 1], [5, 1], [5, 4]]}                                   # there and back
      - {name: bob, path: [[1, 4], [3, 4], [3, 2]], loop: true, speed: 1.0, start: 5.0, height: 1.6}

* A person is six upright boxes (head, torso with the arms, thighs, shins) with a walking gait: one foot stands still while the other swings. They walk straight at constant speed (default 1.2 m/s) and turn on the spot at each point of the path. `start` is how many seconds into the walk they are at time 0.
* Where they are depends on simulated time alone, so runs stay reproducible. Each LiDAR point meets them where they are at its own time; the camera and the viewer draw them at theirs. Reflectivity 0.4 by default, `reflectivity` and `color` per person.
* `--caster mujoco` moves them for every ray: about 1.5 s per scan with the five of `office`, so use it only as a cross-check. The default caster needs 16 ms per scan instead of 12 ms (real time is 48 ms).
* P in the viewer hides them and shows them again, for the LiDAR, the camera and the viewer at once (a scan has all of them or none), and prints the simulated time. Hidden people walk on. Headless runs have no key.
* To see what people do to localization in a map made without them: start with `--no-people`, map, switch mslam to localization (the viewer's Mode button or `client/tools/set_mode.py localization`), press P. Hide them again before switching back to mapping, or they end up in the map.
* They are not solid: they do not avoid the sensor or the furniture, and the sensor flies through them. The routes in `office.yaml` keep clear of the furniture and of each other, and more than 1 m from the sensor on `office_loop` (tested); a keyboard flight can meet them anywhere.

## Camera

Off by default; with it off every output (streams, `--record`, `--gt-log`) is byte for byte what it was before the camera existed (checked on `fab_loop`: recording and ground truth identical), and with it on the scans, IMU and ground truth are unchanged too. `--camera` adds a pinhole camera rigidly mounted on the sensor, rendered by MuJoCo offscreen from the scene's MJCF, and the `CameraService` on the same port:

    uv run msim serve --scene scenes/fab.yaml --headless --trajectory trajectories/fab_loop.yaml --camera
    uv run msim check localhost:50051

| Option | Default | |
|---|---|---|
| `--camera` | off | enable the camera |
| `--camera-size WxH` | `640x480` | pixels; sizes above the MJCF's 1280x720 offscreen buffer work too (the renderer's own model is enlarged), up to 8192 per side |
| `--camera-fovy` | `60` | vertical field of view, degrees (1 to 170) |
| `--camera-rate` | `10` | frames per second of simulated time (up to 1000: the pose history has 1 ms steps) |
| `--camera-position x,y,z` | `0,0,0` | m, in the sensor frame (x forward, y left, z up); at most 5 m from it |
| `--camera-yaw`, `--camera-pitch`, `--camera-roll` | `0` | degrees, same convention as the scripted trajectories (`R = Rz(yaw) Ry(-pitch_up) Rx(roll)`: pitch positive looks up, roll is a right-hand rotation about the viewing axis) |

Without attitude and position the camera sits at the sensor origin and looks along sensor +x. The options are shown in the start-up printout with the others; a camera option without `--camera`, or a nonsense value, ends the command with an error.

Conventions (`src/msim/camera.py`):

* Optical frame (OpenCV): x to the right of the image, y down, z forward. At zero attitude it is the sensor frame with z = sensor x, x = sensor -y, y = sensor -z.
* Intrinsics: `fx = fy = (height / 2) / tan(fovy / 2)` (square pixels, so the horizontal field of view follows from the aspect ratio), `u = fx X / Z + cx`, `v = fy Y / Z + cy`, with `cx = width / 2`, `cy = height / 2` in the pixel-EDGE convention: pixel (col, row) covers [col, col + 1) x [row, row + 1) and its centre is at (col + 0.5, row + 0.5). In the pixel-centre convention of OpenCV (centres at integers) that is `cx = (width - 1) / 2`, `cy = (height - 1) / 2`. Verified against MuJoCo's own rendering: the edges of a box land within 0.15 px of the prediction (MuJoCo's 4x multisampling gives quarter-pixel coverage), and the tests check the silhouettes of boxes to 1 px for a camera with an offset and an attitude on a moving, turning sensor.
* Timing: frame k is made at `start_ns + 7.3 ms + k / rate` on the engine's nanosecond clock (not locked to the scans, every 48 ms from 0, nor to the IMU, every 5 ms from 1.3 ms), from the pose history at exactly that instant. `header.timestamp` is that instant: one instant per image (global shutter), with no exposure time. Frames, IMU samples and scans are produced in timestamp order.
* Without `--record` a frame is only rendered when a client is subscribed, and only then takes a sequence number (as `SimCamera` does when it has a callback), so the numbers a client sees are consecutive even if it connected late. With `--record` every frame is rendered, numbered and written, whether or not a client is connected (a client that connects late sees the numbering from where it joined). `--wait-for-clients` waits for LiDAR and IMU only (mslam never subscribes to the camera); a camera client that connects later simply gets the frames from then on.
* The sensor's own marker geoms (`sensor_body`, `sensor_nose`) are never in an image, neither in front of an offset camera nor left at the start pose: the renderer moves them to a geom group that is not drawn, in its own copy of the model (the viewer's is untouched).

Protocol (`streams.py`, from `sensor_services.cc` and `sensor_stream.hh`): the reply is always MJPEG at JPEG quality 85 with `width` and `height` filled in; queue 1 by default and 8 at most, the oldest frame dropped when it is full (`block` in unpaced runs, like the other streams); at most 8 clients (RESOURCE_EXHAUSTED beyond that); UNAVAILABLE ("Camera not available") when `--camera` is not given. A frame is encoded once, and the clients and the recording share those bytes. `msim check` reports the camera's rate, sizes, encoding, JPEG decode errors, timestamp order and sequence gaps; a server without a camera is reported as "not available", not as a failure (`--camera-queue` sets its queue).

The renderer needs an OpenGL context, which belongs to one thread: it is created, used and closed on the engine thread, also while the interactive viewer runs (checked on macOS under `mjpython` with the viewer and a client on the camera stream). Without a context (no display or driver; `MUJOCO_GL` names a backend that is not there) `serve --camera` stops at start-up with a message, and the camera tests skip.

Recording: `--record` writes each frame as a `camera` entry of `RecordingEntry`, holding exactly the `CameraStreamReply` a client gets, in time order with the scans and IMU samples. Taking those entries out gives, byte for byte, the recording made without `--camera`. Size on `fab_loop` (70 s, 701 frames of 640x480 at 10 Hz, mean JPEG 20 kB): 197.0 MB against 182.7 MB without the camera, so the frames add about 12 MB per minute to the 156 MB per minute of LiDAR and IMU. `playback_publisher` serves them again through `CameraService`.

    uv run msim serve --scene scenes/fab.yaml --headless --trajectory trajectories/fab_loop.yaml \
        --unpaced --no-wait-for-clients --exit-when-done --camera --record fab_camera.pbscan

Cost (Apple M3 Pro, `fab`, one frame): 2.3 ms to render 640x480 plus 1.4 ms of JPEG encoding (2.8 + 2.1 ms at 1280x720), so a 10 Hz camera is about 4 % of a core and fits real time with room to spare. The unpaced `fab_loop` run (1459 scans, 701 frames) took 28.6 s without and 32.4 s with the camera and a client that decodes every frame.

Limits: an ideal pinhole with no lens distortion, no rolling shutter, no motion blur and no exposure or auto gain; the light is MuJoCo's flat headlight. It checks geometry, timing and plumbing of a camera consumer, not robustness to real image quality. The images show the scene's colours and face images (`scenes/fab.yaml`); scenes without them are plain flat-coloured boxes. The camera's mounting is not part of the protocol (`CameraStreamReply` carries no intrinsics or pose): a consumer must be told them.

## What it emulates (from the msensor / mslam sources)

* Streams `sensors.LidarService/getLidarScan`, `sensors.ImuService/getImuData` and, with `--camera`, `sensors.CameraService/getCameraFrame` on one port. Per-client bounded queue, drop-oldest; `max_queued_samples` 0 = default (IMU 200, LiDAR 1), capped at 4000 / 64 (camera 1, cap 8); max 8 clients per stream; UNAVAILABLE for a disabled stream. mslam asks for 1000 IMU and 5 scans.
* One nanosecond clock for all streams. Scan: 9600 points, 5 us apart, header = first point, one scan every 48 ms. IMU: 200 Hz, phase offset 1.3 ms from the scans, so a scan end falls between samples as with the real sensor. Default start at 1e12 ns (`--start-ns`).
* Every point is cast from the sensor pose at its own time (1 kHz pose history, linear position, nlerp attitude), expressed in the sensor frame at that time, so the cloud needs deskewing. x forward, y left, z up, metres, float32.
* Misses keep the point count: they are `(0,0,0)` with intensity 0, exactly what the real Mid360 stream contains (checked in `living_room_garden.pbscan`: 3 to 16 % zeros); mslam's `min_distance_to_center` / `min_intensity` remove them. Minimum range 0.1 m; the maximum depends on the target (below).
* Intensity is Livox's calibrated reflectivity (`src/msim/reflectivity.py`): `150 * reflectance * cos(incidence)` for diffuse surfaces (0..150), `151 + 104 * cos(incidence)` for retro-reflectors (151..255). A return is detected up to `40 m * (s / 0.1)^0.269` with `s = reflectance * cos(incidence)`, the power law through the datasheet's 40 m at 10 % and 70 m at 80 %; beyond it the point is a miss. Indoors this only drops grazing returns.
* Surface reflectance is set per kind in the scene (`reflectivity: {wall: 0.4, floor: 0.2, ceiling: 0.45, obstacle: 0.3}`, the defaults) and per wall, room or box (`reflectivity: 0.1`, `retroreflective: true`); format at the top of `src/msim/scene.py`. The defaults are calibrated so that `two_rooms_loop` has the median intensity of `living_room_garden` (49 against 48); 53 % of its points are below 50, as in the recording, so the integration config's `min_intensity: 50` drops about half of them, as it does on real data.
* IMU: specific force `R^T (a - g)` in g (a level static sensor reads +1 g on z, as mslam's gravity alignment expects), gyro in rad/s in the sensor frame, from the same trajectory (analytic velocity/acceleration; the game controller defines acceleration as the velocity difference per tick, so integrating the IMU reproduces the position).
* IMU sequence numbers count from simulation start whether or not a client is connected (as the Mid360 IMU); a scan only gets a number if it was generated for a consumer.
* Back-pressure: paced runs drop (real behaviour). `--unpaced` uses `block` (the simulator waits for the client), which the real server does not have; it makes runs lossless and reproducible.

Scan pattern: replayed from the real sensor. The Mid360 has 4 beams that spin fast in azimuth (1.30 deg per 4-point group, about 181 rev/s, 8.7 turns per 48 ms scan) while the elevation nods slowly between about -7 and 52 deg with a period of about 102 ms (2.1 scans, not locked to the scans). So a scan covers a band of elevation that changes from scan to scan: some see only -7..18 deg, others the whole range. `msim gen-pattern [recording.pbscan]` measures this from a recording: the sensor-frame direction of every return, with the misses (21 % in `living_room_garden`) interpolated per beam over time (median error 0.02 deg for gaps under 0.2 ms, 0.8 deg for 2 ms gaps; 86 % of the misses are in runs of 2 ms or less). It writes `out/mid360_pattern.npz` (git-ignored, 87 MB, 1129 scans), and simulated scan k uses recorded scan k, cycling every 54 s.
`--pattern` takes one of:

* `measured` (default): that measured table, built from `../test/data/living_room_garden.pbscan` on first use (2 s). Without the table or the recording (Git LFS not pulled) the simulator stops with an error; it does not fall back silently.
* `rosette`: the synthetic approximation.
* a file: a pattern written by `msim gen-pattern other.pbscan -o other.npz`, or a `.npy` table.

The rosette (6 lasers, 60 rev/s, sinusoidal elevation) covers the whole field of view every scan and revisits the same directions, which the real sensor does not:

| per scan, scans 300..399 | real (returns) | recorded pattern | rosette |
|---|---|---|---|
| elevation span p10 / median / p90 | 28 / 43 / 53 deg | 29 / 44 / 54 deg | 59 deg always |
| 6x4 deg cells covered | 69 % | 70 % | 92 % |
| 1x1 deg cells after 1 / 2 / 5 / 10 scans | 32 / 54 / 83 / 92 % | 37 / 61 / 90 / 97 % | 29 / 34 / 47 / 66 % |

(The real column counts returns only, hence slightly lower.) `--pattern table.npy` still takes an (M,3) / (M,2) table; scan k uses rows k*9600...

## Files

* `scenes/*.yaml`: floor plans (format documented at the top of `src/msim/scene.py`). `single_room.yaml` is hand-checkable (inner faces at 1.9 m, floor 1 m below, ceiling 1.8 m above the start). `two_rooms.yaml` has two rooms, a doorway and six obstacles. `long_corridor.yaml` is a furnished start room (the initial reference) opening onto a bare 60 m corridor, for drift along a poorly constrained axis; drive: `trajectories/long_corridor_loop.yaml` (132 m, 140 s). `office.yaml` is a hallway with three rooms on either side and five people walking (above); drive: `trajectories/office_loop.yaml` (52 m, 79 s). `fab.yaml` is a real place: part of the crate storage area of a car plant (20 x 15 m, 78 boxes), measured from the phone scan `fab.ply`, in its x/y frame and with its colours (images in `scenes/fab/`, for the viewer only); no walls or roof, since the scan has none. Its header lists what was measured, assumed and left out. Drive: `trajectories/fab_loop.yaml` (46 m, 70 s).
* `trajectories/*.yaml`: quintic-spline waypoint paths that start and end at rest at the same pose (loops).
* `src/msim/`: `scene`, `people`, `camera`, `raycast` (numpy slab test = fast path; `mj_ray` caster = reference), `pattern`, `motion`, `history`, `sensors`, `engine`, `streams` (gRPC), `recorder`, `check`, `compare`, `tum`, `viewer`, `app`, `cli`.

## Ground truth

`--gt-log` writes `timestamp_ns,seq,x,y,z,qw,qx,qy,qz,roll,pitch,yaw`: one row per scan at the scan's LAST point time (where mslam registers it), pose of the sensor in the scene frame (z up), quaternion (w,x,y,z), roll/pitch/yaw in rad with R = Rz Ry Rx. mslam's world frame starts at the first sensor pose with yaw 0 and uses R = Rx Ry Rz.

### `msim gt-to-tum gt.csv -o gt.tum [--frame world|first]`

Writes the log as a TUM trajectory (`t x y z qx qy qz qw`, `t` formatted from the integer nanoseconds, never a double: `1000.047995000`) that `dense_cloud -t`, `bench_slam`'s reader and `evo` take. The header says `# deskew = translation` (the pose is the sensor's at the scan's last point, so `dense_cloud` builds in the matching mode and does not warn), the frame and the source file.

* `--frame world` (default): the simulator's frame (floor at z = 0, z up). A map built from it (`dense_cloud`) is a world-frame map for localization.
* `--frame first`: re-anchored to the first pose (origin there, heading 0, z up), mslam's mapping frame, as `compare` does.

### `msim compare gt.csv estimate [--frame first|world | --frame-of other_gt.csv] [--offset-ns N] [--after-init N]`

`estimate` is a `bench_slam --trajectory` CSV or a TUM file (`bench_slam --tum`, the `trajectory.tum` of a run), told apart by content. The CSV is stamped with the scan's first point, so it is matched at `stamp + 47.995 ms`; TUM rows are stamped with the scan's last point (`ScanRecord::stamp_ns`), like the log, so the offset is 0 (`--offset-ns` overrides either).

The frame the ground truth is expressed in:

* `--frame first` (default): re-anchored to its own first pose, right for a mapping run.
* `--frame world`: not re-anchored, for a localization run against a map in world coordinates.
* `--frame-of other_gt.csv`: in the first-pose frame of ANOTHER log, for a localization run against a map that a mapping run of that trajectory built (its origin is that run's first pose, heading 0).

It prints the matched rows and position error (mean, rms, max, final) and rotation error (mean, max, final), the ground-truth path length, and the number of estimate rows without a ground-truth match. When the estimate has rows before initialization it reports them apart: for a localization TUM the init-window rows (they all carry the accepted pose; found as the leading run of identical rows, or given with `--after-init N`, which `bench_slam` prints as `accepted_at_scan`), for a mapping TUM the seed scans (`# seed rows = N`); the errors of the rows after them follow.

`msim` assumes the first ground-truth pose is level (it removes the initial yaw and position, like mslam's gravity alignment).

### Localization against truth

`test/localization_truth.py` (repo root; host, drives the dev container) builds the ground-truth map and measures the localization of Step 8 of `docs/localization_history.md`:

    uv run --project simulator python test/localization_truth.py [--container mslam-claude] [--check] [--perturbed] [--record]

It converts `out/localization/loop_gt.csv` to TUM (`gt-to-tum`, world), builds the map from it with `dense_cloud` (0.05 m voxels) and a SLAM map of the loop (`bench_slam --save-map`, pose graph) if they are missing, runs `bench_slam --map ... --initial-pose ...` with the true start for the relocalize trajectory in each map (a, c), for the loop in the truth map (d) and the mapping runs against truth (e), compares them with `msim compare` and prints one table. `--perturbed` adds hints off by 0.1 to 0.5 m and 5 to 15 deg; `--check` exits 1 when run (a) is not accepted, loses a scan, or exceeds its bound (`BOUND` in the script); `--record` re-records `out/localization/*.pbscan` and the logs (headless, unpaced, `--no-wait-for-clients`, measured pattern, no noise, seed 0: byte-identical to the files of Step 0b). It needs the recordings in `out/localization/` (git-ignored) and uses `test/integration/mslam_sim.jsonc` and `mslam_sim_pose_graph.jsonc`: the integration configs with `min_intensity` 0 (with 50 the scene's start view is rejected as degenerate; see the note in them).

## Measured (Apple M3, Python 3.13, mujoco 4.0.1, numpy, two_rooms: 17 boxes)

* Ray casting, 9600 per-point-origin rays: numpy `BoxCaster` 6.1 ms/scan (1.6 M rays/s); looping `mujoco.mj_ray` 20.3 ms/scan (0.47 M rays/s). Both are faster than the 48 ms scan period, so real time works with either (`--caster mujoco`); `mj_multiRay` was not used because it shares one origin. They agree to 1e-6 m on 2900 random rays (test).
* End to end through gRPC with the check client, unpaced: 85 scans/s with the IMU stream (about 4x real time). Real-time run: 200 Hz IMU and 20.8 Hz scans, no gaps (test). A viewer run showed a 0.56 s lag warning before the point drawing was limited to one redraw per scan; after that none in 15 s.

## Known limitations

* Not tested against a live mslam process over gRPC. One offline check was done (with `bench_slam` built in the dev container; the simulator itself runs and is tested on the host only): `two_rooms.pbscan` written by `--record` (829 scans, 39.8 s, 25.6 m path) replayed through `bench_slam` with `test/integration/mslam.jsonc`: 829 poses matched to ground truth, position error mean 16.3 mm, max 27.3 mm, final 0.3 mm; rotation error mean 0.41 mrad, max 1.33 mrad; all 819 registered scans on the IMU path. This is a noise-free, clean-IMU simulation in a box world, so it says the conventions (time, frame, gravity, units) agree, not how mslam behaves on real data.
* Sensor frame = IMU frame (no lever arm or extrinsics; the camera's mounting is the one offset, and nothing but the images knows it); walls are boxes (no curved geometry), and so are the people; box scenes only; one reflectance per surface (no textures). The real recordings have a long tail of very weak returns (24 % below 20 in `living_room_garden`, mostly closer than 1 m, probably the operator) that the simulator does not produce (2.5 %).
* Pose history is 8 s; the engine must not be held up longer than that by a client in `block` mode.
* Keyboard release detection is approximate (see above); no mouse look; no pause key.
