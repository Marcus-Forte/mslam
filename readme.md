# mSLAM: Minimal SLAM by Marcus

LiDAR-inertial SLAM in C++20 for the Livox Mid360: point-to-plane odometry
coupled with the IMU, an optional pose graph with loop closure, and localization
in a map made earlier. It runs on the sensor itself, on a remote sensor server or
on a recording, and serves pose, scans and map over gRPC.

- `client/` is the live viewer (Python), `viewer/` opens saved `.ply` maps in the
  browser, `simulator/` stands in for the sensor (each has its own readme).
- This file is the user guide. The design is in `docs/arch.md`, the theory in
  `docs/study_manual.md`, the open work in `backlog.md`.

## Build and test

The toolchain is in the `mdnf1992/cpp-dev` image (arm64), which the repository's
dev container uses:

```bash
git submodule update --init
cmake --preset gcc && cmake --build --preset build-gcc   # output in build/gcc/
ctest --preset gcc                                       # unit tests
ctest --preset gcc-integration                           # replays of the recordings (Git LFS)
```

## Configuration

`mslam` reads its configuration, `config/mslam.jsonc`, at startup. It covers:

- which sensors to use (IMU, LiDAR) and whether to forward the camera
  (`camera`, optional, default off: the SLAM server relays the images of a
  remote sensor server to viewers. The estimator does not use them; a saved run
  keeps one per keyframe, see "Saving a run". With `"remote_scanner": "local"` it
  logs a warning and runs without)
- `runs_folder` (optional): where the runs started in the viewer are saved, see
  "Saving a run". Without it they are not saved
- sensor source (local or remote)
- logging level
- remote scanner address for live SLAM
- scan preprocessing parameters (downsampling, deskewing)
- the map (voxel resolution, points per voxel, search radius, optional bounds)

### Configure log level

Set the top-level `log_level` field in the configuration file passed with `-c`.
Supported values are `trace`, `debug`, `info`, `warning`, and `error`.
`trace` produces the most output; `error` produces the least. For example, set
the field to `"info"` to show informational messages and more severe messages:

```json
{
  "log_level": "info"
}
```

Restart `mslam` after changing the value for the new level to take effect.
`debug` also logs how long each prediction and each registration took.

### Deskew

A scan is taken over 48 ms, so its points are not from one pose. The
`preprocessor` block says how that is undone:

| Key | Default | Meaning |
| --- | --- | --- |
| `points_per_second` | required | point rate: point i is taken `i / points_per_second` after the first. 0: no per-point timing, so no deskew and no IMU timestamp sync |
| `deskew` | required | remove the sensor's rotation over the scan with the gyro (needs `imu` and `points_per_second`) |
| `deskew_translation` | on when `deskew`, `imu` and `points_per_second` allow it, else off | also remove the translation, with the velocity the IMU prediction has at the scan end and the gyro bias subtracted. Needs `deskew`, `points_per_second` and `imu`: with the key absent it is simply off when one of them is off (a config without an IMU loads as before), and an explicit `true` without them is a configuration error naming the keys. `false` selects the rotation-only deskew. The range test and the removal of misses (exact `0 0 0` points) then run on the raw points, before the deskew |

On (the default of a config file, since 2026-12-08) the pose is the sensor's
at the scan's last point. Off (`"deskew_translation": false`, or a config
without `deskew`, `imu` or `points_per_second`), only the rotation is
compensated, so the translation of each pose lags its rotation by about half a
scan (1.1 m/s: 53 mm for the first point). A configuration built in code
(struct `PreprocessorParameters`, as in the unit tests) keeps the rotation-only
path unless it sets the field. `bench_slam --deskew-translation on|off` overrides
the resolved value, so one binary and one config give an A/B:
`--deskew-translation off` runs the old path. The two modes are described in
`docs/arch.md`, "Deskew".

### IMU extrinsic (`imu_extrinsic`)

Optional top-level block: the pose of the IMU in the LiDAR (sensor) frame.
Absent, the IMU frame is taken to be the LiDAR frame and the samples are not
touched (the behaviour before the key existed). Set, every IMU sample is
converted on arrival to what an IMU at the LiDAR origin, with the LiDAR's axes,
would have measured (`ImuToLidar`, in `SlamPipeline::pushImu` and
`dense_cloud`). The estimator, the deskew, the published poses and the TUM rows
stay in the LiDAR frame.

```jsonc
"imu_extrinsic": {
  "translation": [0.011, 0.02329, -0.04412], // m: the IMU's origin in the LiDAR frame
  "rotation": [0, 0, 0]                      // rad: roll, pitch, yaw of the IMU's axes
}
```

| Key | Default | Meaning |
| --- | --- | --- |
| `translation` | `[0, 0, 0]` | the IMU's origin in the LiDAR frame, metres; each component at most 10 m (a value in millimetres is refused) |
| `rotation` | `[0, 0, 0]` | the IMU's axes in the LiDAR frame, `R = Rx(roll) * Ry(pitch) * Rz(yaw)` (mslam's Euler convention): a vector `v` in IMU axes is `R v` in LiDAR axes |

Anything but three finite numbers, or another key, is refused at startup.
With `r` the translation, a sample becomes `omega_L = R omega_I` and
`f_L = R f_I - (omega_dot x r + omega_L x (omega_L x r))` (specific force,
divided by `imu_acceleration_scale` to stay in the sensor's units). `omega_dot`
is the backward difference of consecutive converted gyro samples; the first
sample of a run and one more than 50 ms after the previous have none.
The gyro is the same everywhere on a rigid body, so the lever arm changes
only the accelerometer, and the deskew (which reads only the gyro) only sees the
rotation. A run with the block writes `# imu extrinsic = ...` into its TUM
header, but only when the IMU is on as well.

The values above are the Mid-360's nominal ones (Livox user manual: the IMU at
(11.0, 23.29, -44.12) mm in the point-cloud frame, axes parallel; FAST-LIO's
`mid360.yaml` uses the same offset). The sensor does not send them and Livox
publishes no per-unit calibration. `config/mslam.jsonc` and
`deployment/config/mslam.jsonc` set them; the integration and simulator configs
under `test/integration/` do not (the simulator has no lever arm, and the
integration configs keep the references in AGENTS.md).

Measured on three hand-held recordings, the block lowers the mean first-round
correction by 0.4 to 1.7 % and the negated translation raises it: right, but small
here. It grows with the lever arm and with the angular acceleration (figures in
`docs/engineering_notes.md`, "IMU extrinsic").

### Camera calibration (`camera_calibration`)

Optional top-level block: the lens of the camera and its pose in the LiDAR frame.
The SLAM does not use it. It is in the configuration because a saved run keeps
that file, so every run has the calibration of its images
([Saving a run](#saving-a-run)). `dense_cloud --color` and `run_viewer` read it
from there. `"camera"` is something else: it switches the relay of the images on.

```jsonc
"camera_calibration": {
  "width": 1536, "height": 864,                               // pixels: the images it is for
  "fx": 1130.0, "fy": 1130.0, "cx": 767.5, "cy": 431.5,       // pixels: pinhole, no lens distortion
  "translation": [0, 0, 0],                                   // m: the camera in the LiDAR frame
  "rotation": [0.024, 0.010, 0.027],                          // rad: roll, pitch, yaw
  "time_offset_ms": 7.0
}
```

| Key | Meaning |
| --- | --- |
| `width`, `height` | the size of the images the calibration is for |
| `fx`, `fy`, `cx`, `cy` | focal length and principal point; the centre of the top left pixel is (0, 0), as in OpenCV |
| `translation` | the camera's position in the LiDAR frame, each component at most 10 m |
| `rotation` | the camera's attitude in the LiDAR frame, `R = Rx(roll) * Ry(pitch) * Rz(yaw)`; at 0 it looks along the LiDAR's +x, with +z up in the image |
| `time_offset_ms` | added to the stamp of a frame, gives the time its image shows; at most 1000 |

Every key of the block is required. A missing, unknown or invalid one is refused at
startup.

- **The values in the repository are a placeholder.** The camera has not been
  calibrated: they are rough, with the camera in the LiDAR's centre. Good enough to
  look at, not to measure with.
- They count for one camera pipeline only (size, crop, focus, flip:
  `msensor_config.json`).
- A replay (`bench_slam`) saves the calibration of the configuration it is run
  with, not of the rig that made the recording.
- A saved run keeps the values it was made with. To give it better ones, or any if
  it was saved before the block existed, edit the block in its `config.jsonc`.

### Threads (oneTBB)

`slam.num_threads` (optional, default 1) sets how many threads run the
correspondence search and the surface normal estimation during registration:
1 runs sequentially, 0 uses every hardware thread, n uses at most n (the SLAM
thread included). The same number sizes moptim's execution
context that mslam hands to its costs: moptim runs a cost's partitions on
those threads only for large costs (from 6 partitions for a linear system, 12
for a cost alone: mainly the big `register_scans` clouds; the per-scan SLAM
costs are one partition and run inline). The
pose does not depend on it: the result is the same bit for bit at any thread
count. `register_scans` reads the same setting from `registration.num_threads`
in its own config.

The parallel code uses oneTBB (`libtbb-dev` to build, `libtbb12` at run time).
CMake looks for it when `MSLAM_WITH_TBB` is ON (the default); if it is not
found, or with `-DMSLAM_WITH_TBB=OFF`, mslam is built sequential and a
`num_threads` other than 1 logs a warning and runs sequentially.

```json
{
  "slam": { "num_threads": 4 }
}
```

A leftover `slam.backend` key or top-level `sycl` block is rejected with an error
naming `slam.num_threads`: a SYCL back end was tried in November 2026 and removed,
because it was slower and a very large dependency.

### Registration metric

`slam.registration_metric` (optional) selects the residual of the scan
registration: `"point_to_plane"` (default, the distance of a scan point to the
plane through its map correspondence) or `"point_to_point"` (the 3D distance to
the correspondence itself; no surface normals are estimated). An unknown value
is rejected. It applies to the per-scan registration in mapping and to tracking
in localization mode, not to the initial alignment, the loop verification or
`register_scans`, which stay point-to-plane. `bench_slam --metric` overrides it.

Keep the default. The rest of the system was tuned for it:

- `point_to_point` was faster, but ended 0.36 m from the origin on `full-house`,
  against 0.013 m (figures in `docs/engineering_notes.md`,
  "Registration metric").
- The IMU weight and the localization Lost / recover thresholds were tuned for
  point-to-plane. With `point_to_point` the fit RMS is a 3D point distance, so
  it is larger.
- The trust sigmas are those of the point constraints and are not comparable
  between the metrics. A point fixes all three translation axes, so the
  translation structure is always 1/3 and `poorly_constrained` cannot report a
  free direction of translation (a corridor).

### Strategy

`slam.strategy` (optional) selects the estimator: `"odometry"` (default, the
LiDAR-inertial odometry alone) or `"pose_graph"` (the same odometry plus a
keyframe pose-graph back end with loop closure). An unknown value is rejected.
The optional top-level `pose_graph` block is read only for `pose_graph`; every
key is optional. The keyframes' mini maps (and the voxels a keyframe owns, which
form the published map) are thinned at `map.resolution` and keep up to
`map.max_points_per_voxel` points per voxel (1 keeps a centroid, more keep the
first raw points); there are no separate keys for them, and
`mini_map_voxel_size` or `max_points_per_voxel` in `pose_graph` are rejected as
unknown keys:

| Key | Default | Meaning |
| --- | --- | --- |
| `keyframe_distance` | 0.5 m | movement that opens a new keyframe |
| `keyframe_angle` | 0.26 rad | rotation that opens a new keyframe |
| `keyframe_max_interval_s` | 0 (off) | closes a keyframe after this long, even when still |
| `loop_search_radius` | 2.0 m | loop candidates within this distance |
| `loop_min_separation` | 10 | keyframes skipped as recent neighbours |
| `loop_submap_keyframes` | 2 | neighbours on each side of a candidate in the verification target |
| `loop_max_rms` | 0.05 m | loop accepted only at or below this RMS |
| `loop_min_matched_fraction` | 0.6 | loop accepted only at or above this matched fraction, in (0, 1] |
| `loop_sigma_translation` / `loop_sigma_rotation` | 0.02 m / 0.005 rad | loop edge noise |
| `odometry_sigma_translation` / `odometry_sigma_rotation` | 0.05 m / 0.01 rad | odometry edge noise |
| `optimizer_iterations` | 20 | pose-graph optimizer iterations |
| `synchronous` | false | run the back end inline (deterministic replays) |

### Mode (`slam.mode`)

`slam.mode` (optional) is the start mode: `"mapping"` (default: the map is built
from the scans with the strategy above) or `"localization"` (a given map is
loaded and frozen, and every scan is only registered against it; the pose is in
that map's frame). An unknown value is rejected with an error naming both. The
strategy is the mapping strategy and stays a separate key: it is ignored while
localizing and used again after a switch back to mapping. The mode can change at
runtime (the `SetMode` request, `bench_slam --switch`; see "Localization",
"Switching at runtime"). The user guide for a localization start is the section
"Localization" below.

What each combination does:

| Mode + strategy | Map written? | Pose frame | Published | Loop closure |
| --- | --- | --- | --- | --- |
| `mapping` + `odometry` | Yes: every scan is inserted into the registration map (bounded by `map.max_range` / `map.max_voxels` when set); what it keeps is the published map | The odom frame, which is the map frame here: the sensor's pose at the start of the session, z up. It drifts and is never corrected | The pose per IMU sample, the transformed scan, one map increment per scan (`StreamMap`); no keyframes | None |
| `mapping` + `pose_graph` | Yes, as above, plus keyframes: the published map is the voxels each keyframe owns | Estimated in the odom frame and published in the map frame (`T_map_odom` is applied on the output side); loop closures correct it | The pose and the transformed scan in the map frame, the keyframe-owned map (re-sent after an optimization, `StreamMap`) and the keyframes with their poses (`StreamKeyframes`) | Yes, within the session |
| `localization` | No: the loaded map is frozen (a write throws) and no scan is inserted | The frame of the loaded map, i.e. of the session that made it. There is no odom frame and no `T_map_odom` | The map once, at start (`StreamMap` chunks of at most 65536 points, no increments after that); the pose and one transformed scan per processed scan; no keyframes | None; `slam.strategy` is ignored |

A localization start needs a `map` and `imu` and `lidar` on; a mapping start
needs no map. `mslam` and `bench_slam` load the map (a PLY, with the provenance
warnings of its header and a warning when its dominant horizontal surface is not
facing +z), publish it once, wait for the sensor to be still, align the still
scans to the map, and then register every scan against the frozen map: nothing
is added to the map or to the pose graph. The trajectory file of a localization
run (`trajectory.tum`) says `frame = map (localized against <file>, frozen)` with a
hash of the map file's bytes (FNV-1a 64, not cryptographic).

The optional top-level `localization` block is parsed and validated in every
mode (unknown keys are rejected, so a typo is found before a switch needs the
block). Validation (`validateLocalization`, also run after the command-line
overrides): every value finite, the sigmas >= 0, the counts >= 1, the fractions
in [0, 1], the RMS gates, the stillness thresholds and the timeout > 0, the
recover gates at least as strict as the lost ones, and for the `init_*` search
keys the sizes, steps and gates > 0, `init_max_refinements` >=
`init_refine_candidates`, `init_uniqueness_ratio` >= 1, `init_fine_voxel` <=
`init_coarse_voxel` and the two information thresholds >= 0. The errors name
`localization.<key>`.

The initial-alignment defaults (`init_*`) were set from measurements
(docs/localization_history.md, "Step 0b"): the success rate per hint error, the
gates and the search sizes. The **Lost and recovery values (`lost_*`,
`recover_*`, `lost_timeout_s`) are untuned defaults**: they sit just outside the
per-scan fit of the five mapping recordings, and the only real Lost case
measured is `full-house-fast` in the `full-house` map, where the sensor leaves
the mapped area (docs/localization_history.md, Step 4e).

| Key | Default | Meaning |
| --- | --- | --- |
| `map` | none | PLY of the map, in the frame of the session that made it; a relative path is relative to the config file's directory, and one that begins with `~` is refused |
| `initial_pose` | `[0, 0, 0, 0]` | where the sensor starts in the map frame: `[x, y, z, heading]` (m, rad; exactly 4 numbers) |
| `initial_position_sigma` / `initial_heading_sigma` | 0.5 m / 0.26 rad | the hint's search window |
| `init_scans` / `init_attempts` | 10 / 3 | scans in the still window; windows tried before waiting for a pose |
| `init_min_matches` / `init_min_matched_fraction` / `init_max_rms` | 1000 / 0.95 / 0.02 m | gates of the initial alignment |
| `still_max_gyro` / `still_max_accel_deviation` / `still_motion_samples` | 0.05 rad/s / 0.5 m/s^2 / 5 | the sensor is still while the gyro norm and the distance of the scaled specific force's norm from g stay below the thresholds; this many contiguous samples above one count as motion |
| `init_coarse_resolution` / `init_coarse_max_points_per_voxel` | 0.5 m / 8 | the coarse map of the initial alignment: a second voxel map of the same points (first N per voxel in file order) |
| `init_coarse_gate` | 1.0 m | coarse ICP gate; the coarse map's search radius is `ceil(gate / resolution)` voxels, clamped to 1..8 (a warning when clamped) |
| `init_coarse_voxel` / `init_fine_voxel` | 0.1 m / 0.05 m | thinning of the init window (VoxelGrid centroids) for the scoring and the coarse stage, and for the fine stage (fine <= coarse) |
| `init_fine_gate` | 0.3 m | fine ICP gate and fit gate (the fine map keeps its own `map.search_radius`) |
| `init_reg_iterations` / `init_optimizer_iterations` | 30 / 5 | ICP rounds per stage, optimizer iterations per round |
| `init_heading_step` / `init_position_step` | 0.5236 rad / 1.0 m | spacing of the candidate headings (a full circle when the sigma needs it) and positions |
| `init_max_candidates` | 100 | more candidates than this: the search is refused (`search_too_large`) |
| `init_refine_candidates` / `init_max_refinements` | 3 / 6 | distinct coarse results wanted / coarse ICPs at most (>= the first) |
| `init_separation_distance` / `init_separation_angle` | 0.25 m / 0.1745 rad | two results are distinct beyond either |
| `init_uniqueness_ratio` | 1.5 | the runner-up's RMS must exceed this times the best RMS (>= 1) |
| `init_min_translation_information` / `init_min_rotation_information` | 0.03 / 0.1 m^2 | degeneracy: smallest eigenvalue of the translation / rotation block of the point-to-plane information per matched point |
| `lost_min_matched_fraction` / `lost_max_rms` / `lost_scans` | 0.5 / 0.08 m / 5 | lost after this many consecutive scans below the fraction or above the RMS (untuned) |
| `recover_min_matched_fraction` / `recover_max_rms` / `recover_scans` | 0.7 / 0.05 m / 5 | back to tracking after this many scans passing gates at least as strict (untuned) |
| `lost_timeout_s` | 10 s | lost this long, then wait for a pose (untuned) |

```json
{
  "slam": { "mode": "localization", "strategy": "odometry" },
  "localization": { "map": "maps/house.ply", "initial_pose": [0, 0, 0, 1.57] }
}
```

## Docker

Build and run from the repository root:

```bash
docker build -f deployment/Dockerfile --build-arg MSLAM_COMMIT=$(git rev-parse HEAD) -t mslam .
docker run -it --rm -v ./config/:/config/ mslam mslam -c /config/mslam.jsonc
```

If you want a custom configuration, mount your JSON file into the container and
pass that path with `-c`. `MSLAM_COMMIT` tells the image its commit, which saved
runs name: the build does not see `.git`, and without the argument they say
`unknown`.

To keep the runs ("Saving a run"), mount a folder for them. The program runs in
`/app`, so `"runs_folder": "runs"` is `/app/runs`. `docker stop` during a run saves
it, but kills the program after 10 s, so give it longer. Most of that time goes into
the surface normals of the map, on one thread: 12 to 16 s on a Pi 5 or a Jetson Orin
Nano for an outdoor map of 1.8 million points, 0.3 s for the 150,000 points of
`living_room_garden`.

```bash
docker run -it --rm --stop-timeout 120 -v ./config/:/config/ -v ./runs/:/app/runs/ \
    mslam mslam -c /config/mslam.jsonc
```

The time in the names of the folders is UTC in the container unless you pass a zone
(`-e TZ=America/Fortaleza`). To start a run at once, without a viewer, add
`--save-run runs/2026-12-25-house`.

The image is built with the `gcc` preset unless `PRESET` says otherwise, with
oneTBB (`libtbb12` in the runtime stage), so `slam.num_threads` can use several
threads. To tune it for a machine, pick `jetson-orin-nano` (Jetson Orin Nano,
Super included; Cortex-A78AE) or `pi5` (Raspberry Pi 5; Cortex-A76):

```bash
docker build -f deployment/Dockerfile --build-arg PRESET=jetson-orin-nano -t mslam .
```

mslam runs on the CPU only, so the container needs no GPU access. The presets
need GCC 16, which JetPack does not ship: build in this image, not with the
Jetson's own toolchain.

For the Python viewer client.
```bash
docker build -f deployment/DockerfileViewer -t mslam-viewer .
docker run --rm -it mslam-viewer --server-addr <address>
```

With `"camera": true` in mslam's config the viewer also shows the camera image,
relayed by the SLAM server, so it needs no access to the sensor server.
`--camera <host:port>` reads it from a sensor server directly instead
(`client/README.md`, "Camera"). With `"remote_scanner": "local"` mslam has no
camera to relay.

### The whole stack on a Raspberry Pi

`deployment/docker-compose.yml` runs everything the robot needs: the PTP master
for the Mid360 (on `eth0`), msensor's `sensor_publisher`, mslam and the viewer. The
Pi needs that file and `deployment/config/` only, and pulls the images from the
registry. Build and push them from this repository, msensor's included (from the
submodule):

```bash
docker compose -f deployment/docker-compose.yml build --push msensor mslam mslam-viewer
```

Then copy the folder to the Pi and start it:

```bash
scp -r deployment pi@<address>:
ssh pi@<address> 'cd deployment && docker compose pull msensor mslam mslam-viewer && docker compose up -d'
```

`config/msensor_config.json` and `config/mid360_config.json` configure the
sensors, `config/mslam.jsonc` the SLAM, which reads them at `localhost:50051`.
Copying again overwrites configs edited on the Pi. For mslam alone on another
machine, point `remote_scanner` at the Pi and run `docker compose up -d mslam`.

After a start `mslam` waits for Start in the viewer (port 8080). The runs are saved
in `deployment/runs/` on the Pi.

## Running playback

Replay a recording by running the replay server (from `msensor`) and pointing
the SLAM at it as a remote sensor server:

```bash
# Terminal 1: serve the recording (speed 1.0 = real time, 0 = as fast as possible)
./build/gcc/playback_publisher -f test/data/living_room_garden.pbscan -s 1.0 -p 50051

# Terminal 2: run SLAM against the replay server
./build/gcc/mslam -c config/mslam.jsonc   # with remote_scanner set to 127.0.0.1:50051

# Terminal 3: the viewer (http://localhost:8080). Press Start there, then Space in terminal 1
uv run slam_client
```

`mslam` waits for Start. To begin at once, without a viewer, add `--save-run
<new folder>`.

`playback_publisher` arguments:

- `-f, --file <file>` the recorded `.pbscan` to replay.
- `-s, --speed <x>` playback speed multiplier (`1.0` = real time, `0` = unlimited).
- `-p, --port <port>` gRPC listen port (default `50051`).
- `-a, --autoplay` start immediately instead of waiting for Space (useful for
  Docker, CI, and background processes without interactive stdin).

Playback starts paused unless `--autoplay` is supplied. Use Space to toggle
play/pause, `r` to rewind and pause, Right Arrow to double the speed, and Left
Arrow to halve it (down to 0.125x). Speed `0` means unpaced; Left Arrow changes
that to 64x. Ctrl-C stops the server. The server stays open at end-of-file, and
the run goes on with no incoming scans. To play it again, press Stop and Start in
the viewer, then `r` and Space. Keyboard controls require stdin to remain open;
use `--autoplay` for non-interactive playback.

Set `remote_scanner` to `"local"` in the SLAM configuration to use a local
Mid360. Its enable flag, SDK config path, and scan accumulation count are read
from `config/msensor_config.json` (or the `msensor_config.json` beside the
SLAM config passed with `-c`). Relative Mid360 config paths are resolved
relative to that file. The repository's sensor configs are installed alongside
the SLAM config.

If the gRPC connection drops, the remote client retries while the SLAM loop
continues running. This lets playback resume after a server restart.

### `mslam` options

```
mslam [-c config.jsonc] [--mode mapping|localization] [--map map.ply]
      [--initial-pose x,y,z,heading] [--save-run folder] [-h]
```

After its launch `mslam` waits for Start, unless `--save-run` is given. Ctrl-C
(SIGINT/SIGTERM) ends it, and saves the run that is going on.

- `-c, --config <file>` the JSON configuration.
- `--mode <mapping|localization>` overrides `slam.mode`.
- `--map <file.ply>` is the map to localize in, or a saved run folder with one
  (its `map.ply`): it overrides `localization.map` and implies `--mode
  localization` (an error with `--mode mapping`). A relative path is relative to
  the working directory, unlike the one in the config file.
- `--initial-pose <x,y,z,heading>` overrides `localization.initial_pose` (four
  finite numbers, m and rad, in the map frame); an error unless the start is
  localization.
- `--save-run <folder>` start a run at once, without waiting for a viewer, and save
  it as this new folder when it ends: at Ctrl-C, or at Stop in a viewer. It includes
  the raw sensor data (see "Saving a run"). It needs `-c`, because the folder keeps
  a copy of that file, and refuses a folder that exists. Runs started in the viewer
  afterwards go to `runs_folder`.
- `-h, --help` the usage text.

The options override the config file whatever their order, and the localization
block is validated after them. With a localization configuration the map is read
once at launch, to check it: an unreadable or empty one is `error: ...` and exit
code 1. Every Start reads it again. The exit code is also 1 if the last run could
not be saved.

## Localization

`mslam` can run against a map made earlier: the map is loaded and frozen, the
sensor is placed in it once, and every scan is then only registered against it.
Nothing is added to the map and the pose is in the map's frame. This section is
the user guide. The design is in `docs/arch.md` ("Localization", "Switching
modes"); the measurements and the history are in `docs/localization_history.md`.
The configuration keys are in "Configuration", "Mode (`slam.mode`)".

### Making a map

A map is a PLY file in the frame of the mapping session (see "The origin and the
map frame" below). Make it with the same configuration you will localize with.
The recommended way is a pose-graph run: its map is loop-corrected and has each
voxel once.

```bash
# 1. Map a recording and save the map (offline, deterministic).
build/gcc/test/bench_slam test/integration/mslam_pose_graph.jsonc \
    test/data/living_room_garden.pbscan 1 --save-map map.ply
# 2. Localize the same recording in it, starting where the mapping session started.
build/gcc/test/bench_slam test/integration/mslam_pose_graph.jsonc \
    test/data/living_room_garden.pbscan 1 --map map.ply --initial-pose 0,0,0,0 \
    --tum loc.tum
```

The first command prints `map: map.ply points=90108 size=2523994 bytes`. The second
prints a `localization:` line (`state=tracking`, `accepted_at_scan=10
confirmed_at_scan=11`, `tracked=1119 lost=0`, the map's points and voxels, the hash
of the file and the final pose) and a `localization alignment:` line
(`reason=accepted matched=100.0 % rms=6.17 mm`, about 21 ms). The final pose of
the second command is `0.043353108 -0.000556181 0.000379295` (m; dev container,
aarch64, GCC 16, 2026-12-28; the last digits depend on the compiler and CPU).

The same two steps live, with a replay server standing in for the sensor
(`remote_scanner` of the configuration points at it; see "Running playback"):

```bash
# Terminal 1: the replay (or the real sensor server)
build/gcc/playback_publisher -f test/data/living_room_garden.pbscan -s 1 --autoplay
# Terminal 2, started first: map. Ctrl-C at the end saves the run, with its map.
build/gcc/mslam -c config/mslam.jsonc --save-run runs/house
# Terminal 2 again, after restarting the replay: localize in the map of that run.
build/gcc/mslam -c config/mslam.jsonc --map runs/house --initial-pose 0,0,0,0 \
    --save-run runs/house-again
```

Or leave out `--save-run` and use Start and Stop in the viewer. Start the run
before the replay and keep the sensor still at the start: the initialization needs
a still window (the first 3 s of this recording are still). Checked 2026-12-14
(dev container, replay at speed 1, `config/mslam.jsonc`): the mapping run wrote
143749 points and 1087 trajectory rows for the 1129 scans (a live run drops
scans); the localization run accepted its first window (matched 100.0 %, RMS 10.4
mm) and tracked to the end.

What the file is:

- A binary little-endian PLY, `x y z intensity nx ny nz` as floats, that the viewer
  in `viewer/` and `readPlyPointCloud` read. With the pose graph the points are the
  keyframe-owned voxels in the map frame; with `odometry` they are the registration
  map's increments in the odom frame (the frame of the session's start, but
  uncorrected: the map carries the odometry's drift).
- `nx ny nz` is the surface normal at the point, `0 0 0` where the map has too few
  points around it. Localizing with the same `map.resolution`,
  `map.max_points_per_voxel` and `map.search_radius` takes them from the file.
  Else, and for a file without them or whose points or normals another program
  changed, they are computed as needed. The log says which. While localizing, the
  poses are the same either way; after a switch to mapping they can differ by
  millimetres (a point keeps the normal it has, and one without gets it later,
  from more neighbours).
- `comment mslam <key> = <value>` header lines record how it was made: the format
  version, the strategy, the frame (`map` or `odom`), `map.resolution`,
  `map.max_points_per_voxel`, `map.search_radius`, the version of the rule that
  computes a normal (`normals.version`), a hash of the points and normals
  (`normals.hash`), the preprocessor settings that shape the points (voxel size and
  filter, minimum distance, minimum intensity, point rate, deskew and its
  translation), the recording and the configuration path. Readers that skip unknown
  header lines ignore them.
- `--save-run` keeps the same map with everything else the run made, and `--map`
  takes that folder as well ("Saving a run").
- Another source works too: a dense cloud (`dense_cloud`, thin it first with
  `--voxel`, since the first `map.max_points_per_voxel` points of each voxel in
  file order are kept at load), a merged cloud from `register_scans -o`, or any
  PLY whose frame is z up. Such a file has no provenance lines, so nothing is
  compared.

Use the same preprocessing for mapping and for localizing (`min_intensity`, the
voxel size, `min_distance_to_center`, `deskew` and its translation, and
`map.resolution` / `map.max_points_per_voxel`): the map's points went through
it, and a scan filtered differently does not look like the map. On load the
program compares those settings with the PLY's comments and logs one warning per
difference (`min_intensity: the map was made with 50, the configuration has 0`);
`points_per_second` is not compared. It also checks the floor: a warning when
the dominant near-horizontal surface is more than 10 deg from +z, or when fewer
than 5 % of the planar voxels are near-horizontal. Both are warnings only.
Measured effect of a mismatch (docs/localization_history.md, Step 8): a map made
with `min_intensity` 50 and a run with 0 ended `low_matched_fraction` (86.7 %
matched).

### The origin and the map frame

The map frame is the mapping session's start pose: its origin is the sensor's
position when the session started, its x axis the sensor's heading then, and z is
up when that session started level (the accelerometer sets roll and pitch). The
localizer relies on z being up: it takes roll and pitch from gravity, so a map
from a tilted start, or from another tool, must be rotated into a z-up frame
first (the "Tilted start" open issue in `AGENTS.md`; the floor check above warns
about the common cases).

The sensor does not know where it is in the map; you tell it, roughly:

- `initial_pose` = `[x, y, z, heading]` in the map frame (m, rad). The default
  `[0, 0, 0, 0]` is the mapping session's own start. Heading is the direction of
  the sensor's x axis in the map's horizontal plane, counter-clockwise from the
  map's x axis (`atan2(R(1,0), R(0,0))`). It is not the `rz` of the pose that
  mslam prints, which is an Euler angle in `Rx * Ry * Rz`. Roll and pitch are never
  given: they come from the accelerometer.
- `initial_position_sigma` (0.5 m) and `initial_heading_sigma` (0.26 rad, 15
  deg) are the window the alignment searches around the hint: a grid of
  candidate headings (every `init_heading_step`, 30 deg; a sigma of pi or more
  is a full sweep) and positions (every `init_position_step`, 1 m). Measured
  (docs/localization_history.md, Step 0b, simulator and recordings, hints off in
  x and y and in heading only): with the default window a hint within 0.5 m and
  15 deg was found in 125 of 126 runs and within 1 m in 53 of 56; with a window
  of 1.5 m and pi every hint tried (up to 2 m and 180 deg) was found in 713 of
  714 runs. A wider window costs time (60 candidates took 0.8 s at 1 thread in
  the dev container, a single candidate about 0.1 s) and more than
  `init_max_candidates` is refused. Give a heading you are sure of within 15
  deg, or widen the window.
- z is taken as given: the ICP refines it, but a z error was not measured
  (the hints of the measurements were in x, y and heading). The viewer cannot give
  a z, so `SetPose` without one keeps the current z.

### Command line

`mslam` (`mslam -h` prints this):

```
mslam [-c config.jsonc] [--mode mapping|localization] [--map map.ply]
      [--initial-pose x,y,z,heading] [--save-run folder] [-h]
```

`bench_slam` (the options of a localization run; the full list is in
"Benchmark"):

```
bench_slam config.jsonc recording.pbscan [repeats] [--mode mapping|localization]
      [--map map.ply] [--initial-pose x,y,z,heading] [--switch scan=mode[,scan=mode...]]
      [--tum out.tum] [--trajectory out.csv] [--threads n]
```

- `--map` names the map (a PLY or a saved run folder) and implies `--mode
  localization` (an error with `--mode mapping`); `--initial-pose` needs a
  localization start. Each overrides its key of the configuration whatever the
  order, and the `localization` block is validated afterwards. An unreadable or
  empty map, or a bad option, is `error: ...` and exit code 1.
- `--switch` (`bench_slam` only) switches the mode at given scans of a replay (see
  "Switching at runtime").
- `--tum` writes the trajectory in the map frame, as the `trajectory.tum` of a saved
  run has it (see "Trajectory export (TUM)").

Other tools for localization:

- [`bench_align`](#bench_align-the-localization-starts-initial-alignment): the
  initial alignment alone, offline, from a hint, with a grid mode for success
  rates.
- [`bench_coverage`](#bench_coverage-how-much-of-each-scan-lies-on-a-map): how much
  of each scan lies on a map, to tell "the sensor left the mapped area" from "the
  tracking failed".
- `test/localization_basin.py` (Step 0a, stdlib Python): the basin of convergence of
  a recording's first scans in a map, driving `register_scans`; `sweep`,
  `summarize`, `overlap`. `test/localization_align.py` drives `bench_align --grid`
  (Step 0b).
- `test/localization_truth.py` (macOS host, `uv run --project simulator python
  test/localization_truth.py [--check] [--perturbed] [--record]`): localization
  against the simulator's ground truth (see "Accuracy" and `simulator/readme.md`,
  "Localization against truth").

### States

The localizer is a state machine; its state is in `GetStatus`, in every `Pose3D`
and in the viewer.

| State | Pose published | Transformed scan | Rows in the TUM file |
| --- | --- | --- | --- |
| Initializing | the prior, constant: the hint's x, y, z and heading with roll and pitch from the window's mean specific force (level before the first sample), once per scan | the scan at the prior, so the misalignment is visible | none until the acceptance is confirmed, then one per scan of the window at the accepted pose |
| Tracking | the estimate, per IMU sample | the scan at the estimate | one per scan |
| Lost | the estimate, per IMU sample, flagged `LOST` | the scan at the estimate | one per scan |
| WaitingForPose | the last good pose (the prior if there was none), frozen, once per scan | the scan at that pose | none |

**Initializing.** The estimator is not touched; every scan is still taken from the
IMU synchronizer. The sensor must be still for `init_scans` scans (10, about
0.5 s): the window restarts when the gyro norm or the specific force's distance
from 1 g stays above its threshold for `still_motion_samples` samples, when two
IMU samples are more than 100 ms apart, or when a scan brings no IMU sample. A
restart is not an attempt, so a sensor that keeps moving stays in Initializing
(it does not time out). A full window is thinned, scored on the coarse map for
every candidate of the search window, and the best distinct ones (3, at most 6
coarse ICPs) are refined with point-to-plane ICP on the coarse and then the fine
map. The best result is accepted only if its fresh fit passes the three gates
(`init_min_matches`, `init_min_matched_fraction`, `init_max_rms`), no distinct
result fits almost as well (`init_uniqueness_ratio`), and the scene constrains all
six degrees of freedom (`init_min_*_information`). On acceptance the estimator
starts at that pose with zero velocity and the state is Tracking, but the
acceptance is provisional: the next scan must still be still, and only then are
the rows of the window written. If the sensor moves first, the acceptance is
discarded and the localizer is Initializing again. A rejected window is attempt n
of `init_attempts` (3); after the last one the state is WaitingForPose.

Every alignment ends with a reason code, in the order the checks run: `accepted`;
`too_few_points` (the thinned window has fewer than `init_min_matches` points);
`no_gravity` (the specific force gives no orientation); `search_too_large` (more
than `init_max_candidates` candidates); `no_convergence` (no refinement found a
single correspondence); `too_few_matches`; `low_matched_fraction`; `high_rms`;
`ambiguous` (a distinct runner-up fits almost as well, for example a square room
with a full heading sweep); `degenerate` (the scene does not constrain the pose,
for example a bare floor or a long corridor). A symmetry outside the heading
window is not seen: a square room is accepted with a window of one heading.

**Tracking.** The normal per-scan path (predict, deskew, register against the
frozen map, publish) with no insertion, no pruning, no back end and no map
increment. After each scan the fit (`Slam::lastFit()`, a cheaper figure than the
alignment's fresh fit, so the gates do not transfer) is checked: `lost_scans` (5)
consecutive scans with a matched fraction below `lost_min_matched_fraction` (0.5)
or an RMS above `lost_max_rms` (0.08 m) make the state Lost.

**Lost.** Tracking goes on from the IMU prediction, and the pose is flagged. After
`recover_scans` (5) consecutive scans that pass the stricter recover gates
(0.7, 0.05 m) the state is Tracking again; after `lost_timeout_s` (10 s) it is
WaitingForPose. **A Lost pose usually cannot recover by itself** (Step 4e): while
the sensor is outside the mapped area the estimator keeps registering against a
map it is not in and the pose diverges (`full-house-fast` in the `full-house` map:
0.2 m at scan 1000, 14 m at scan 1150), so when the sensor is back inside the map
the pose is nowhere near it and the recover gates are never met. The way back is a
pose from outside: `SetPose`.

**WaitingForPose.** Nothing is registered or predicted, scans are ignored, and the
last good pose stays published. Only `SetPose` leaves it: a new hint, and the window
restarts. Stop and Start localize again too, from the configured hint and as a new
run.

### Switching at runtime

`SetMode` switches between mapping and localization while mslam runs, both
directions (`SlamPipeline::setMode()`, applied between two scans; the RPCs, their
errors and the clients are in "Control requests (`SetPose`, `SetMode`) and the
localization status" and `client/README.md`, "Localization controls"). A config
that starts in localization can switch to mapping, and a mapping start can switch
to localization.

- **Mapping to localization** freezes the map the session has published: with the
  pose graph the loop-corrected keyframe map, with `odometry` every published
  increment (not the pruned registration map). With the pose graph the back end is
  finished first (the last keyframe joins and the loops close), which can move the
  published pose by a few millimetres (2.7 mm / 3.1 mrad on `living_room_garden`,
  2026-12-14); that is the only pose step a switch can make. The estimator moves
  into the map frame and tracking goes on from the current pose: no window, no
  stillness needed, state Tracking at once. Nothing is re-published and the map
  epoch stays.
- **Localization to mapping** unfreezes the same map and goes on mapping into it
  from the current pose, in the same frame, with the configured strategy. With the
  pose graph the keyframes start at the switch and everything published before is a
  fixed background: no loop closes against it and it is never corrected.
- A switch to the current mode is a no-op that returns OK. It is **refused** with
  the IMU or the LiDAR off (`FAILED_PRECONDITION` at the call), to localization
  while the first 10 scans still seed the map or when nothing has been published,
  and to mapping unless the localizer is Tracking with its acceptance confirmed
  (Initializing, Lost and WaitingForPose have no trustworthy pose to map from).
  The reason is returned.
- Offline, `bench_slam --switch 800=localization,1000=mapping` replays a recording
  with the switches before the given 1-based scans. Measured 2026-12-14 on
  `living_room_garden` with `mslam_pose_graph.jsonc` at 1 thread: the frozen map
  of 87772 points in 37185 voxels was built in 3.3 ms, the pose steps were 2.697
  mm / 3.068 mrad at the first switch and 0.000 at the second, and the final pose
  was `0.043819816 -0.001097408 0.000904783`. A switch to mapping needs a
  Tracking localizer: `400=localization,800=mapping` is refused on this
  recording, because the walk leaves the 400-scan map.
- The run goes on in the same folder: Stop saves both parts as one run, and `modes`
  in its `run.json` says which part was localization. The next Start begins in the
  configured mode again, whatever this run was switched to.
- A live run equals the synchronous replay bit for bit when the requests are
  applied at the same scans (`SlamLocalizationSwitch`).
- From the client: `client/tools/set_mode.py` and the viewer's Mode buttons (there
  during a run, in both modes; see `client/README.md`).

### The real-time deadline (MSLAM-REQ-005)

MSLAM-REQ-005 says that a scan's processing shall not exceed one sampling interval
(48 ms) and that no scan shall be dropped because the previous one overran. For
localization it is read for the **Tracking** state only. Four things are exempt:
the Initializing alignment, which runs inside one scan's processing (about 30 ms
for a hint inside the window; a full sweep of 60 candidates 0.8 to 0.9 s at 1 thread
and 0.4 s at 4, dev container, Pi 5 not measured); WaitingForPose, which tracks
nothing; the Lost timeout; and the synchronous build of the frozen map at a switch
to localization, which runs between two scans (3.3 to 12 ms here, longer for a
larger map). Live, the input queue drops the scans that arrive while an alignment
or a build runs. That is why the sensor must be still for the init window and until
the first tracked scan, and an IMU stall of about 5 s overflows the IMU queue.

### The `GetMap` limit

`GetMap` sends the whole map in one gRPC message, and the server's message limit
is 64 MiB (`g_max_grpc_message_size`, `SlamServer.cc`): above that the call fails.
A point takes about 13 bytes (measured on the `living_room_garden` map), so that
is about 5 million points, and a client with gRPC's default 4 MiB receive limit
already fails at about 320,000 points. Use `StreamMap` (chunks of at most 65536
points by default, 200,000 at most; the viewer does): a localization start
publishes the loaded map once through it, as chunks of at most 65536 points. The
`map.ply` of a saved run and `bench_slam --save-map` are not subject to the limit.

### Accuracy

There is no ground truth on the real recordings, so what is known is:

- **Simulator, against ground truth** (noise-free, a box world, a map built from the
  exact poses; `uv run --project simulator python test/localization_truth.py
  --check`, about 30 s, measured 2026-12-14). `two_rooms_relocalize` in the truth
  map with the true start hint (`mslam_sim.jsonc`): accepted at scan 10, no Lost
  scan, 799 rows after the init window; position error: initialization 0.10 mm,
  mean 0.47 mm, RMS 0.74 mm, max 7.90 mm (the fifth tracked scan, a start-up
  transient with the sensor still), final 0.14 mm; rotation mean 0.08 mrad, max
  0.98 mrad. In the SLAM-built map of the loop (pose graph): mean 0.85 mm, max
  6.86 mm, rotation mean 0.14 mrad. Mapping the same scene gets mean 0.67 mm (the
  same preprocessing) to 2.32 mm (the integration config), max 13.8 to 22.9 mm.
  Hints off by up to 0.5 m and 15 deg (18 of them) end with the same error. The
  bound `--check` enforces for the first run: accepted, no Lost scan, init error
  at most 1 mm, mean position error at most 1.5 mm, max at most 12 mm, mean
  rotation error at most 0.3 mrad. For scale, MSLAM-REQ-007 asks 0.05 m and 5 deg
  on reference recordings with ground truth; this only bounds the noise-free
  simulator.
- **Self-localization on a real recording.** `living_room_garden` in its own
  pose-graph map: accepted at scan 10, confirmed at 11, 1119 tracked, 0 Lost.
  Its rows deviate from the mapping run's by a median of 4.4 mm / 1.1 mrad, p99
  36 mm / 12 mrad, max 50 mm (2026-12-28; rounding alone moves the p99 between 30
  and 41 mm). That is not a localization defect (docs/localization_history.md,
  Steps 4d and 4e): the odometry and pose-graph mapping rows differ from each
  other by up to 52 mm in the same stretch, which is loosely constrained, and both
  trajectories fit the frozen map equally well.
- **Another session, same house** (docs/localization_history.md, Step 4e): in
  the `full-house` map, `living-room-v2` is accepted at scan 10 (RMS 8.1 mm),
  tracks 1465 scans and ends Tracking; `full-house-fast` is accepted at scan 10
  and then leaves the mapped area (Lost at scan 1001, WaitingForPose 10 s later).
  `living_room_garden` in the `full-house` map is rejected in 3 windows
  (`low_matched_fraction`), which is right: the two places do not overlap.
- **Outside the map the state can be wrong.** A Lost pose runs away, and where it
  happens to fit other walls it is reported as Tracking again: on the walk above in
  15 of 64 runs that differ only by rounding, 3 to 5 m off, for 1 to 17 s
  (2026-12-28). After Lost, check the pose before you use it.
- **Gates.** Over a grid of 2040 alignments (10 recording pairs, 102 hints, 2
  windows) the defaults accepted no wrong pose; with the earlier gates (0.03 m,
  0.8) 31 simulator runs were accepted wrong. All of this is measured on the
  recordings and the simulator listed, so treat the gates as measured, not
  guaranteed.
- **Speed.** At 1 thread in the dev container (minimum of 5 interleaved runs,
  2026-12-28) `living_room_garden` is localized in its own map in 1092 ms (1129
  scans), against 1161 ms for the odometry run and 1765 ms for the pose-graph
  mapping run.

### Limits

- **The map frame must be z up** (see above): maps from a tilted start or another
  tool need a transform first.
- **Changed scenes** (moved furniture, people): there is no robust loss, and
  only the gate rejects outliers. A Huber or Cauchy loss was tried on the
  aligner: on the recordings available, which have hardly any changed surface,
  it neither helped nor hurt the accepted pose and it narrowed the RMS gap to
  the wrong results (docs/localization_history.md, Step 0b); it is off and not a
  config key.
- **Unmapped areas** end in Lost and then WaitingForPose (`full-house-fast` above),
  and only `SetPose` brings the pose back.
- **The sensor must be still** for the init window (about 0.5 s) and until the first
  tracked scan, and a window that keeps seeing motion never completes.
- **Self-similar places and degenerate views.** A square room, a corridor, or a
  window that sees mostly floor and ceiling is rejected as `ambiguous` or
  `degenerate` only inside the search window. The gate is a property of the scene's
  horizontal surfaces: in the simulator, with `min_intensity` 50 the start view of
  `two_rooms_relocalize` has a translation information of 0.0252 against the 0.03
  gate and is rejected as `degenerate`, which is why the simulator runs use
  `test/integration/mslam_sim.jsonc` and `mslam_sim_pose_graph.jsonc` (the
  integration configs with `min_intensity` 0, the map built with the same value).
  Real recordings are unaffected (0.19 to 0.24 at 50).
- **Place-alikes.** The room of a different recording can match 93 % or more of the
  window at 38 mm RMS or more; only the RMS gate (0.02 m) rejects it. The matched
  fraction alone does not separate the cases (Step 0b). The fine map's reach is the
  configured `map.search_radius` (1 voxel, 0.1 m in the integration configs), so the
  0.3 m `init_fine_gate` is only honoured at a radius of 3; the margins of the RMS
  gate were measured with the radius 1 of the configs.
- **Large maps.** Memory is voxels x `map.max_points_per_voxel` x 28 B (a point and
  its normal) for the fine map, plus the coarse map, the hash tables and the
  published chunks. A map of 1.8 million points (51 MB) loads in about 0.4 s in the
  dev container; the Pi 5 was not measured.
- **A loaded map extended by a switch** is a fixed background: no loop closes
  against it and it is never corrected. Multi-session mapping (merging graphs) is not
  supported.
- **The Lost and recover values are untuned** (see "Mode"). The one measured Lost
  case is `full-house-fast` in the `full-house` map.
- **Start-up** needs the hint inside the search window; there is no global search
  (the whole map from no hint) yet.

## Recording

A run can keep its raw sensor data in its own folder ("Saving a run"). To record
without SLAM, `remote_recorder` (from `msensor`) writes the LiDAR and IMU streams of
a sensor server into a `.pbscan` that `playback_publisher` and `bench_slam` can
replay:

```bash
cmake --build --preset build-gcc --target remote-recorder
./build/gcc/remote_recorder -a 192.168.178.129:50051 -o my_run.pbscan   # Ctrl-C stops and closes the file
```

Like the replay server, it is installed only with
`-DMSLAM_INSTALL_REMOTE_RECORDER=ON` (on in the `gcc` preset, off by default
and in the `pi5` preset).

## Saving a run

A run goes from Start to Stop. It is saved as one new folder, together with what it
was made from. There are three ways to make one:

- **In the viewer** (`client/`): Start makes the folder and shows its name, Stop
  saves the run into it. See ["Runs of a live `mslam`"](#runs-of-a-live-mslam).
- **Without a viewer:** `mslam --save-run <folder>` starts at once and saves at Ctrl-C.
- **From a recording:** `bench_slam --save-run <folder>` saves a replay.

```bash
build/gcc/mslam -c config/mslam.jsonc --save-run runs/2026-12-25-house
build/gcc/test/bench_slam test/integration/mslam_pose_graph.jsonc \
    test/data/living_room_garden.pbscan 1 --save-run runs/garden
```

| File | What it holds |
| --- | --- |
| `run.json` | How the run was made, see below. Written last. |
| `config.jsonc` | The configuration file, byte for byte, with the calibration of the camera if it has one. |
| `trajectory.tum` | One pose per scan ("Trajectory export (TUM)"). |
| `map.ply` | The merged cloud with its surface normals: what `bench_slam --save-map` writes (to within 1 µm if a pose-graph run ends in localization). |
| `recording.pbscan` | The raw sensor data of a live run, if it was asked for: LiDAR, IMU and, with the camera on, its frames. |
| `keyframes.csv` | One row per keyframe: `id`, `timestamp_ns` (the scan that opened it), its pose `x,y,z,qx,qy,qz,qw`, and the name and stamp of its image. |
| `edges.csv` | One row per link between two keyframes: `from`, `to`, `kind` (`odometry` or `loop`), the measured pose of `to` in the frame of `from`, and for a loop the fit that confirmed it (`rms` in m, `matched_fraction`). |
| `keyframes/0012.ply` | What keyframe 12 saw, thinned, in its own frame. |
| `images/0012.jpg` | The image of keyframe 12, the camera's JPEG unchanged. |

- **Every run starts from nothing:** an empty map or, with a localization
  configuration, the configured one. There is no pause. A switch between mapping and
  localization does not end a run ("Switching at runtime").
- **Always a new folder.** It is made before the run starts, with its parents;
  `--save-run` refuses an existing one, even an empty one. Afterwards no program
  overwrites a file of a saved run: `-o`, `--save-map` and the like refuse it, but
  may add a file.
- **Complete or not.** `run.json` is written once the other files are on disk.
  A folder without it was cut short (a full disk, a power cut, or a second Ctrl-C
  while `mslam` was saving), and every program that reads runs refuses it. If it holds a
  `recording.pbscan`, the run can be made again:
  `bench_slam <config> <folder>/recording.pbscan 1 --save-run <new folder>`.
- **A run without a single pose is not saved,** and its folder is removed again. Only
  raw data that was stored stays, without a `run.json`: it is a recording like any
  other.
- **Not every run has all the files.** The `odometry` strategy makes no
  keyframes, so its runs lack those files. A localization run has no map of
  its own: `run.json` names the map it used, with its hash. If it was switched
  to mapping, `map.ply` is the loaded map with what was added.
- **Images.** A keyframe gets one: of the frames taken while it was open, the one
  at which the sensor turned slowest, because turning blurs most. A replay takes
  them from the recording, a live run from the relayed camera (`"camera": true`
  and a remote sensor server). A keyframe without a frame has no image, and
  localization makes no keyframes, so no images either. The image is not taken at
  the keyframe's pose: for where the sensor was, interpolate `trajectory.tum` at
  the image's stamp. Frames and scans must be stamped by one clock: frames outside
  the run are left out with a warning. A live run also warns if it lost frames
  because it was busy.
- **The recording of a replay stays outside.** `run.json` has its path, as typed, and
  its hash. Keep it: a replay with the same configuration and build gives the same
  folder, byte for byte.

`run.json` holds:

| Key | Meaning |
| --- | --- |
| `recording` | `path` and `hash` of the recording. A live run has `sensor` instead, the sensor's address. |
| `mslam_commit` | The commit the program was built from; `-dirty` when its sources had changes, `unknown` when the build could not ask git (see "Docker"). |
| `config`, `overrides` | The path of the configuration file, and every setting that did not come from it: `key`, `value`, `from`. |
| `strategy`, `frame` | The strategy, and the frame of the poses and the map: `map` with the pose graph or after a start in a loaded map, else `odom`. |
| `modes` | The stretches of mapping and localization, each with the stamp of its first scan. |
| `loaded_map` | `path` and `hash` of the map the run started in, if any. |
| `counts` | Poses, map points, keyframes, odometry edges, loop closures, images. |
| `format_version` | 3. Runs of versions 1 (a `map.ply` without normals) and 2 (never a `recording.pbscan`) are still read; another version is refused. |

Reading a run back:

- `uv run run_viewer <folder>/run.json` shows it: map, trajectory,
  keyframes with their clouds and images, and loop closures, over time. See
  `run_viewer/README.md`.
- `--map <folder>` (or `localization.map`) localizes in the run's `map.ply`.
- `dense_cloud <folder> -o dense.ply` makes its dense cloud, from the run's
  configuration, trajectory and raw data. A live run without raw data needs a
  recording after the folder ("Dense point cloud from a trajectory").
- `playback_publisher` and `bench_slam` replay its `recording.pbscan`.

`runs/` is in `.gitignore`: runs show rooms, and people if they have images.

### Runs of a live `mslam`

After its launch `mslam` waits. The viewer shows the raw LiDAR scans meanwhile, and no
map. The runs go to the folder in the configuration:

```jsonc
"runs_folder": "runs",   // relative to the directory mslam is started from; made if it does not exist
```

Started from the repository root, that is its `runs/`. `mslam` logs the full path at
the start.

- **Start** makes a folder and begins the run. The folder is named
  `<prefix>_<local time>`, for example `kitchen_2026-12-25_16-43-55`. The prefix is
  what you typed under "Folder prefix" in the viewer, or `scan`. Blanks become `-`,
  and a `/` is refused.
- **Stop** ends the run, saves it and clears the screen. The next Start waits until
  the run is saved: less than a second indoors, about 15 s for a large outdoor map on
  a Pi 5. Wait for "Saved" before you switch the machine off.
- **Ctrl-C or `docker stop`** during a run saves it like Stop. The program exits with
  1 if that fails. A second Ctrl-C does not wait.
- **Raw sensor data (.pbscan)** is a checkbox in the viewer, off by default and free
  only while no run is going on. With it `dense_cloud` needs nothing but the folder,
  and the run can be made again. `--save-run` always stores it.
  - It takes about 3.8 MB per second with the camera, 14 GB per hour (9.4 GB without).
    There is no limit.
  - It has every scan that arrived, also those the SLAM had no time for.
  - The SLAM never waits for the disk. If the disk is too slow, about 18 s are kept in
    memory, then the oldest samples are lost.
  - If the disk is full, the recording ends there. The run goes on, but then there is
    usually no room to save it, and the folder stays without a `run.json`.
  - If the power fails during a run, the raw data is all that is left of it. About the
    last second is missing, because `mslam` has the file written to the disk once a
    second. While other programs keep the disk busy it can be more than ten seconds.
  - Such a recording may end in the middle of a sample. `bench_slam`, `dense_cloud`,
    `register_scans` and `playback_publisher` read it up to the last whole one and print a
    warning with the number of bytes they left out.
  - What is missing is in the log and, after Stop, in the viewer.
- **Without `runs_folder`** nothing is saved, and the viewer says so during the run.
- **At launch** `mslam` refuses a folder it cannot make, a path that begins with
  `~` (nothing expands it), and a configuration that cannot be saved
  (`points_per_second` 0 or the LiDAR off).
- **Memory:** with `"camera": true` a run keeps one image per keyframe until it is
  saved.
- **Disk:** the port has no authentication, so whoever reaches it can start runs that
  fill the disk.

Without the viewer, from `client/`:

```bash
uv run python -c '
import grpc
from proto_gen import slam_pb2, slam_pb2_grpc
slam = slam_pb2_grpc.SlamServiceStub(grpc.insecure_channel("127.0.0.1:50052"))
slam.Start(slam_pb2.StartRequest(raw_data=True))
print(slam.GetStatus(slam_pb2.Empty()).run.folder)'
```

`Stop` ends the run in the same way. `run` in `GetStatus` tells how it goes:
`RUN_STATE_SAVING`, then `RUN_STATE_SAVED`, or `RUN_STATE_FAILED` with the reason.

## Browser viewer

The `viewer/` folder contains a minimal TypeScript browser app for inspecting
local `.ply` files (a static viewer sized for about 10 million points, not a
live stream listener).

```bash
cd viewer
npm ci
npm run dev -- --host
npm test
```

Run the install, build and tests in the devcontainer: `node_modules/` is
installed for its Linux platform, so do not run `npm ci` on the host over it.

The viewer supports:

- drag-and-drop or file-picker loading for local `.ply` files
- Z-up camera orientation
- colouring by the file's RGB, by intensity, or in a flat colour
- surface normals as arrows, for files that have them
- point-size adjustment
- multiple ruler measurements with clear-all
- `W`, `A`, `S`, `D` camera movement

PLY files are parsed in a Web Worker. Binary little-endian files with a single
`vertex` element of scalar properties (what `bench_slam --save-map` and
`register_scans -o` write) take a fast typed-array path; any other PLY (ASCII,
big-endian, faces) falls back to three's `PLYLoader`. The `intensity` colours
are baked once into 8-bit RGB, and the scene is rendered on demand rather than
every display refresh. See `viewer/README.md`.

## Trust in the pose

Every registered scan gets three plain numbers that say how far its pose can be
trusted. They are computed after the solve and change no pose.

| Number | Meaning |
| --- | --- |
| position sigma | standard deviation of the sensor's position, in the worst direction |
| rotation sigma | the same for its rotation |
| poorly constrained | the recent scans see too little structure to fix the pose in every direction: a corridor, a bare floor, nothing in range |

They come from the scan match alone, the same way in every mode: how tightly the
scan's points fix the pose on the map. The map is taken as exact, so they do not
say how far the map has drifted, and the IMU is not counted. They are optimistic,
because neighbouring points share their errors: compare scans and places with
them, do not read them as an absolute error. A sigma is infinite when the scan
leaves a direction free or matched nothing.

A scan has too little structure when the weakest direction of the information
its points give about the translation or the rotation, per point, is below the
localization start's gates (`localization.init_min_translation_information`,
default 0.03, and `init_min_rotation_information`, default 0.1 m^2, read in every
mode). "Poorly constrained" is set when 3 of the last 5 registered scans are like
that and cleared when none of them is.

Watch the flag, not only the sigmas: in a simulated 60 m corridor it was set on
every scan in the middle and on none in the room, while the position sigma only
doubled (0.36 to 0.72 mm).

Where they show:

- **gRPC:** `GetStatus`, `SlamStatus.trust` (m and rad). Absent without a run, until
  its first registered scan, and in localization unless Tracking.
- **Viewer:** the Trust row (`client/README.md`).
- **Log:** a warning when the flag is set and an info line when it clears; one
  line per scan at debug; at the end of a run `Trust, whole run: ...`.
- **`bench_slam`:** the `trust:` line (mean and largest sigmas, scans with too
  little structure) and the last columns of `--trajectory`: `position_sigma_mm,
  rotation_sigma_mrad, poorly_constrained`.

The formulas are in `docs/arch.md`, "Trust in the pose".

## Registering individual scans

`register_scans` registers whole point clouds, in the order given on the command
line, with the point-to-plane registration the SLAM uses. It is built with the
default target and is not installed:

```bash
cmake --build --preset build-gcc --target register_scans
./build/gcc/register_scans [-c registration.jsonc] [--poses poses.jsonc] \
    [-o merged.ply] [--save-poses out.jsonc] \
    [--first-scans N [--min-distance m]] a.ply b.ply c.pbscan
```

- Inputs are `.ply` files or `.pbscan` recordings. A recording is read as one
  cloud: the points of every LiDAR scan are concatenated as recorded (IMU
  entries are skipped, nothing is deskewed), so it only makes sense for a
  static recording.
- `--first-scans N` reads only the first N scans of each `.pbscan` instead (the
  file is not read past them, so it is fast on a long recording), drops the
  driver's misses (points exactly at (0,0,0)) and, with `--min-distance m`,
  every point closer than `m` to the sensor origin (default 0; give the mapping
  config's `preprocessor.min_distance_to_center`). It is for the still start of
  a moving recording, which is what the mapping session seeds its map from (a
  point-to-plane step against that session's own map). Nothing is deskewed.
  `.ply` inputs are not affected. `--min-distance` without `--first-scans` is an
  error, and so is `--first-scans` with no `.pbscan` input, because a raw
  `.pbscan` keeps its misses and near points on purpose.
- The first cloud defines the common frame: it is placed at identity (or at its
  pose from `--poses`) and is not registered. Every later cloud is registered
  against a map holding all clouds registered so far, and its result is the
  pose of its own frame in the common frame, printed as
  `pose=[x y z roll pitch yaw]` (m, rad; `R = Rx(roll) * Ry(pitch) * Rz(yaw)`).
- Each registration starts from the pose estimated for the previous cloud
  (identity for the second cloud), or from the cloud's measured pose when
  `--poses` lists it. A step converges when its starting pose is within about
  `max_correspondence_distance` of the truth, so give measured poses for clouds
  that are further apart than that.
- One line per cloud goes to stdout: points read and used (after thinning),
  `reference` or `prior=measured|estimated`, matched points and percentage,
  point-to-plane RMS in m against the map before the cloud joined it, the
  first-round correction in mm / mrad, and the pose. A step whose first round
  found no correspondences is flagged on its line, keeps its prior pose and
  makes the exit code 2. Logging goes to stderr.
- `-o merged.ply` writes all clouds at full resolution in the common frame (a
  binary PLY the `viewer/` reads). `--save-poses out.jsonc` writes the poses in
  the `--poses` format, so a result can be passed back for a finer run. Both
  files are opened before any cloud is loaded.

`-c` selects the tuning file (`config/registration.jsonc`; every key is
optional, unknown keys and invalid values are rejected):

```jsonc
{
    "log_level": "info",
    "voxel_size": 0.05,          // every cloud is thinned to voxel centroids (m)
    "map": { "resolution": 0.1, "max_points_per_voxel": 8 },
    "registration": {
        "reg_iterations": 30,
        "optimizer_iterations": 5,
        "max_correspondence_distance": 0.3,
        "num_threads": 1             // 0 = all hardware threads; same poses at any value
    }
}
```

The map's neighbour search radius is derived from the gate:
`ceil(max_correspondence_distance / map.resolution)` voxels (at most 8, with a
warning when clamped).

`--poses` is optional. It is a flat JSON object (comments allowed) from input
file name to `[x, y, z, roll, pitch, yaw]`, the pose of that cloud's frame in
the common frame:

```jsonc
{
    "b.ply":    [2.10, 0.00, 0.0, 0, 0, 1.5708],
    "c.pbscan": [2.10, 3.40, 0.0, 0, 0, 3.1416]
    // clouds not listed start from the previous estimate
}
```

A key matches an input if it equals the argument as typed or its file name. A
key that matches no input or more than one, and a value that is not six finite
numbers, is an error.

## Dense point cloud from a trajectory

`dense_cloud` writes one dense point cloud from a recording and the trajectory
of a SLAM run over it. No SLAM runs. Every export of the SLAM is thinned (the
preprocessing voxel per scan, then `map.max_points_per_voxel` per map voxel);
this is the alternative that keeps every point. It is built with the default
target and is not installed. Its PLY header carries provenance lines too
(`comment mslam ...`: the config, recording and trajectory it was made from,
its voxel and distance options and the deskew mode it applied):

```bash
cmake --build --preset build-gcc --target bench_slam dense_cloud
# from a saved run: the folder is all it needs
build/gcc/dense_cloud runs/garden -o dense.ply
# from a live run without raw data: the folder and a recording made beside it
build/gcc/dense_cloud runs/house house.pbscan -o dense.ply
```

For a trajectory without a run folder, name the config, the trajectory and the
recording:

```bash
# loop-corrected, from the TUM trajectory (see "Trajectory export (TUM)"):
build/gcc/test/bench_slam config/mslam.jsonc test/data/living_room_garden.pbscan 1 \
    --tum run.tum
build/gcc/dense_cloud -c config/mslam.jsonc -t run.tum -o dense.ply \
    test/data/living_room_garden.pbscan
# or from the odom-frame CSV:
build/gcc/test/bench_slam config/mslam.jsonc test/data/living_room_garden.pbscan 1 --trajectory traj.csv
build/gcc/dense_cloud -c config/mslam.jsonc -t traj.csv -o dense.ply \
    test/data/living_room_garden.pbscan
```

- **From a run folder** (see "Saving a run") the configuration with its
  overrides, the trajectory and the recording are the run's.
  - A live run has its recording in the folder if its raw data was stored. If not,
    give one as second argument; a warning says that it was not checked.
  - The recording of a replay is where it was, by its path as typed. If it moved, or
    you are in another directory, give it as second argument. Its hash must be the
    run's.
  - `-c`, `-t`, `--no-deskew` and `--deskew-translation` are refused with a folder, so
    the deskew is always that of the run; the other options stay.
- `-c` is the config of the SLAM run that produced the trajectory, `-t` the
  trajectory and `-o` the output; with the recording they are required. From
  the config the tool takes what the pipeline uses to pair IMU samples with
  scans and to deskew (`imu`, `preprocessor.deskew`,
  `preprocessor.deskew_translation`, `preprocessor.points_per_second`) and the
  two filter thresholds (`preprocessor.min_distance_to_center`,
  `preprocessor.min_intensity`).
- `-t` takes either format, told apart by content: a first line with commas
  and the column `timestamp_ns` is the CSV, anything else is TUM. Both end as
  one list of poses (position and rotation, in the map frame for TUM from a
  pose-graph run, the odom frame for the CSV).
  - **CSV** (`bench_slam --trajectory`; any producer of the columns
    `timestamp_ns, x, y, z, roll, pitch, yaw` works, found by name, the first
    line is the header, other columns are ignored): a row is the pose (m, rad,
    `R = Rx * Ry * Rz`) of the scan-end frame of the scan whose FIRST point has
    that timestamp, and a scan takes the row with exactly its header stamp. A
    missing column, a malformed number or a repeated timestamp is an error
    naming the line.
  - **TUM** (`bench_slam --tum`, the `trajectory.tum` of a run, or another tool's file
    in the same format, not run through `evo` here): the stamp is the time of the scan's
    LAST point, so a scan takes the row with exactly its end, else the nearest
    row within `--max-time-diff <ms>` (default 1, so a file whose stamps another
    tool rounded still works). A row serves one scan only (the nearest unused
    one is taken), so two scans never share a pose. It needs
    `preprocessor.points_per_second` > 0 in the config (without it the end of a
    scan is not known) and the tool refuses it otherwise. The seed rows (the 10
    identity rows of the first scans) are deskewed and emitted like any other
    scan.
- Each scan with a row is deskewed from the IMU samples the pipeline's
  synchroniser gives it, then every point is tested (minimum distance to the
  sensor, intensity, optionally maximum distance) and moved by the pose. Scans
  without a row are skipped. A point exactly at (0, 0, 0), the driver's miss for
  a beam without a return, is never written, in any mode, whatever the minimum
  distance (it would draw a line along the trajectory).
- `--deskew-translation <on|off>` (default: `preprocessor.deskew_translation`
  of the config, which is on unless the key says `false`, whenever `deskew`,
  `imu` and `points_per_second` allow it; `off` is for a trajectory made with
  the rotation-only deskew) removes the translation of the sensor over the
  scan as well, with the same code as the online path (`selectRawPoints()` on
  the raw points, then `deskewSelected()`, `Deskew.hh`); only the velocity
  differs, since there is no SLAM state.
  - The velocity is the trajectory's own: for a scan with the row `T_k` at
    `t_k` and the previous row `T_{k-1}` at `t_{k-1}`,
    `v_end_body = R_k^T (p_k - p_{k-1}) / (t_k - t_{k-1})`, the chord between
    the two scan-end poses. It is the translation interpolated linearly, exact
    for a constant velocity and off by at most `a T^2 / 8` for an acceleration
    `a` over a scan period `T`.
  - The previous row counts only if it is the previous scan: `t_k - t_{k-1}`
    must be positive and at most 1.5 times this scan's period `N /
    points_per_second`. Without a predecessor (the first row) or across a gap
    (a dropped scan, a live export) the scan is deskewed by rotation only, and
    counted.
  - The gyro bias is zero (a trajectory carries none, the online run subtracts
    its estimate: about 5 mrad/s on `living_room_garden`, which over a 48 ms
    scan is 0.24 mrad, 2 mm at 10 m). The rotation comes from the gyro
    as online. The speed is limited to 20 m/s like online, and counted.
  - It needs `preprocessor.deskew`, `imu` and `points_per_second`, as the
    config key does; `--no-deskew` turns it off.
  - **Use the mode the trajectory was made in.** The header of a TUM file
    from mslam says it (`# deskew = translation`, `rotation-only` or `off`).
    The poses of a translation run are the sensor's at the scan end, those of
    a rotation-only run carry the translation about mid-scan, and those of an
    `off` run are a scan average. `dense_cloud` works out its own mode from the
    final settings (config and command line: `translation` if it deskews with
    the translation, `rotation-only` if it deskews, `off` if not; deskewing
    needs `preprocessor.deskew`, `imu` and `points_per_second` > 0) and warns
    on stderr when the header names another of the three, in one line that
    names both modes, says what goes wrong and gives the option of the
    trajectory's mode: `--deskew-translation on` (translation),
    `--deskew-translation off` (rotation-only) or `--no-deskew` (off); when
    `--no-deskew` is what differs, it says to leave it out. The CSV and TUM
    files of other tools (no `# deskew` line), or a token this version does not
    know, say nothing, so nothing is checked.
- Options: `--voxel <m>` keeps the first point of each voxel of that size over
  the whole cloud (default 0: every point), `--min-distance <m>` and
  `--min-intensity <v>` override the config, `--max-distance <m>` drops points
  farther than that from the sensor (default 0: off), `--every <n>` uses every
  n-th scan that has a pose, `--no-deskew` keeps the points as recorded. A
  threshold at or below 0 disables its test.
- `--color` colours the points, see
  ["Colours from the camera"](#colours-from-the-camera).
- With the CSV the seed scans (the first `SlamPipeline::kInitScans`, 10) have no
  row: the pipeline puts them into the map at the identity pose without
  registering them, so they are not in the cloud. The TUM file has them as
  identity rows and they are.
- The CSV is the odom-frame trajectory of a pose-graph run: the loop
  corrections are not applied to its dense cloud, so it is the odometry's map.
  The TUM file is loop-corrected.
- The PLY is written scan by scan (binary little-endian `x y z intensity`
  floats, readable by `viewer/`), so memory stays small whatever the size; with
  no thinning it is 16 bytes per kept point, about 0.4 GB for the 57 M points
  of `neighboorhood.pbscan`, 58 MB for `living_room_garden`. The vertex count in
  the header is a fixed-width field, filled in at the end.
- The summary on stdout gives the scans (in the recording, with a pose, used,
  deskewed), the trajectory rows that matched no scan (also a warning on
  stderr), the matches (exact, near, unmatched rows), the deskew counters
  (translated, rotation-only, velocity clamps), the IMU synchronisation
  counters, the points read and kept, and the output size. The exit code is 1
  on an error, also when no scan matches the trajectory (wrong recording or
  config), and then no output file is left.

- **Sharpness.** `test/plane_thickness.py` compares clouds at the same places
  (`uv run test/plane_thickness.py a.ply b.ply [...]` from the repo root, on a
  host with numpy and scipy): thickness = standard deviation along the PCA
  normal of the neighbours within 0.1 m (`--radius`) of 20000 fixed query points
  (`--samples`), over the patches that are planar in every compared cloud, with
  the median / mean / p90 and the median ratio to the first cloud. The patches
  depend on which clouds are compared, so compare numbers from the same command
  only. Two results (`docs/engineering_notes.md`, "`dense_cloud`"):
  - In the right mode the pose estimate is the limit, not the deskew: with
    ground-truth poses on noise-free data the planes are 0.04 mm thick.
  - Mixing the modes is the largest error, hence the warning: 11.75 mm against
    5.37 mm (median) on `full-house-fast`.

### Colours from the camera

With `--color` the points get their colour from the camera images, if the
recording has camera frames (the raw data of a run has them if the camera was on,
and so has a recording of `remote_recorder`). The PLY then has `red green blue`
beside the intensity, and the browser viewer opens it in colour:

```bash
build/gcc/dense_cloud runs/living --color -o color.ply
```

The calibration is the block `camera_calibration` of the run's configuration, or of
`-c` ([Camera calibration](#camera-calibration-camera_calibration)); without the
block `--color` is an error. The values in the repository are a placeholder: colours
bleed over edges. Images of another size than the block says are refused. The values
used are written into the PLY header.

- Every image of the recording counts, not only those taken during the scan of a
  point. Of the images that show a piece of surface (3 cm), it takes the one that
  should be sharpest: taken from near, while the sensor turned slowly.
- **Points that no image shows are grey** (128, 128, 128). On
  `living-room-camera_2026-12-31_12-35-58` 85 % of the points have a colour.
- A point behind another surface is not coloured from that image. The test is rough:
  a surface seen at a flat angle from far away also counts as hidden (a floor 1 m
  below the camera from about 3 m on), unless another image shows it from nearer.
- What moved during the recording can have wrong colours, and so can the surface
  behind it: the image may be from another time than the point.
- It holds the whole cloud in memory and reads the recording twice: 5 s and 0.6 GB
  for `living-room-camera_2026-12-31_12-35-58` (68 s, 9.6 M points) on 4 cores.
  `--voxel` thins the cloud first, which needs less memory.
- It needs a TUM trajectory, as a run folder has. The CSV is refused.
- The summary line `color:` counts the frames that some point has its colour from,
  the unreadable ones, those outside the trajectory, and the points with a colour. If
  no point gets a colour, no file is written.

## Trajectory export (TUM)

`bench_slam --tum <out.tum>` and the `trajectory.tum` of a saved run ("Saving a run")
have the trajectory in the TUM format, one row per scan, in the loop-corrected map
frame with the pose-graph strategy (the odom frame with the odometry strategy). It is
the input for rebuilding a dense cloud from the recording offline (`dense_cloud`,
above). The format is the one `evo`'s TUM reader expects, but the file has not been
run through `evo`.

```bash
build/gcc/test/bench_slam config/mslam.jsonc test/data/living_room_garden.pbscan 1 --tum run.tum
```

- Format: `#` header lines, then `t x y z qx qy qz qw` per line, exactly 8
  columns separated by a space. `t` is in seconds, written from the integer
  nanoseconds (`1764000000.123456789`, never through a double); position and
  quaternion have 9 decimals; the quaternion is normalised with `qw >= 0`. The
  header lists the conventions below, `points_per_second`, the strategy, the
  config path, the deskew mode, the number of seed rows, the keyframe and loop
  counts of the whole run (every mapping stretch, if the mode was switched), the
  number of scans whose deskew found no IMU sample and, in the translation mode,
  the deskew counters. The deskew line starts with a stable
  token, `# deskew = translation`, `# deskew = rotation-only` or
  `# deskew = off`, which tools can read.
- `t` is the time of the scan's last point (`t_end`, the registration time of
  `docs/arch.md`, "Time convention"), not the header's time (first point). The
  pose is the LiDAR sensor frame: the map is built from LiDAR points and no
  extrinsic is applied.
- One row per scan that reached the back-end step, in processing order. The
  first 10 rows are the seed scans: the identity pose, not registered, not
  deskewed. There are no IMU-rate rows (the IMU samples are in the recording).
- The pose of a scan is `(poses[k] * poses_odom[k]^-1) * T_odom_scan`, k being
  the keyframe the scan went into: the correction of its keyframe applied to
  the odometry pose. It is written once at the end, since a later loop closure
  moves earlier keyframes. After the last optimization the last row equals the
  map pose `bench_slam` prints, to the last digit. The correction is constant
  within a keyframe and changes at the boundaries (a seam): `bench_slam` prints
  a `seams:` line with the size of that jump between neighbouring scans (count
  and min / median / max of translation in mm and rotation in mrad). The
  median jump is 1.1 mm and the largest 9.9 mm on `living_room_garden`
  (`mslam_pose_graph.jsonc`), 0.10 and 29.5 mm on `neighboorhood`
  (`mslam_neighborhood.jsonc`); more in `docs/engineering_notes.md`,
  "Trajectory export (TUM)".
- With `preprocessor.deskew_translation` on (the default of a config file
  whenever `deskew`, `imu` and `points_per_second` allow it), the deskew removes
  rotation and translation (IMU-predicted velocity at the scan end, gyro bias
  subtracted), and the pose is the sensor's at the timestamp. With it off
  (`"deskew_translation": false`) only the rotation is compensated, so the
  translation of each pose lags its rotation by about half a scan; the header
  says which. With deskew or the IMU off, the pose is a scan average.
- The export is refused before the run when `preprocessor.points_per_second` is
  0 (the stamp would be the first point's time) or the LiDAR is off.
- It is written when the run has ended: `SlamPipeline::finish()` lets the open
  keyframe join the graph first, which may close a loop. Until then the records take
  about 150 bytes per scan in memory (about 12 MB per hour).
- A live run can drop scans, so the file has no row for them. The reference
  path is to run `bench_slam --tum` on the run's raw data ("Saving a run"), which is
  deterministic.

## Continuous integration

`.github/workflows/unit-tests.yml` runs on pushes to `main`, on pull requests
and on demand. In the `mdnf1992/cpp-dev` image it configures the `gcc` preset,
builds, runs the unit tests (`ctest --preset gcc`) and uploads their JUnit
report. It needs an ARM runner (`ubuntu-24.04-arm`), because the image is
published for arm64 only. The integration tests are not run there: they replay
the recordings in `test/data/`, gigabytes of Git LFS files that the workflow
does not download. Run them locally with `ctest --preset gcc-integration`.

## Static analysis (clang-tidy)

With the CMake option `MSLAM_CLANG_TIDY` on (`cmake/clang_tidy.cmake`), the
build runs clang-tidy on every mslam source while it compiles it. The option is
off by default, and the `gcc` preset sets it to `OFF`, so turn it on when you
configure:

```bash
cmake --preset gcc -DMSLAM_CLANG_TIDY=ON
cmake --build --preset build-gcc
```

Every `cmake --preset gcc` passes `OFF` again, so repeat the `-D` each time
you configure; `cmake --build` on its own keeps the value. clang-tidy is in the
dev container; if it is missing, CMake warns and builds without it. The
findings appear in the build output as warnings ending in `[check-name]`. They
never fail the build, but a clang parse error in a file does. Only mslam's own
sources and headers are checked: not `third_party/`, and not the protobuf code
generated under `build/`.

The checks are in `.clang-tidy`. They cover bugs and performance only:
`bugprone-*`, `concurrency-*`, `performance-*`, uninitialised members and
variables, public non-virtual destructors in polymorphic classes, missing
`override` and redundant expressions. The style families and the static
analyzer are off; the file says why. `test/.clang-tidy` also turns off
`bugprone-unchecked-optional-access` in the tests: it does not see gtest's
`ASSERT_TRUE(x.has_value())`. clangd reads the same file, so the editor shows
the same warnings.

Without the option, or to see every warning (Ninja shows a file's warnings
only when it recompiles that file), run clang-tidy over the compile database
of a `gcc` build, for all sources or a single file:

```bash
run-clang-tidy -p build/gcc -quiet '^/workspaces/mslam/(src|test)/'
clang-tidy -p build/gcc src/slam/SlamPipeline.cc
```

With the option on, a clean build takes about twice as long: 362 s against
172 s without it, in the dev container on 11 threads. An incremental build only
re-checks the files it recompiles. To silence one finding, put
`// NOLINT(<check-name>)` with a reason on its line.

## Inspecting generated SIMD instructions

The project compiles with `-march=native` (x86) / `-mcpu=native` (ARM) by
default, set via the `MSLAM_CPU` cache variable (the `pi5` preset uses `cortex-a76`,
`jetson-orin-nano` uses `cortex-a78ae`). This allows the compiler to emit AVX/FMA or NEON
instructions for Eigen operations. To verify which source lines produce SIMD
code, disassemble an object file with line annotations:

```bash
# With source-line annotations (requires debug info, i.e. -g):
objdump -d -l build/gcc/src/slam/CMakeFiles/slam.dir/Transform.cc.o

# With interleaved source code:
objdump -d -S build/gcc/src/slam/CMakeFiles/slam.dir/Transform.cc.o

# Filter for SIMD instructions only:
objdump -d build/gcc/src/slam/CMakeFiles/slam.dir/Transform.cc.o \
  | grep -E "vmov|vadd|vmul|vfma|vbroadcast"

# On ARM64 (NEON/SVE):
objdump -d build/gcc/src/slam/CMakeFiles/slam.dir/Transform.cc.o \
  | grep -E "fmla|fmul|fadd|ld1|st1|fmadd|fmsub"
```

The key functions to inspect:

| Object file | Source | What it does |
|---|---|---|
| `Transform.cc.o` | `transformCloud(Affine3d, ...)` | Per-point affine transform (hot loop, uses AVX2 ymm registers) |
| `Transform.cc.o` | `toAffine(..., rx, ry, rz)` | Rotation matrix construction from Euler angles |
| `PointToPlaneRegistration.cc.o` | `Align` | 6×6 normal equation solve |
| `NormalEstimator.cc.o` | `estimate` | 3×3 covariance eigensolver |

Replace the path after `CMakeFiles/slam.dir/` with any source file to inspect
other translation units.

## Benchmark

`bench_slam` replays a recording offline and deterministically (no sensor
threads, no pacing) through the same `SlamPipeline` the live loop uses, and
prints the time per stage and the final pose:

```bash
cmake --build --preset build-gcc --target bench_slam
build/gcc/test/bench_slam test/integration/mslam.jsonc test/data/living_room_garden.pbscan 5
```

The last argument is the number of repeats (1 or more, 3 by default). Each line
reports the number of scans, the total time and the time spent in
preprocessing, registration, map insertion and IMU prediction (ms), then the
final pose with 9 digits. More lines give the registration statistics
(`registration:`: scans through the IMU path vs LiDAR-only, mean size of the
first registration round's pose increment in mm / mrad, the mean final
point-to-plane RMS in mm and the mean matched fraction, i.e. the last round's
constraints evaluated at the final pose, and the integrated IMU time), the
IMU/scan synchronisation counters (`imu sync:`), a scan timing audit
(`scan timing:`: the fewest and most points in a scan, a packet-loss check, and
the header gap between scans minus the previous scan's
`points / points_per_second`, min / max and how many are more than 0.1 ms off)
and the deskew counters (`deskew:`: translation on or off, scans translated /
rotation-only because the velocity was not valid / without an IMU sample,
velocity clamps, points selected and deskewed), the register split by part
(`register split:`) and the trust over the registered scans (`trust:`, see
"Trust in the pose"). The pose is identical from run to run, so a change
that must not alter the result can be checked by comparing it; the machine is
noisy, so compare the minimum over several runs, alternating old and new
binaries. It is not part of CTest.

### `bench_slam` options

`--save-map <file.ply>` (before or after the positional arguments) writes the
final accumulated map: every map increment the pipeline published,
concatenated, which is what `SlamServer::GetMap` serves live (not the bounded
registration map). The file is a binary little-endian PLY with
`x y z intensity nx ny nz` floats that the TypeScript viewer in `viewer/` opens. With
`repeats` greater than 1 the map of the last run is written. The file is
opened before the first run, so an unwritable path fails immediately; the
default run, without the option, is unchanged. The PLY header carries
`comment mslam <key> = <value>` provenance lines: a format version, the
strategy and frame (`map` with the pose graph, `odom` with odometry),
`map.resolution`, `map.max_points_per_voxel`, `map.search_radius`, the number of
points a normal is computed from, the preprocessor settings that shape the points
(voxel size and filter, minimum distance, minimum intensity, point rate, deskew
and its translation), the recording and the config path.

```bash
build/gcc/test/bench_slam test/integration/mslam.jsonc test/data/living_room_garden.pbscan 1 --save-map map.ply
```

`--save-run <folder>` saves the last run as one new folder (see "Saving a run"),
with the images of the recording if it has any, and prints a line `run: <folder>
poses=... map_points=... keyframes=... loop_closures=... images=...`. The other
options stay as they are and can be given with it.

`--deskew-translation <on|off>` overrides `preprocessor.deskew_translation`
(see "Deskew"; the config's own value is on unless the key says `false`,
whenever `deskew`, `imu` and `points_per_second` allow it, so `off` is what
gives the old rotation-only path); `on` is refused when the config has
`deskew`, `points_per_second` or `imu` off. The override is in the header of
`--tum`.

`--trajectory <out.csv>` writes a CSV with one row per registered scan (last
run only; opened before the first run like `--save-map`): the scan timestamp
(ns), the pose after it (`x y z roll pitch yaw`), the velocity, the gyro and
accel biases, the first registration round's correction in mm and mrad
(empty when that round found no correspondences), the final point-to-plane
RMS in mm and the matched fraction (`final_rms_mm`, `matched_fraction`; empty
when no round found constraints) and, last, the trust columns (see "Trust in the
pose"; the readers, `dense_cloud`, `test/plot_imu_fusion.py` and `msim compare`,
take the columns by name). The first 10 scans only seed
the map (they are put in at the identity pose and not registered), so they have
no row. `dense_cloud` reads this file.

`--tum <out.tum>` writes the loop-corrected trajectory in the TUM format (last
run only, opened before the first run, written after `finish()`; see
"Trajectory export (TUM)") and, with the pose graph, prints a `seams:` line.

`--metric <point_to_plane|point_to_point>` overrides
`slam.registration_metric` of the config (see "Registration metric").

`--threads <n>` overrides `slam.num_threads` of the config (1 sequential, 0
every hardware thread). The pose must be the same at every value, so it is
also a check of the parallel code:

```bash
build/gcc/test/bench_slam test/integration/mslam.jsonc test/data/living_room_garden.pbscan 5 --threads 4
```

`--imu-fusion <preintegration_factor|dead_reckoning>` overrides
`slam.imu_fusion`, so one config serves both ways of using the IMU.
`--log-level <trace|debug|info|warning|error>` shows the log at that level; the
run is silent otherwise.

### `bench_slam` in localization, with mode switches and with the pose graph

`--mode <mapping|localization>` overrides `slam.mode`, `--map <file.ply>` names
the map to localize in, or a saved run folder (it overrides `localization.map`, a
relative path is relative to the working directory, and it implies `--mode
localization`; an error with `--mode mapping`) and `--initial-pose <x,y,z,heading>` (m, rad, map frame)
overrides `localization.initial_pose` and needs a localization start. The
localization block is validated after the overrides. A localization run loads
the map, replays the recording through the same pipeline and prints, after the
usual lines, `localization:` (the final state, the map file, the windows
aligned, restarted, accepted, discarded and given up, the scans at which the
acceptance was made and confirmed (1-based), the tracked and Lost scans, the Lost
runs and the longest one, the map's points and voxels and its hash, and the last
pose) and `localization alignment:` (the last alignment: reason, matched
fraction, RMS, uniqueness, the translation and rotation information, and its
time). `--trajectory` has a row only for a scan that was registered and ended in
Tracking or Lost; the scans of the initial window are in the `--tum` file only
(written when the acceptance is confirmed). `--map` is read before the timer
starts, once per run. Example: with the map a pose-graph run of `living_room_garden` saved,
the same recording is accepted at scan 10, confirmed at 11 and tracks the 1119
later scans with no Lost scan.

`--switch <scan>=<mode>[,<scan>=<mode>...]` switches the pipeline's mode at
runtime (`SlamPipeline::setMode()`, docs/arch.md "Switching modes"): the scan is
the 1-based index of the processed scan the switch comes before, the entries are
strictly increasing and applied in order, and a refused switch prints its reason
and the run goes on. Each switch prints one line,
`switch: scan=800 to=localization result=switched | frozen map built in 5.8 ms:
153068 points, 39310 voxels | pose jump 0.000 mm / 0.000 mrad`: the result
(`switched`, `no-op` or `refused (<reason>)`), for a switch to localization the
build time of the frozen map and its points and voxels, and the step of the
published pose across the switch (with the pose graph it is what the final drain
of the back end moved, a few millimetres). After the run a `modes:` line lists
the segments and the time spent in the switches. A localization start can switch
to mapping and back as well. In localization `--save-map` writes the points of the
loaded map, unchanged. A switch to localization needs a map built from at least
`kInitScans` scans and to mapping a tracking `Localizer`, so on a recording that
leaves the mapped area (`living_room_garden` walks out of what 400 scans cover) the
localization is lost and `800=mapping` is refused; `800=localization,1000=mapping`
works. The `--tum` header gets a `# modes =` line when switches were applied.
Without `--switch` the output is unchanged.

`--strategy <odometry|pose_graph>` overrides `slam.strategy`. With
`pose_graph` each run ends with `SlamPipeline::finish()` (the open keyframe
joins the graph, the worker drains) and more lines follow the usual ones:
the back end's counters (keyframes, odometry edges, loop attempts, accepted and
rejected, optimizations, map re-sends, back-end time) with the range of the
accepted loops (keyframe gap, RMS, matched fraction), a `map:` line with the
published map (its points, the distinct map-frame voxels of `map.resolution`
they fill, the mean points per voxel, up to `map.max_points_per_voxel`, the
keyframe overlap, about 1 when each voxel is published once, the largest
keyframe cloud, which one `StreamKeyframes` message carries, and the points
held in the keyframes' views, which overlap),
then the final pose in the
odom frame (it must equal the odometry run's to the last digit) and in the map
frame, the distance between the two and each one's distance from the origin.
`--save-map` then writes the keyframe-rendered map of the final result, last
keyframe included. Use `test/integration/mslam_pose_graph.jsonc`, which is the
integration config with `strategy` and a synchronous `pose_graph` block; with
`"synchronous": false` the worker thread runs and the result is the same.

```bash
build/gcc/test/bench_slam test/integration/mslam_pose_graph.jsonc test/data/living_room_garden.pbscan 1
```

### Comparing thread counts and builds

`test/bench_threads.py` (Python 3, no dependencies) runs `bench_slam`
binaries at several `--threads` values. It runs them interleaved, in a rotated
order every round. For each recording it prints each row's (label, thread
count) minimum total, register, search, normals and solve times, the ratio to
a reference row, the final pose, and that pose's distance from the
reference's. Each `--run` is `LABEL=BINARY`, so a reference binary and a new
one can be listed side by side:

```bash
test/bench_threads.py --run new=build/gcc/test/bench_slam \
    --threads 1 2 4 0 --rounds 5 test/data/living_room_garden.pbscan test/data/full-house.pbscan
```

It exits with status 1 in any of these cases:

- a run fails;
- a row's pose changes between rounds, or a label's pose changes between
  thread counts;
- a pose is further from the reference's than `--tolerance-mm` /
  `--tolerance-mrad` (default 0: poses of one commit are identical; raise them
  to compare builds that differ in the last digits).

Other options:

- `--ref` names the reference row (`LABEL` or `LABEL:THREADS`; the first label
  at the first `--threads` value by default).
- `--strategy` overrides `slam.strategy`.
- `--out <dir>` keeps every raw output.
- `--history <file.jsonl>` appends one JSON line per row and recording (date,
  commit, minimum times, pose), to follow the timings from one change to the
  next.

### Stress-testing saved runs

`test/bench_runs.py` (Linux only) runs the real `mslam` with `playback_publisher` as the
sensor and compares the raw data of every run with what was played, sample by sample. It
does so at real speed and above, on a busy disk, on a full one, in many short runs and
after a kill. Its docstring lists the scenarios, the columns and when it exits with 1.

```bash
uv run --project client python test/bench_runs.py --config config/mslam.jsonc --bin build/gcc \
    --recording /dev/shm/living-room-camera_2026-12-31_12-35-58.pbscan --dir /mnt/sd/bench
```

`--dir` is a folder on the disk to test. Keep the recording off that disk. Results from a
Pi 5: `docs/board_benchmarks.md`, "Third benchmark".

### `bench_coverage`: how much of each scan lies on a map

`bench_coverage` (a diagnostic, not registered with CTest, built by default:
`--target bench_coverage`) places every scan of a recording at its pose in a
trajectory, deskewed as `dense_cloud` does, and looks each point up in a map.
It answers "is the sensor still inside the mapped area at this scan", which a
localization's matched fraction cannot (it also drops when the tracking fails).

```bash
build/gcc/test/bench_coverage -c test/integration/mslam_pose_graph.jsonc \
  -t run.tum -m map.ply [--gate 0.3] [--search-radius n] recording.pbscan > cov.csv
```

`-t` is a TUM file or the CSV of `bench_slam --trajectory` (as for
`dense_cloud`), `-m` a PLY map (built with `map.*` of the config, the search
radius raised to `ceil(gate / resolution)` so that the gate is reached). One CSV
row per scan: `scan,points,within_gate,within_0.1,median_mm,rms_0.1_mm`: the
fraction of the points whose nearest map point is within the gate and within
0.1 m, the median nearest distance (over the points with a map point in the
search neighbourhood), and the RMS of those within 0.1 m (compare two
trajectories of the same scans with it; its level is mostly the map's point
spacing). To ask whether
another session leaves a map, move that session's own mapping trajectory into
the map's frame (the accepted pose of a localization run is the start) and run
it on the moved TUM file. Used for the `full-house-fast` in `full-house` case of
docs/localization_history.md, Step 4e.

### `bench_align`: the localization start's initial alignment

`bench_align` runs the `InitialAligner` offline (not registered with CTest,
built by default: `--target bench_align`): it aligns the first scans of a
recording against a saved map from a hint and prints what the aligner found.

```bash
build/gcc/test/bench_align -c test/integration/mslam_pose_graph.jsonc \
  --map map.ply --hint 1,0,0,1.5708 --position-sigma 1 --heading-sigma 3.1416 \
  --truth 0,0,0,0 --threads 4 --repeats 3 test/data/living_room_garden.pbscan
```

The hint and its two sigmas, the number of scans (`--first-scans`) and the
thread count default to `localization.initial_pose`, `initial_position_sigma`,
`initial_heading_sigma`, `init_scans` and `slam.num_threads` of the config; the
aligner's `init_*` settings come from the `localization` block, whatever
`slam.mode` says. The map is built as a localization start builds it (the
fine map from `map.*`, the coarse one from `localization.init_coarse_*`), and
the provenance comments of the PLY are checked against the config. The window
is the first N scans as `readPbscanFirstScans` gives them (the raw points
without the (0,0,0) misses and closer than `min_distance_to_center`, not
deskewed, not intensity filtered): the cloud Step 0a measured. The pipeline's own
start gives the aligner the preprocessed scans instead (range, voxel filter,
`min_intensity`), so its window is smaller and its numbers differ; `--preprocess`
below gives `bench_align` the same window. The specific force is the mean of the
recording's IMU samples from the first window scan's stamp to its last point's
time, times `imu_acceleration_scale`.

It prints, one line each: the map statistics (fine and coarse), the window
points (raw and thinned), the IMU mean, the hint, the candidates and the top 5
scores, the reason, the pose (`x y z roll pitch yaw`, 9 digits), the fit, the
distinct results, the runner-up and the uniqueness, the information figures and
their eigenvalues, and the times. `--truth x,y,z,heading` adds the error of the
result and the rank of the nearest candidate in the score order. With
`--repeats n` it prints the minimum times and exits 1 if a repeat's result
differs from the first in anything but the times.

Measurement options (Step 0b; `test/localization_align.py` drives them):
`--set init_<key>=<value>` (repeatable) overrides one numeric `init_*` key of
the config; `--fine-radius n` sets the fine map's search radius (0 to 8) in
place of `map.search_radius`; `--preprocess` hands the aligner the window as
the pipeline will (each scan through the config's voxel filter: range,
`voxel_size`, `min_intensity`) instead of the raw points; `--loss
huber|cauchy --loss-scale m` puts a robust loss on both ICP stages (an
experiment, off by default; not a config key); `--grid --label name
[--reference x,y,z,rx,ry,rz] [--center x,y,z,heading] [--grid-positions ...]
[--grid-directions ...] [--grid-headings ...]` aligns from every hint of a
grid (position error in m, its direction and the heading error in degrees,
around the center) and prints one `GRID,...` CSV line per hint with the
outcome, the error against the reference and the fit figures. The CSV header is
the `GRID,label,...` line; every line that does not start with `GRID` is a
comment. A position error of 0 is one hint, without directions. `--log-level`
shows the log, as in `bench_slam`.

## Sensor link status (`GetStatus`)

`SlamService.GetStatus` (`grpc/slam.proto`) reports whether the SLAM server is
connected to its sensor server: `SENSOR_LINK_STREAMING` (connected, LiDAR and
IMU samples arriving), `SENSOR_LINK_CONNECTED_IDLE` (connected, samples not
arriving, for example a paused `playback_publisher`), `SENSOR_LINK_DISCONNECTED`,
`SENSOR_LINK_NOT_APPLICABLE` (`remote_scanner` is `"local"`) and
`SENSOR_LINK_UNKNOWN`, with the sensor address and the age in milliseconds of
the last scan and IMU sample (-1 if none yet). The Python viewer shows it as a
second LED below the connection LED (see `client/README.md`).

It also reports the mode (`mode`: `SLAM_MODE_MAPPING` or `SLAM_MODE_LOCALIZATION`;
the server learns it from `ISlamOutput::updateMode`, which the pipeline calls once
at construction in every mode) and the estimator: `strategy`
(`SLAM_STRATEGY_ODOMETRY` or `SLAM_STRATEGY_POSE_GRAPH`) and, for the pose graph,
`graph_version` (increases with every result of the back end), `keyframes` and
`loop_closures` (accepted loop edges); all 0 for odometry. The viewer picks
`StreamKeyframes` instead of `StreamMap` when the strategy is `POSE_GRAPH`, and
shows the two counts below the LEDs. It chooses when it connects, so without a run
`strategy` is already that of the next one; a localization start reports
`ODOMETRY`, because its map comes through `StreamMap`. `trust` says how far the
latest pose can be trusted ("Trust in the pose").

With `"camera": true` and a remote sensor server, the server takes one camera
stream from it, whether or not anybody watches, and serves the frames on its own
port as `sensors.CameraService/getCameraFrame` (msensor's `camera.proto`): the
stamp, sequence number and JPEG bytes unchanged, up to 8 clients; a slow client
skips frames. Frames that are not MJPEG or are empty are dropped.
Otherwise the call answers `UNAVAILABLE` "Camera not available". `GetStatus`
reports the feed as it arrives at the SLAM server in `camera`:
`CAMERA_FEED_OFF` (no relay), `CAMERA_FEED_NO_FRAMES` (none in the last 2 s) or
`CAMERA_FEED_RECEIVING`, with the age of the last frame (-1 if none), the frames
received and lost (sequence number gaps), the rate over about 3 s and the image
size. The relay has its own thread and connection and takes no lock of the SLAM
thread. Stopping the server cancels camera streams still open after 1 s.

`run` is the run that is going on, or else the last one ("Saving a run"): its `state`
(`RUN_STATE_STOPPED`, none yet; `RUNNING`; `SAVING`; `SAVED`; `FAILED`), the name of
its folder, whether it stores the raw data (`raw_data`), and a `message`: why it is
not saved, or what is missing in the raw data.

## Control requests (`SetPose`, `SetMode`) and the localization status

`SlamService` (`grpc/slam.proto`) has these RPCs: `GetMap` and `GetMapIncrements`
(deprecated), `StreamMap`, `StreamKeyframes`, `GetTransformedScan`,
`GetPose` (a stream), `Start` and `Stop` ("Saving a run"), `GetStatus`, and the two
below, which act on the run that is going on.

- **`SetPose(x, y, [z], heading, position_sigma_m, heading_sigma_rad)`**
  (localization): a new initialization at that hint, from any state; the way out
  of `Lost` and `WaitingForPose`. It is the config's `initial_pose` format; without
  `z` the pose's current z is used (taken when the request is applied). Hold the
  sensor still for the window.
- **`SetMode(mode)`**: the runtime switch between mapping and localization
  (`SlamPipeline::setMode()`); asking for the current mode is a no-op that
  returns OK.

Both return at once with a `request_id`. The ids come from one counter, from 1 in
every run (0 is the start hints: the config's or the command line's), and increase
across the two RPCs. The SLAM thread applies the request between two scans.
`SlamRunner` keeps one pending slot per kind: the latest request wins, and a
replaced one ends as `SUPERSEDED` and never runs. When both are pending the mode
is applied first, then the pose, so a `SetPose` queued with a switch to mapping is
refused.

Errors of the call itself: `UNAVAILABLE` (no control attached), `INVALID_ARGUMENT`
(a non-finite value, a negative sigma, an unknown mode), `FAILED_PRECONDITION` (no
run is going on, `SetMode` when `imu` or `lidar` is off in the config, `SetPose`
when the server's current mode is not localization), checked in that order. What
depends on the state the SLAM thread finds when it applies the request is not an
error of the call: it ends in the status under the request id as `APPLIED`,
`NO_OP`, `REFUSED` (with the reason: the map is still seeding, nothing published
yet, not `Tracking` when leaving localization, a `SetPose` after a switch to
mapping) or `SUPERSEDED`.

`GetStatus` carries the localization status (`SlamStatus.localization`, absent
without a run; its state is then `UNKNOWN`; a localization start and a mapping
start both publish it at once, with the mode `mapping` and the state `UNKNOWN` in
a mapping start, so the viewer shows its mode controls as soon as a run starts),
which the pipeline publishes through `ISlamOutput::updateLocalizationStatus()`
once per scan in localization and at every change: the `state`; `last_request` and
the last 8 `recent_requests` with their results; the `episode_request_id`, the id
of the `SetPose` whose hint the current initialization came from (0 for the start
hints), so a client matches "accepted" or "`HIGH_RMS`" to its request; the last
alignment (reason, matched fraction, RMS, uniqueness, the two information values)
and the last tracking fit; the frozen map's points and voxels; and the counters
(windows aligned since the hint, scans in `Lost`, `Lost` runs, the longest).
`Pose3D` carries `localization_state` and `mode`, stamped from the last status
(`UNKNOWN` and mapping outside localization); a pose goes out per IMU sample and
the state changes per scan, so the stamp can lag by one scan.

**Clients (`client/`).** `client/tools/set_pose.py` and
`client/tools/set_mode.py` send the two requests and poll `GetStatus` until the
status shows the outcome of their id (accepted or rejected with the alignment
reason, applied, no-op, refused with the reason, superseded, or a timeout; exit
status 0, 1, 2); the viewer has a mode control, a mode and state row and a
set-pose tool (click the position, set the heading, the scan drawn at the
candidate pose, Send). Usage in `client/README.md`, "Localization controls".

`SlamRunnerOptions::before_scan` is a seam for deterministic tests (null in the
program): it is called on the loop thread right before the pending requests are
applied for the scan about to be processed, so a request made there is applied
exactly where `bench_slam --switch N=mode` applies it, and a live run equals the
synchronous replay bit for bit (`SlamLocalizationSwitch`).

## Map stream (`StreamMap`)

`SlamService.StreamMap` (`grpc/slam.proto`) streams the map as it grows, with a
per-stream cursor like a Kafka offset. `GetMap` and `GetMapIncrements` still
exist but are deprecated: `GetMap` sends the whole map in one message (over
gRPC's default 4 MiB client limit at about 320,000 points) and
`GetMapIncrements` skips increments that arrive while it is sending.

- An **offset** is an index into the history of map increments (one per
  processed scan), not a point count. Offsets start at 0 in each **epoch**.
- A `MapStreamChunk` carries the increments `[first_offset, next_offset)`, in
  order, and the `epoch` they belong to. Every stream sends each increment from
  its cursor on, in order, with no gap and no duplicate, however slow the
  client is; a slow client lags without losing data or affecting other streams
  or the SLAM thread.
- Consecutive increments are concatenated into one chunk of up to
  `max_points_per_chunk` points (0: server default 65,536; values above 200,000
  are lowered to 200,000). An increment larger than the bound is sent alone.
  Increments without points are not sent on their own but still advance the
  offsets, so a chunk's range may cover more increments than it carries points
  for; trailing empty increments are reported by the next chunk.
- The first message of every stream is sent at once: an empty chunk
  (`first_offset == next_offset ==` the stream's start) with the current epoch.
- **Resume**: send the `epoch` and the last `next_offset` you applied. If the
  epoch is the server's current one the stream continues from that offset (an
  offset past the end is clamped to the end); otherwise `start_offset` is
  ignored and the stream starts at 0. Epochs are never 0, differ between server
  processes and change when a run ends or its whole map is sent again (a loop closure).
- **New epoch**: every open stream announces it at once with an empty chunk carrying
  the new epoch and offsets 0, then continues from 0. A client that sees a chunk
  with an epoch other than the one it holds discards its local map.

On the server each stream has its own handler thread that copies chunk pointers
(at most 1024 per lock acquisition) out of the map's history, then concatenates,
converts and writes without holding the lock. The SLAM thread's calls stay O(1)
and never wait on a client.

## Keyframe stream (`StreamKeyframes`)

With `slam.strategy` `pose_graph`, `SlamService.StreamKeyframes`
(`grpc/slam.proto`) streams the map as keyframes instead of points of one
growing cloud, so a loop closure re-sends poses, not points. With `odometry` it
announces its epoch and stays silent. The contract follows `StreamMap`:

- A **keyframe** has a consecutive `id` from 0 in each **epoch**, a pose in the
  map frame and its mini map in the keyframe's **own** frame (place it with the
  pose). A mini map holds only the voxels (`map.resolution`, decided in the
  odom frame) that no earlier keyframe owns, with up to
  `map.max_points_per_voxel` points each, so the union of the keyframes is a
  single layer: each voxel owned once. Keyframe 0 is the origin keyframe, the seed
  scans at the identity pose, and is sent before the first registered scan. It is sent once, as `KeyframeAdded{epoch, id, pose, cloud}`, in order
  from the stream's cursor on, with no gap and no duplicate.
- **Pose encoding**: `PoseQuat` = `x y z` plus the unit quaternion `qw qx qy qz`
  (Hamilton, w first). It maps straight to viser's `position` and `wxyz` and has
  no Euler singularity (unlike `Pose3D`).
- `KeyframePoses{epoch, graph_version, [(id, pose)]}` carries the current pose
  of keyframes `[0, n)` and is sent when an optimization moved them, and once
  after a client resumes. A slow client may skip intermediate tables but always
  gets the latest. A table never mentions a keyframe the stream has not sent
  yet.
- The first message of every stream, and again when the epoch changes, is
  `KeyframeEpoch{epoch}`: the client drops every keyframe it holds when the epoch
  differs from its own. Epochs are never 0, differ between server processes and
  change when a run ends or is switched from localization to mapping. This epoch
  is **not** the `StreamMap` epoch: that one also changes whenever the pipeline
  re-sends the point map after an optimization, while the keyframes stay valid.
- **Resume**: send the `epoch` and the next id you need
  (`KeyframeStreamRequest{epoch, next_keyframe_id}`). If the epoch is the
  server's current one the stream continues from that id (past the end is
  clamped), otherwise it starts at 0.
- The open keyframe (the scans since the last one) is not in the stream, so the
  newest few metres appear when the next keyframe opens. The Python viewer keeps
  showing the live transformed scan, which the server publishes in the map
  frame, for that gap.

The server keeps the keyframe clouds as shared pointers and the latest pose
table behind its own mutex; the SLAM thread's calls are O(1) (the pose table is
converted outside the lock and swapped in), and a handler copies at most 1024
pointers per acquisition and writes outside the lock.
