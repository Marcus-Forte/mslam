# Backlog

Open work only, checked against the code on 2026-12-23. Finished work and its
measurements are in `docs/engineering_notes.md` (confidence, IMU extrinsic,
camera, deskew, trajectory export) and `docs/localization_history.md`; more
known limits are in `AGENTS.md`, "Known open issues".

Tags: **[code]** read in the source, **[computed]** derived, **[judgment]**
opinion.

## Features

- [ ] Parameters in the viewer: view, edit and save the configuration, over
  services to get and set parameters
  ([below](#parameters-view-edit-and-save-from-the-viewer)). Not started.
- [ ] Wheel odometry in the optimization, as a new cost beside the scan match
  and the IMU (`docs/arch.md` "Trust in the pose", "Adding a sensor"). Not
  started.
- [ ] GNSS in the optimization, as a new cost; decide how it enters the pose
  graph. Not started.
- [ ] Sensor weights (set by the user, adaptive) and a calibrated covariance
  ([below](#sensor-weights-and-a-calibrated-covariance)).
- [ ] IMU extrinsic: carry it with the recordings, simulate it, time offset
  ([below](#lidarimu-extrinsics-mid360)).
- [ ] Camera: intrinsics and mounting pose, on-board camera ([below](#camera)).
- [ ] Localization that finds itself in a map from points and images: maps that
  keep keyframes with images, loop closure from images
  ([below](#keyframe-maps-with-images-loops-and-self-localization)).

## Open issues

### Control and reset

- Start, Stop and Reset return OK silently when no control is attached
  (`SlamServer.cc`), and `main.cc` starts the server before `setControl`. Left
  on purpose when `SetPose` and `SetMode` were added; those two return
  UNAVAILABLE in that case.
- `Slam::ResetImuPreintegration()` resets the preintegrator with
  `previous_state_`'s biases, which `ResetPose()` never clears. After a Reset,
  the first window integrates with stale biases.

### Estimator

- **Mode B (`imu_fusion: dead_reckoning`) diverges** on `full-house` and
  `full-house-fast` (0.9 to 1.3 km from the start), with the translation deskew
  off or on. Fine on `living_room_garden`. Not investigated and not gated. A
  likely suspect [judgment]: its finite-difference velocity after a poor
  registration.
- **Pose-graph seams on `neighboorhood`:** the largest of the 410 is 29.5 mm
  (median 0.10 mm) with the current defaults. Where it is and its cause were not
  looked at.
- **Gyro hold convention:** the deskew holds each gyro sample forward over its
  interval, `Slam::Predict` and the preintegrator hold it backward [code]. Which
  is right depends on the Mid360's gyro filtering, which is unknown; the size is
  2.5 to 6 mm at 10 m for a 0.2 to 0.5 rad/s change of rate across a scan
  [computed].
  - [ ] Sweep an IMU time offset (-5 to +5 ms) on the walking recordings to
    decide it. The simulator cannot: its gyro is the instantaneous rate.
  - [ ] Then use one convention everywhere. All references move.

### Localization

From the step results in `docs/localization_history.md`; none was investigated.

- **Start-up transient** (Step 8): in the simulator the fifth tracked scan is
  7.90 mm off with the sensor still, against a run p99 of 2.5 mm. The suspect is
  the IMU factor and the preintegration at the first tracked scans.
- **Start gate against sparse windows** (Step 8): with `min_intensity` 50 the
  simulator start is degenerate (translation information 0.0252 against the 0.03
  gate), so its configs use 0. A sparse real start could be refused the same
  way; the gate comes from Step 0b's real recordings only.
- **Pose-graph mapping worse than odometry in the simulator** (Step 8): 4.26
  against 2.32 mm mean with `mslam_pose_graph.jsonc` and `mslam.jsonc`, but 0.75
  against 0.67 mm with the simulator configs.
- **A Lost pose usually cannot recover by itself** (Step 4e): outside the map
  the pose diverges, and back inside the recover gates are never met, so the way
  back is a `SetPose`. The Lost and recover values are untuned. Step 1 of
  [the keyframe-map idea](#keyframe-maps-with-images-loops-and-self-localization) would bring it back.

### msensor and the simulator

- msensor's clients (LiDAR, IMU, camera) leave gRPC's reconnect backoff at its
  default, up to 2 min [code]. With the sensor server away for 25 s the LiDAR
  usually came back after 1 to 5 s, but after 15 to 19 s in 5 of 24 runs. To fix
  in msensor.
- Two servers can listen on the same port without an error, because gRPC sets
  `SO_REUSEPORT` (seen with msim). `grpc.so_reuseport` 0 would refuse the second.
- The Mid360 driver detects no lost packet, and a lost one shifts the time of
  the later points by 0.48 ms, because a point's time comes from its index.
  Compare packet stamps and pad gaps with 96 misses. Low priority: no loss was
  found in the seven recordings.
- `fab` with `config/mslam.jsonc`: the height bounces. Suspect [judgment, not
  verified]: `min_intensity` 5 drops the floor (about 4 at the grazing angle the
  Mid360 sees it from 1.2 m) and the scene has no roof.
- Moving vehicles in msim. People walk since 2026-12-24 (`people:` in a scene,
  `src/msim/people.py`; the ray caster is time-aware).
- Not checked: the simulator's camera on Linux (`MUJOCO_GL` egl / osmesa).

## Parameters: view, edit and save from the viewer

Idea of 2026-12-23; nothing is built. The live viewer (`client/`) shows the
configuration the server runs with, edits it and can save it, so tuning needs no
file editing on the server's machine. (The browser app in `viewer/` only opens
PLY files and has no server.)

### Where it stands

- The configuration is read once, at startup (`loadConfig()`). `Slam`,
  `SlamPipeline` and `Preprocessor` keep their own copies, and the map, the
  threads and the sensor connection are built from it [code].
- No RPC returns it: `GetStatus` gives only the strategy, the mode and the
  sensor server's address [code].
- There is a parser but no writer. Most checks are part of the parser, so they
  need a file; only `validateDeskewTranslation` and `validateLocalization` take
  a configuration [code].
- Unknown keys are refused in `imu_extrinsic`, `pose_graph` and `localization`
  only; elsewhere a misspelt optional key is ignored [code].

### When a change can take effect [judgment]

| When | Keys |
| --- | --- |
| Between two scans | `log_level`; `preprocessor` range, intensity and voxel size; the iterations and `max_correspondence_distance` of `slam`; `map.max_range`, `map.max_voxels` |
| Next Reset (a new run) | the other `map` and `preprocessor` keys, `strategy`, `imu_fusion`, `num_threads`, `pose_graph`, `imu_extrinsic`, `imu_acceleration_scale` |
| Next switch to localization | `localization` |
| Restart of the program | `remote_scanner`, `imu`, `lidar`, `camera` |

### Steps

- [ ] **1. View.** `GetParameters` returns a list with, for each key, its name
  (`map.resolution`), type, unit, description, allowed values, running value,
  saved value, default and when a change takes effect. The viewer builds its
  folder from the list, so a new key needs no change there.
  - One table of keys in `src/config/` should feed the parser, the checks and
    this list, or they drift apart [judgment].
  - New `client/` files split as the other panels are: logic without viser, and
    a thin panel. Hidden for a server without the RPC.
- [ ] **2. Edit and save, for the next start.** `SetParameters` takes several
  keys at once and accepts all or none, because some depend on each other
  (`deskew_translation` needs `deskew`, `imu` and `points_per_second`). A
  refusal names the key. The running SLAM is not touched yet, so no result can
  change.
  - The viewer marks the values that differ from the running ones and says what
    they wait for.
  - Save only to the place that belongs to the `-c` file, never to a path from
    the client. Write a temporary file and rename it. Refuse without `-c`, on a
    read-only folder, or when the file changed since it was read.
  - The command-line options (`--mode`, `--map`, `--initial-pose`) are not
    saved.
- [ ] **3. Apply while running.** First at Reset, then between two scans for the
  keys that allow it. A request with an id, applied by the SLAM thread, like
  `SetMode`.
  - This adds a command to the rule "Clients never alter the algorithm" in
    `AGENTS.md`.
  - A replay must be able to repeat it: log the scan index and the values, and
    give `bench_slam` an option like `--switch N=mode`.
  - The TUM header and the comments of `--save-map` are written at the end from
    the start configuration (`main.cc`). They must tell what really ran.

### How to save

Rewriting `config/mslam.jsonc` with jsoncpp's writer keeps all its comments, but
sorts the keys, so the group comments end up beside other keys, and by default
prints 0.1 as 0.10000000000000001 (tried on 2026-12-23).

- **A second file beside the first, with the changed keys only [judgment: the
  better one].** The commented file stays as written, and deleting the second
  returns to it. `loadConfig()` reads both, so `bench_slam` and `dense_cloud` run
  what ran live. Each start must log which values came from it.
- Or replace only the value's text in the original (jsoncpp gives its offsets).
  One file, but keys that are absent or commented out have to be inserted.

**Acceptance [judgment]:**

- With nothing changed, the poses equal the references to the last digit, with
  the panel open or closed.
- After a save and a restart the server reports the saved values, and
  `bench_slam` with the same configuration equals the live run.
- An invalid value is refused by name; the running and saved values stay.

**To decide (owner):**

- The second file or the original.
- Whether step 3 goes beyond Reset.
- Who may write: the server has no authentication, so anyone who reaches its
  port could change the configuration.
- Whether the Mid360's `publisher_config.json` is included.

## Sensor weights and a calibrated covariance

The trust numbers (MSLAM-REQ-007.1 and 007.2; Steps 0 and 1) are done: two sigmas
and a flag, from the scan match alone (readme, "Trust in the pose"). Until Step 3
they are optimistic and must not be presented as calibrated.

Steps 3 and 4 need figures of the whole solve that the trust numbers leave out:
the pose covariance `P_pose` with the IMU in it and, per residual group s
(`lidar`, `imu`, `imu_prior`), its χ², redundancy ν, share and consistency ĉ. The
code that computed them went with the former confidence subsystem on 2026-12-23.
It is at commit `0a8a681`: `src/slam/registration/RegistrationConfidence.cc`, its
tests in `test/test_registration_confidence.cc`, its formulas in `docs/arch.md`,
"Confidence"; measurements are in `docs/engineering_notes.md`, "Confidence".

### Step 2: weights set by the user (opt-in; changes poses only when set)

- [ ] A config block (names open):

  ```jsonc
  "sensor_weights": {
      "lidar": { "sigma": 0.0132 },     // m: scale of the reported covariance; prior mean of Step 4
      "imu":   { "sigma_scale": 4.4 }   // multiplies the preintegration sigmas (information / k²)
  }
  ```

  For the solve only the ratio σ_L / k matters, and it replaces `kImuWeight`
  (`kImuWeight = σ_L / k`). The values above are today's: the 13.2 mm final RMS
  of `living_room_garden` over 0.003.
- [ ] **Bit identity.** With the block absent, the solve uses the literal 0.003
  and unit LiDAR weight, with no arithmetic on them: `1 / (1 / 0.003)` need not
  equal 0.003. The poses then equal the references to the last digit.
- [ ] **Keep the LiDAR at unit weight in the solve.** LM damping need not be
  invariant to a global scale of the cost, so only the IMU weight changes, and
  σ_L only scales the reported covariance.
- [ ] `loadConfig()` rejects non-finite or non-positive values; add tests in
  `test_json_config`.
- To decide (owner): the key names, and whether σ_L is a configured value or
  always estimated (σ̂₀).

### Step 3: is the covariance honest? (simulator, macOS host)

- [ ] Record `two_rooms` in `msim` with `--range-noise` (and the IMU noise
  options), at 2 or 3 noise levels, plus ground truth (`--gt-log`). Run
  `bench_slam --trajectory` on each.
  - Compute the NEES of the scan-to-scan step,
    `e = se3Log(Δ_est⁻¹ Δ_gt)` with `Δ = T_{k−1}⁻¹ T_k`, against `P_pose`.
    Mean NEES / 6 is the inflation the correlated residuals need.
  - Mind the conventions: msim's `R = Rz Ry Rx`, and the 47.995 ms offset that
    `msim compare` applies.
  - The inflation should change little with the noise level if it is a
    correlation effect [judgment].
  - Range noise also makes the residual variance differ per point
    (`σ² cos²` of the incidence), while `σ̂₀² H⁻¹` assumes one variance.
- [ ] In the corridor (`simulator/scenes/long_corridor.yaml`, trajectory
  `long_corridor_loop.yaml`; `poorly_constrained` flags it, engineering notes,
  "Trust numbers in a corridor"), check that:
  - the LiDAR share falls toward 5 and the IMU share rises;
  - `P_pose` grows along the axis.
- [ ] Decide how to inflate: a fixed factor in the config, or a model of the
  correlation length (independent points per voxel) [judgment].
- **Acceptance** [judgment]:
  - mean NEES / 6 within [0.5, 2] after the chosen inflation on the noisy
    simulator runs;
  - the corridor is flagged as poorly constrained;
  - the poses are unchanged with the feature at its defaults.

### Step 4: adaptive weights (opt-in, research)

- [ ] Per group, put a Gamma prior on the precision factor w, with mean
  `w_user` and strength κ. The posterior mean is

  ```
  w = (κ + ν/2) / (κ / w_user + χ²/2)
  ```

  with χ² and ν accumulated over recent scans with a forgetting factor.
  - κ → ∞ keeps the user's value (today's behaviour). κ → 0 gives the
    variance-component estimate ν / χ².
  - Config: a `prior_strength` key per sensor. Absent means fixed.
- [ ] **Causal:** the weight of scan k comes from scans before k. Each scan is
  still one solve, deterministic, and identical live and in replay.
- [ ] Only the ratio w_I / w_L enters the solve. Because ν_I + ν_P ≤ 6 per
  scan, give the IMU groups a forgetting horizon of hundreds of scans.
- [ ] Measure on the recordings, `full-house-fast` included (first-round
  correction, final RMS, the return of `living_room_garden` to its start), and
  against `msim` ground truth.

### Step 5: later

- Directional LiDAR weights (one per eigen-direction of `H_L`) for degenerate
  scenes.
- A window of N ≥ 3 states with a marginalisation prior. The covariance then
  carries from scan to scan: a global uncertainty, and an innovation
  covariance `S` for a χ² test of the first-round correction. A wrong data
  association gives a confident but wrong `H_L`, which only ĉ_L or such a test
  can show.
- Marginal covariances from the pose graph (blocks of the sparse `H⁻¹` of
  `PoseGraphOptimizer`) for the map-frame pose.
- To decide (owner): publish the covariance also for the Euler parametrisation
  of `Pose3D`? It needs the Jacobian of the Euler map, singular at ±90° pitch.

## LiDAR–IMU extrinsics (Mid360)

The model and the config key `imu_extrinsic` are done (readme, "IMU extrinsic";
measurements in `docs/engineering_notes.md`, "IMU extrinsic"). The gain is about
1 % of the first-round correction on hand-held Mid360 data; it grows with the
lever arm, with the angular acceleration and with the IMU factor's weight.

- [ ] **Recordings and protocol:** carry the extrinsic with the data, so a
  `.pbscan` replays with the values it was recorded with. For example, a
  sensor-description message in msensor that the sensor server serves,
  `remote_recorder` writes at the head of the recording, and
  `playback_publisher` and msim serve back. Old recordings have none, which
  means identity.
- [ ] **Precedence:** decide whether the config or the recording wins, and warn
  on a mismatch.
- [ ] **`dense_cloud`:** warn when its extrinsic differs from the one in the
  trajectory's TUM header, as it does for the deskew mode.
- [ ] **Simulator:** a non-identity extrinsic in msim, for a known truth. The
  only checks so far are unit tests and recordings without ground truth.
- [ ] **LiDAR–IMU time offset**, which also shifts the scan/IMU pairing
  (`ImuScanSynchronizer`). The sweep under "Gyro hold convention" needs it too.
- [ ] Optional: estimate or check the lever arm from a recording, offline or
  online. Validate it in the simulator first.

## Camera

The simulated camera, frames in `.pbscan`, the viewer's image and the relay
through `SlamServer` are done (`docs/engineering_notes.md`, "Camera"). The
estimator uses no images.

- [ ] An on-board camera with `"remote_scanner": "local"`: mslam drives only the
  Mid360 there and links no camera driver, so there is nothing to relay.
- [ ] Intrinsics and the camera's mounting pose: where they live (protocol,
  recording or config; the same question as for the IMU extrinsic). Needed
  before any algorithm uses the images, and to draw the image in the 3D view at
  the sensor's pose.
- [ ] Check on real hardware: a real camera end to end, and that image and scan
  stamps are comparable. `OpenCvCamera` stamps on the host's wall clock (msensor
  `24dbd8b`), which a Mid360 follows only when the host is its PTP master.
- Loop closure and localization from images:
  [Keyframe maps with images](#keyframe-maps-with-images-loops-and-self-localization).

## Keyframe maps with images: loops and self-localization

Idea of 2026-12-23; nothing is built. Localization mode gets a map and, when
known, a rough pose, and finds itself from what it has: points, images, later
GNSS or a tag. So the map keeps its keyframes, with their images, beside the
point cloud. The same image matching proposes loop closures while mapping.

**Principle [judgment]: images propose, points decide.** An image names the
keyframes that look like the current view and gives a rough relative pose. The
LiDAR checks of today then accept or refuse it: the gates of `InitialAligner` in
localization, the ICP of `LoopCloser` in mapping. A wrong match is refused like
any wrong hint: it costs time, not the pose.
[LVI-SAM](https://arxiv.org/abs/2104.10831) and
[RTAB-Map](https://arxiv.org/abs/2403.06341) use this order too: the image finds
the loop, the scan refines it. One exception: when a start fits two places
equally well (`ambiguous`, refused today), the image may choose.

### Where it stands

- **Points alone already find the start in a house-sized map**, with a config
  change only: a search window over the map and more refinements. 55 of 56
  starts were found, none wrong, in 1.2 to 1.6 s at 2 threads on the dev
  machine; in the wrong map all 28 were refused. But every start was at the same
  spot of its map (`docs/engineering_notes.md`, "Whole-map start from points
  alone").
- So images are for what points cannot do: aisles or rooms of the same shape,
  maps too large to search, and loops after more drift than the search radius.
- A camera knows a place only when it faces about the same way, while the Mid360
  sees all around. On the way back along an aisle the points must do it.
- Missing in the code [code]:
  - Localization has one hint. `Localizer` takes a list, but stops at the first
    accepted one, so it would not notice a second place that also fits.
  - A Lost pose comes back only by `SetPose`.
  - `LoopCloser` tries one keyframe, the nearest within 2 m of the drifted pose,
    so a loop after more drift is never tried.
  - `--save-map` writes the merged cloud only. The keyframes, their clouds and
    the graph's edges are dropped.
  - Images stop at `CameraRelay`, without intrinsics or a mounting pose.

### Map format

Known formats, read on the web on 2026-12-23:

| Format | Holds | Problem for us | Use |
| --- | --- | --- | --- |
| [LaMAR Capture](https://github.com/microsoft/lamar-benchmark/blob/main/CAPTURE.md) | text files, PLY clouds and JPEG images with stamps, camera models, mounting poses, trajectory with covariance, several sessions | no graph edges; Python only | **base of ours** |
| [kapture](https://github.com/naver/kapture/blob/main/kapture_format.adoc) | the same idea, plus GNSS, Wi-Fi and image descriptors | no graph edges; its stamps are uint32, ours are ns | convert from Capture |
| [COLMAP](https://colmap.github.io/format.html) | cameras, image poses, sparse points | no stamps, no cloud per keyframe, no edges | export, for [hloc](https://github.com/cvg/Hierarchical-Localization) and Gaussian splatting |
| [RTAB-Map `.db`](https://github.com/introlab/rtabmap/blob/master/corelib/src/resources/DatabaseSchema.sql.in) | everything, in one SQLite file: image, scan, calibration and pose per node, links with their information | the encoding of the data is defined only in its source | compare results, borrow ideas |
| [E57](https://www.loc.gov/preservation/digital/formats/fdd/fdd000563.shtml) (ASTM E2807) | scans and images, each with its pose | no edges; lens distortion only as an extension | export, for survey tools and CloudCompare |
| [maplab](https://github.com/ethz-asl/maplab), [GLIM](https://github.com/koide3/glim) | pose graph and clouds; images only in maplab | tied to their own code | borrow ideas |
| [MCAP](https://mcap.dev/spec) | any stamped messages | a container for recordings, not a map | could replace `.pbscan` |

**Proposal [judgment]:** a folder in the Capture layout, plus what it lacks
(marked `+`). It is text, PLY and JPEG, so it needs no new dependency and any
tool can read it, and its poses are sensor-to-world, like ours.

```
map.ply            + the merged cloud, as today (--map still takes a bare PLY)
map.json           + version, provenance, hash of map.ply
sensors.txt          camera model and intrinsics
rigs.txt             mounting poses of the sensors
trajectories.txt     a pose per keyframe and per image, stamps in ns
images.txt           stamp, camera, file
pointclouds.txt      stamp, LiDAR, file
edges.g2o          + odometry and loop edges with their information
raw_data/            images/*.jpg, clouds/*.ply
descriptors/       + a cache, rebuilt from the images when missing
```

Size [computed]: the 411 keyframes of `neighboorhood` need 8 MB of images at
20 kB each (msim, 640x480) or 123 MB at 300 kB. The clouds of the 75 keyframes
of `living_room_garden` are 288,000 points, 4.6 MB.

### Steps

- [ ] **1. Start anywhere, from points.** Needs no camera. A setting makes the
  whole map the window (a missing `initial_pose` means the map's origin today).
  The same search brings a Lost pose back, once the sensor is still as at the
  start. The accepted poses of all hints are compared before one is taken.
  - First measure other starts (`two_rooms_relocalize.yaml`, recordings cut to
    begin elsewhere), similar rooms (msim's `office`) and the Pi 5.
  - If the scoring does not scale:
    [MapClosures](https://github.com/PRBonn/MapClosures) (MIT, C++ with OpenCV;
    matches bird's-eye images of the points, by default in 0.5 m cells) or
    [3D-BBS](https://github.com/KOKIAOKI/3d_bbs) (MIT; branch and bound over the
    whole map; has a CPU build, but publishes only GPU times).
- [ ] **2. Save the keyframe map.** First offline, so the live path stays as it
  is: a tool like `dense_cloud` that takes a recording with frames
  (`remote_recorder --camera`) and its TUM trajectory. Then `--save-map
  <folder>`, and `--map` reads both.
  - Needs the intrinsics and the mounting pose ([Camera](#camera)).
  - An image gets the pose at its own stamp: at 10 Hz it is up to 50 ms from the
    keyframe's, 5 cm at 1 m/s [computed].
- [ ] **3. Choose the image matcher, offline.** For each image of a second run,
  is a keyframe of the same place among the first k? Needs real recordings: only
  some surfaces of msim have photo textures.
  - Compare a bag of words ([DBoW2](https://github.com/dorian3d/DBoW2), as in
    LVI-SAM; its own BSD-like licence) with a learned descriptor
    ([EigenPlaces](https://github.com/gmberton/EigenPlaces) with a ResNet-18,
    MIT), and [MegaLoc](https://github.com/gmberton/MegaLoc) (MIT, much heavier)
    as the upper bound.
  - Time them on the Pi 5: the learned ones state no CPU speed.
- [ ] **4. Images in localization.** The best k keyframes become hints, limited
  to the window of the given pose if there is one. The relative pose comes from
  PnP, with the keypoints' depth from the keyframe's cloud, as hloc does with
  [laser scans](https://github.com/cvg/Hierarchical-Localization/blob/master/hloc/localize_inloc.py).
- [ ] **5. Images in loop closure**, opt-in, because the loop policy stays as it
  is. The candidate goes through the ICP of `LoopCloser`, started from the
  image's relative pose. After the optimization, drop a loop whose error is out
  of proportion (RTAB-Map's `RGBD/OptimizeMaxError`). AprilTags on the columns
  are the simplest first source.
- Later: camera residuals in the estimator; loops against a loaded map, to join
  sessions.

**Acceptance [judgment]:**

- With no hint, the start is found anywhere in the simulator's `office` and in
  the house, with no wrong pose accepted, and refused in another map.
- A run that leaves the map and comes back localizes itself again, without a
  `SetPose`.
- With the feature off, the poses are equal to the last digit. With it on, live
  equals replay: frames are paired by stamp and RANSAC has a fixed seed.

**To decide (owner):**

- The format: the Capture folder, or RTAB-Map's database.
- Dependencies: OpenCV for features and PnP, ONNX Runtime for a learned
  descriptor. Either would sit in an optional library, so `slam` links neither.
- Where recordings with images live. They show people and rooms, and this
  repository is public, Git LFS included.
