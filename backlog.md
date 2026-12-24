# Backlog

Open work only, checked against the code on 2026-12-23. Finished work and its
measurements are in `docs/engineering_notes.md` (confidence, IMU extrinsic,
camera, deskew, trajectory export) and `docs/localization_history.md`; more
known limits are in `AGENTS.md`, "Known open issues".

Tags: **[code]** read in the source, **[computed]** derived, **[judgment]**
opinion.

## Saving a run as one folder

Decided on 2026-12-24; nothing is built. It comes first, because
[self-localization](#self-localization-from-camera-landmarks) reads its
landmarks from it.

A run goes from the start, or the last Reset, to the save. Everything it made is
kept in one folder:

```text
runs/2026-12-24-house/
  run.json             recording and its hash, mslam commit, frame, counts
  config.jsonc         settings and calibration of the run
  map.ply              merged cloud, as today
  trajectory.tum       one pose per scan, as today
  keyframes.csv        id, stamp, pose, and its image's name and stamp
  edges.csv            links between keyframes, including loop closures
  keyframes/0012.ply   what keyframe 12 saw, in its own frame
  images/0012.jpg      its image, the camera's JPEG unchanged
```

- **Always a new folder.** Nothing is overwritten. `run.json` is written last: a
  folder without it is incomplete, and every reader refuses it.
- **The recording stays outside.** A `.pbscan` already holds the scans, the IMU
  and every camera frame in one file. A replay with the same configuration and
  build gives the same folder every time, so the recording is the one thing to
  keep.
- **Not every run has all the files.** The `odometry` strategy makes no
  keyframes, so its runs have the first four. A localization run has no map of
  its own: `run.json` names the map it used, with its hash.

**Why not a single file [judgment].** `viewer/` and `--map` read PLY,
`dense_cloud` reads TUM, and any program shows a JPEG; from a single file each
would need an export or a new reader. RTAB-Map keeps a session in one SQLite
file, GLIM and hdl_graph_slam write a folder. Not taken:

- [LaMAR Capture](https://github.com/microsoft/lamar-benchmark/blob/main/CAPTURE.md),
  proposed here before: a folder too, but it has no file for loop closures or
  for the recording and configuration behind a run.
- [MCAP](https://mcap.dev), for streams of messages: it could replace `.pbscan`,
  not this folder.
- E57, the standard single file for registered scans and photos: a possible
  export for surveying software.

### Where it stands

Checked against the code on 2026-12-24.

- **Files are linked by name only.** On 2026-12-13 the trajectory behind a dense
  cloud was replaced by an empty one three minutes later. `mslam -t` and
  `bench_slam` empty their output files before the run starts [code].
- **Keyframes are not saved.** `--save-map` writes the merged cloud alone.
  `PoseGraphResult` has the poses, the stamps and the edges, but not the `view`,
  the cloud of everything a keyframe saw [code].
- **They can be lost before the end.** A Reset drops the whole run, and a switch
  to localization drops the keyframes [code].
- **No program knows the commit it was built from** [code]. The Docker build
  does not even see `.git` (`.dockerignore`), so it has to be told.
- **Recorded images are skipped in a replay** (`replayRecording()`) [code]. The
  one recording with frames so far cannot test them: it was made before msensor
  `24dbd8b`, and its frames and scans are on different clocks.
- **Size:** about 143 MB for `neighboorhood` (4.8 min, 411 keyframes), a fifth
  of its recording. The map is 29 MB and the trajectory 0.6 MB; the keyframe
  clouds (90 MB) and the images (24 MB, at 57 kB each) are [computed].

### Steps

- [ ] **1. From a replay, without images.** `bench_slam --save-run <folder>`.
  `--save-map`, `--tum` and `--trajectory` stay.
  - One writer for `bench_slam` and `mslam`, which write the map and the
    trajectory with code of their own today [code]. It needs both `slam` and
    `slam_io`, so it is a library of its own, like `slam_loader`.
  - `config.jsonc` is a copy of the `-c` file, because nothing writes a
    configuration [code]. `run.json` lists every setting that came from
    elsewhere: the command line today, later the viewer
    ([Parameters](#parameters-view-edit-and-save-from-the-viewer)) or a
    calibration in the recording ([extrinsics](#lidarimu-extrinsics-mid360)).
  - The CSV files hold stamps as integer ns and poses in the TUM order
    (`x y z qx qy qz qw`).
  - `runs/` goes into `.gitignore`, which covers only single files in the root
    today. This repository is public.
- [ ] **2. Reading it back.**
  - `--map <folder>` uses its `map.ply`; a bare PLY still works. For `mslam` and
    `bench_slam` only `loadLocalizationMap()` has to learn it [code].
  - `dense_cloud <folder>` takes the configuration, the trajectory and the
    recording from the run and checks the recording's hash. It can then no
    longer mix two deskew modes, its largest error (readme, "Dense point cloud
    from a trajectory").
- [ ] **3. Images, from the recording.** One for each keyframe; the other frames
  stay in the recording.
  - Of the frames taken while the keyframe was open, the one at which the sensor
    turned slowest (gyro), because turning blurs most [judgment]. That needs no
    image library. A keyframe without a frame has no image.
  - Its name and stamp are enough: the pose at that moment comes from
    `trajectory.tum`.
  - Frames stamped outside the run are left out with a warning: they are on
    another clock.
  - Needs a new recording (`remote_recorder --camera`), made with the updated
    sensor server, and comparable stamps ([Camera](#camera)).
- [ ] **4. Live.** `mslam --save-run <folder>`, written at the end as
  `--save-map` is today.
  - The image of each keyframe is kept in memory until then. The SLAM thread
    never waits for a frame.
  - A switch to localization keeps the keyframes: for the folder, and as the
    landmarks of the running session.
  - A run that extends a loaded map names that map in `run.json`.
  - Docker: mount a folder for the runs (only `config/` is mounted [code]) and
    allow more than the 10 s `docker stop` gives, if writing takes longer.

**Acceptance [judgment]:**

- With `--save-run` the poses and `map.ply` equal today's to the last digit,
  with images as without.
- Two replays give the same folder, byte for byte, so nothing in it says when it
  was written.
- Localizing in the folder gives the same poses as in its `map.ply` alone, and
  `dense_cloud` the same cloud as from the loose files.
- An existing folder is refused before the run starts, and a folder whose save
  was cut short is refused by every reader.
- Live, no scan is dropped because of a save.

**To decide (owner):**

- Whether the viewer gets a Save button
  ([below](#a-save-button-in-the-viewer)). Proposed: yes.
- Whether `mslam` also records a live run, so that it can always be made again.
  Today `remote_recorder` has to run beside it. Proposed: not at first.
- Where recordings and runs with images live. They show people and rooms, and
  this repository is public, Git LFS included.

### A Save button in the viewer

The viewer in `client/` has Start, Stop and Reset. A live run can be saved only
by stopping `mslam`, and a Reset before that drops it [code].

- **For:** a good run is saved from the browser when it is done, without a
  terminal on the machine that runs `mslam`, and mapping can go on. Reset could
  offer to save first.
- **Against:** one more command in the protocol. It also makes it easy to keep
  runs that cannot be made again: a live run has a recording only when
  `remote_recorder` ran beside it.

What it takes:

- **The server writes the folder.** The viewer has too little for it: the loop
  closures only as a number, no trajectory, and of a keyframe's cloud only the
  points it owns [code].
- **The server decides where.** The folder for the runs is set where `mslam`
  runs, and the name comes from the time of the save, so saving twice gives two
  folders. The viewer never sends a path, because the server has no
  authentication. Without that setting there is no button.
- **A save must not change the run.** `finish()` would: it closes the open
  keyframe and waits for the back end [code]. So the SLAM thread only hands over
  copies between two scans, the open keyframe included, and another thread waits
  for the back end and writes.
- **The viewer sees little of it:** one call, `SaveRun`, and one line in the
  status, the folder's name or why it failed.

Proposed [judgment]: yes, as step 5. It uses the writer of step 4, and without a
button a live run is easily lost.

## Self-localization from camera landmarks

Rescoped on 2026-12-24 from the keyframe-map idea of 2026-12-23; nothing is
built. It comes after the [run folder](#saving-a-run-as-one-folder). In
localization mode the camera tells the `Localizer` where in the map the sensor
is. It does so all the time, not only at the start: whenever an image shows a
known landmark with very high confidence, the pose of the system is updated from
it.

The aim is the right place in the map and nothing else: no loop closure from
images, no change to the pose graph, no camera term in the odometry. The earlier
text, with loop closure from images and a comparison of map formats, is at
commit `6c0a277`.

A **landmark** is a keyframe with an image, read from the run folder of the
mapping run. Like the frozen map, landmarks do not change while localizing. The
two have different jobs: the scan is matched against the merged cloud, the image
against the keyframes.

**Principle [judgment]: the image finds the place, the scan makes it exact.**
The landmark's pose becomes a hint with a small search window. Today's scan
alignment refines it, and may refuse it.

- The image has to be right about the place, not precise: from hints within
  0.5 m and 15 deg the alignment found the start in 125 of 126 runs (readme,
  "The origin and the map frame"). By default a keyframe opens every 0.5 m or
  15 deg, so near the mapped path the pose of the right keyframe should already
  be good enough [judgment].
- With a small window only the landmark's place is searched, so the image also
  decides between two places that fit the scan equally well.

| State | Today | With a confident landmark |
| --- | --- | --- |
| Initializing | one hint: the config, the command line or `SetPose` | its pose is the first hint |
| Tracking | nothing checks the place | same place: nothing changes; another place: the pose moves there |
| Lost, WaitingForPose | usually only a `SetPose` brings the pose back | it does what `SetPose` does |

### Where it stands

Checked against the code on 2026-12-24.

- **A wrong place can look right.** Lost is decided from the scan's matched
  fraction and RMS alone [code], so in the wrong one of two rooms of the same
  shape the pose would track without a warning.
- **Today's way in needs a still sensor.** The start window is 10 scans, about
  0.5 s, without motion, and the estimator then restarts at zero velocity
  [code]. For an update while moving, `Slam::changeFrame()` moves the pose and
  keeps the velocity and the biases; today only the switch to localization uses
  it [code].
- **Matching and alignment are too slow for the SLAM thread [judgment].** From a
  near hint the alignment alone takes about 30 of the 48 ms a scan has, on the
  dev machine (readme, "The real-time deadline"); the Pi 5 is not measured. Both
  can run beside it: the frozen map allows concurrent readers [code].
- **The run folder will bring the landmarks:** for each keyframe its pose, with
  the loop closures applied, its image, and the cloud of everything it saw,
  thinned to one point per voxel. Only `pose_graph` runs have keyframes.
- **No image reaches the `Localizer`.** Live frames stop at `CameraRelay` and
  carry no intrinsics or mounting pose [code].
- **A camera knows a place only when it faces about the same way**, while the
  Mid360 sees all around. An aisle has to be mapped in both directions to be
  known in both.

### Steps

- [ ] **1. Images while localizing.** Frames as an input beside the LiDAR and
  the IMU, paired by stamp, live and in a replay; step 3 of the run folder
  already reads them from a recording. This is where the intrinsics and the
  mounting pose are needed first ([Camera](#camera)). `CameraRelay` stays as it
  is, for the viewer.
- [ ] **2. Landmarks from the run folder.** `--map <folder>` loads them with the
  map. A run without images, or a bare PLY, has none.
  - The pose of a landmark is the sensor's at the image's stamp, from
    `trajectory.tum`.
  - After a switch from mapping, the keyframes of the running session are the
    landmarks. No folder is needed.
  - Features and descriptors are not part of the folder: they are computed from
    the images when it is loaded. If that takes too long, keep them as a cache
    that can be deleted at any time.
- [ ] **3. The matcher and its confidence, offline.** The landmarks of one run
  against the images of a second recording: how often is a landmark found, and
  is it ever the wrong place?
  - Localizing the second recording in the first run's map gives each of its
    images a pose to compare with, so wrong places can be counted without a
    ground truth.
  - Confidence is the PnP inliers (depth from the keyframe's cloud if that is
    dense enough; hloc takes it from
    [laser scans](https://github.com/cvg/Hierarchical-Localization/blob/master/hloc/localize_inloc.py)),
    the lead over the second-best place, and several images in a row that agree.
    Set the threshold so that no wrong place passes: a missed landmark costs
    nothing, the next one comes.
  - Compare a bag of words ([DBoW2](https://github.com/dorian3d/DBoW2), its own
    BSD-like licence) with a learned descriptor
    ([EigenPlaces](https://github.com/gmberton/EigenPlaces) with a ResNet-18,
    MIT), and [MegaLoc](https://github.com/gmberton/MegaLoc) (MIT, much heavier)
    as the upper bound. Time them on the Pi 5 beside a running `mslam`, because
    the matcher never stops.
  - Needs two real recordings of the same place, with frames
    (`remote_recorder --camera`): in msim only some surfaces of `fab` have photo
    textures.
- [ ] **4. Start and recovery.** In Initializing, Lost and WaitingForPose a
  confident landmark starts the alignment at its pose, as `SetPose` does. The
  sensor must stand still for it, as today.
- [ ] **5. While tracking.** When a confident landmark says another place than
  the tracked pose, by more than the image's own error:
  - align the last scans there, put together with the tracked motion because
    there is no still window. They must fit about as well as at the tracked
    pose, or better [judgment];
  - move the pose by the difference at the image's stamp
    (`Slam::changeFrame()`), so the time the matching took does not matter;
  - log each update and count it in the status, as one number.

**Acceptance [judgment]:**

- No update to a wrong place, in any run.
- With the camera off, or a map without landmarks, the poses equal today's to
  the last digit. With landmarks, so do the poses of a run that never left the
  right place.
- Without an initial pose, the start is found wherever the map has landmarks,
  and refused in the map of another place.
- A run that leaves the map and comes back localizes itself again, without a
  `SetPose`.
- Started in the wrong one of two rooms of the same shape (a new msim scene),
  the next landmark puts the pose right while the sensor moves.
- Live equals replay: a match takes effect at a scan fixed by the stamps, not
  when it happens to be ready, and RANSAC has a fixed seed.

**To decide (owner):**

- Whether tags come first. An
  [AprilTag](https://github.com/AprilRobotics/apriltag) at a known place does a
  landmark's job without a matcher: its number says which one it is, and the
  run's images that show it say where it is. With a few of them (in msim,
  pictures on boxes) steps 4 and 5 can be built and tested before step 3 is
  solved. Proposed: yes.
- Whether a landmark may move the pose when the scan does not confirm it, for
  example after the furniture was moved. Proposed: no.
- Dependencies: OpenCV for features and PnP, ONNX Runtime for a learned
  descriptor. Either would sit in an optional library, so `slam` links neither.

## Features

- [ ] A run saved as one folder: map, trajectory, keyframes, loop closures,
  images and configuration ([above](#saving-a-run-as-one-folder)). Comes first.
  Not started.
- [ ] Self-localization from camera landmarks, which are keyframes with images
  from a run folder: in localization mode an image of a known place gives the
  pose, at the start and at any time after
  ([above](#self-localization-from-camera-landmarks)). Not started.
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
- [ ] Localization start anywhere in the map from points alone, without a hint
  or a camera. In a house-sized map a config change already does it: 55 of 56
  starts found, none wrong, in 1.2 to 1.6 s at 2 threads on the dev machine
  (`docs/engineering_notes.md`, "Whole-map start from points alone"). Nothing is
  built.
  - A setting that makes the whole map the search window (a missing
    `initial_pose` means the map's origin today), also to bring a Lost pose back
    once the sensor is still.
  - First measure other starts, because all of these were at the same spot of
    their map (`two_rooms_relocalize.yaml`, recordings cut to begin elsewhere),
    similar rooms (msim's `office`) and the Pi 5.
  - Compare the accepted poses of all hints before taking one: `Localizer` stops
    at the first [code].
  - If the scoring does not scale:
    [MapClosures](https://github.com/PRBonn/MapClosures) (MIT, C++ with OpenCV;
    matches bird's-eye images of the points, by default in 0.5 m cells) or
    [3D-BBS](https://github.com/KOKIAOKI/3d_bbs) (MIT; branch and bound over the
    whole map; has a CPU build, but publishes only GPU times).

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
  back is a `SetPose`. The Lost and recover values are untuned.
  [Camera landmarks](#self-localization-from-camera-landmarks) would bring it
  back, and so would the start from points alone (under [Features](#features)).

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
- Who needs what: the images of a [run folder](#saving-a-run-as-one-folder) need
  comparable stamps;
  [self-localization](#self-localization-from-camera-landmarks) also needs the
  intrinsics and the mounting pose.
