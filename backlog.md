# Backlog

Open work only, checked against the code on 2026-12-26; newer items carry their
own date. Finished work and its measurements are in `docs/engineering_notes.md`
(confidence, IMU extrinsic, camera, deskew, trajectory export, saved runs) and
`docs/localization_history.md`; more known limits are in `AGENTS.md`, "Known open
issues".

Tags: **[code]** read in the source, **[computed]** derived, **[judgment]**
opinion.

## Saved runs

What is there: readme, "Saving a run", and `docs/arch.md`, "Saved runs". Open:

- [ ] **Saving on a Pi 5 while `mslam` runs:** how long a save waits for the back
  end, and whether scans are dropped while 120 MB are written. On the Mac the wait
  was below 0.2 s at real speed, and the copy about 1 ms (engineering notes, "Saved
  runs").
- [ ] **Images in the 3D view of `run_viewer`** (2026-12-28). Today the image of a
  keyframe is shown beside the 3D view and follows the time cursor. The pinned
  Rerun (0.47.0) can also draw it in the 3D view, on a camera frustum at the
  keyframe's pose: tried with made-up images and a made-up mounting. What is missing
  is in the run folder: the intrinsics and the mounting pose ([Camera](#camera)).
  To look at, a nominal value marked as such would do [judgment].
- Later perhaps: the viewer's Reset offers to save first.
- Settings that will come from somewhere else than the file and the command line,
  the viewer ([Parameters](#parameters-view-edit-and-save-from-the-viewer)) or a
  calibration in the recording ([IMU extrinsic](#imu-extrinsic)), have to be listed
  in `run.json` like the command line's, or the run is refused.

**To decide (owner):**

- Whether `mslam` also records a live run, so that it can always be made again.
  Today `remote_recorder` has to run beside it. Proposed: not at first.
- Where recordings and runs with images live. They show people and rooms, and
  this repository is public, Git LFS included.

## Self-localization from camera landmarks

Rescoped on 2026-12-24 from the keyframe-map idea of 2026-12-23; nothing is
built. It will read the [run folder](#saved-runs) of the mapping run. In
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
- **The run folder has the landmarks:** for each keyframe its pose, with the loop
  closures applied, its image, and the cloud of everything it saw, thinned to one
  point per voxel. Only `pose_graph` runs have keyframes.
- **No image reaches the `Localizer`.** When the run can be saved (`--save-run`,
  `runs_folder`) the frames reach the pipeline, live and in a replay, but only to
  become the images of keyframes. They carry no intrinsics or mounting pose [code].
- **A camera knows a place only when it faces about the same way**, while the
  Mid360 sees all around. An aisle has to be mapped in both directions to be
  known in both. Images of later visits could add the other one
  ([below](#a-map-that-captures-the-space)).

### Steps

- [ ] **1. Images while localizing.** Frames as an input beside the LiDAR and
  the IMU, paired by stamp, live and in a replay. `SlamPipeline::pushFrame()`
  already takes them in both, but nothing uses them while localizing. This is
  where the intrinsics and the mounting pose are needed first
  ([Camera](#camera)). `CameraRelay` stays as it is, for the viewer.
- [ ] **2. Landmarks from the run folder.** `--map <folder>` loads them with the
  map. A run without images, or a bare PLY, has none.
  - The pose of a landmark is the sensor's at the image's stamp, from
    `trajectory.tum`.
  - After a switch from mapping, the keyframes of the running session are the
    landmarks (`SlamPipeline::runGraph()` keeps them). No folder is needed.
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

Order of the items of 2026-12-28, once work on them starts [judgment]: the execution
times, and steps 1 and 2 of the blocked LiDAR, are small and depend on nothing else.
The offline test of place recognition (its step 1) comes before the blocked LiDAR's
steps 3 to 5, because a map on hold needs a way back.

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
- [ ] Camera: intrinsics and mounting pose, on-board camera ([below](#camera)).
- [ ] Blocked LiDAR: bridge the gap, keep misplaced scans out of the map, find the
  way back ([below](#blocked-sensors-and-a-map-that-grows-only-when-trusted)). Not
  started.
- [ ] Place recognition: a descriptor per keyframe finds a place again without a
  pose, for the way back after a blocked LiDAR, for localization and for loops
  ([below](#place-recognition-from-the-points)). Not started.
- [ ] A map that captures the space (2026-12-29): beside the points, what is empty,
  what moves, what it looks like, and the images of later visits, all from saved runs
  ([below](#a-map-that-captures-the-space)). Not started.
- [ ] Execution times in `GetStatus` and the viewer (2026-12-28): the whole scan and
  each stage, against the 48 ms a scan has. Not started.
  - The pipeline already times its stages (IMU prediction, deskew, filter, neighbour
    search, normals, assembly, solve, map insertion, back end), but as sums over the
    run, which only `bench_slam` reads. Live there are log lines for some of them,
    and a warning for dropped scans [code].
  - Publish the last, mean and maximum of the recent scans, because a sum hides the
    slow scan, with the count of dropped scans and of scans that waited for the IMU
    in vain.
  - Log the time of a whole scan against the deadline too: a known gap of
    MSLAM-REQ-005 (`requirements.md`).
  - The times may change no result, and stay out of the run folder, which two
    replays have to write byte for byte alike.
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
    [place recognition](#place-recognition-from-the-points),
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
    decide it. The simulator cannot: its gyro is the instantaneous rate. The offset
    also shifts which samples a scan gets (`ImuScanSynchronizer`).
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
- **A Lost pose can be Tracking again at a wrong place** (2026-12-28). Outside the
  map the pose runs away, and 5 scans in a row that fit (0.24 s; matched 0.7, RMS
  0.05 m) end Lost, wherever it is by then. `full-house-fast` in the `full-house` map,
  64 runs that differ only by rounding: 15 were Tracking again 3 to 5 m off, for 1 to
  17 s; 1 found the true pose; the other 48 waited for a `SetPose` after 10 s. On 12
  other walks that leave their map it was 21 of 384 runs. The Lost and recover values
  are untuned, and nothing checks how far the pose ran.
  [Camera landmarks](#self-localization-from-camera-landmarks) would bring the pose
  back, and so would [place recognition](#place-recognition-from-the-points) or the
  start from points alone (under [Features](#features)).

### IMU extrinsic

Done: the config key `imu_extrinsic` is applied and set in the shipped configs
(readme, "IMU extrinsic"). It changed the first-round correction by about 1 %, so
what is left is small:

- [ ] **Carry it with the data**, so a `.pbscan` replays with the values it was
  recorded with: a sensor description in msensor, served live and written at the
  head of a recording, for this and for the camera's intrinsics and mounting pose
  ([Camera](#camera)). It needs a rule for which wins, the config or the recording,
  and a warning when they differ. Old recordings have none, which means identity.
- [ ] **`dense_cloud`:** warn when its extrinsic differs from the one in the
  trajectory's TUM header, as it does for the deskew mode.
- [ ] **msim:** a non-identity extrinsic, for a known truth. The only checks so far
  are unit tests and recordings without ground truth.

**To decide (owner):** whether the last two stay. Proposed: keep only the first.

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
- Moving vehicles in msim, like the walking people (`people:` in a scene,
  `src/msim/people.py`; the ray caster is time-aware).
- Not checked: the simulator's camera on Linux with `MUJOCO_GL=egl` (`osmesa`
  works).

## Blocked sensors and a map that grows only when trusted

Two ideas of 2026-12-28 that are one piece of work: what the pose does while the
LiDAR gives nothing, and what may enter the map afterwards. Nothing is built.

### Where it stands

| Failure | Noticed by | What happens [code] |
| --- | --- | --- |
| LiDAR weak in a direction (corridor) | `poorly_constrained` | the IMU decides that direction in the same solve, at a fixed weight |
| LiDAR covered: scans come, nothing matches | `poorly_constrained`, at the third scan | the pose follows the IMU, but after each scan the velocity goes back to that of the last good one |
| No scans at all | `scan_age_ms` in `GetStatus`, remote sensor only | no new pose: the scan is the clock of the pipeline |
| No IMU | `imu_age_ms`, remote sensor only, and a log line | LiDAR alone, without deskew; live, each scan first waits 50 ms for the IMU, longer than the 48 ms to the next scan, so scans are dropped [computed] |

- **Weak is handled, blind is not.** While the LiDAR sees something, the shift to
  the IMU is part of the solve and needs no switch; better weights are an item of
  their own ([Sensor weights](#sensor-weights-and-a-calibrated-covariance)). A blind
  LiDAR and the way back from it need changes to the algorithm.
- **There is no other sensor to switch to.** The estimator does not use the camera;
  wheel odometry and GNSS are not started ([Features](#features)).
- **The map takes everything.** Every registered scan enters the map and a keyframe,
  whatever its fit [code]. The first scans after a cover enter where the pose has
  drifted to, the next ones match those, and the flag clears: a second layer of the
  map, without a warning.

Replays of two recordings with the LiDAR covered for a while, from 18 start times
(engineering notes, "Covered LiDAR, an experiment"). How many of the 18 end within
2 cm of the uncovered run:

| Covered for | `odometry` today | `pose_graph` today | `odometry`, trial of steps 2 and 3 |
| --- | --- | --- | --- |
| 1 s | 16 | 18 | 18 |
| 2 s | 4 | 16 | 16 |
| 3 s | 2 | 12 | 10 |
| 5 s | 1 | 5 | 3 |

- Today's other runs ended 0.1 to 5 m off. In every one of them the flag had cleared
  5 to 21 scans after the cover.
- The pose graph repairs a drift below `loop_search_radius` (2 m) when the path comes
  back: 28 of 33 such runs, and 0 of 16 with more drift.
- Partly covered for 5 s (`odometry`, 4 starts): 4 runs recover with half of the view
  open, 3 with a quarter, 1 with a tenth or less.
- It happens without a cover too: in `full-house` three scans in a narrow place have
  no point left after the filters.

### Steps

- [ ] **1. The test:** an option of `bench_slam` that blanks the points of given
  scans, whole or in part. The program used for the table is not in the repository.
- [ ] **2. Keep the predicted velocity when nothing matches**, a few lines in
  `Slam::updateWithPreintegration()`. After 2 s it left 0.36 m of drift instead of
  1.19 m in `full-house`, 0.25 instead of 0.31 m in `living_room_garden`. For a sensor
  at rest it was worse from 3 s on (one start), so that case needs its own rule.
- [ ] **3. States for mapping**, like those of the `Localizer`: *Mapping*, *Holding*
  (the pose goes on, nothing enters the map or a keyframe) and *Returning* (scans fit
  the map from before the gap, and enter once enough in a row do).
  - **Open: what starts Holding.** "Nothing matched" comes too late for a partial
    cover: with 5 to 10 % of the view left, scans match something wrong.
    `poorly_constrained` would also stop the map in a corridor (set for all 1375
    scans in the middle of the simulated one, in a run that ended 1.5 mm from its
    start), and a low matched fraction would stop it in every new room.
  - The odometry edge across the gap needs wider sigmas, or the pose graph trusts
    the blind stretch like any other.
- [ ] **4. The way back. Step 3 must not ship without it:** a pose that has drifted
  out of reach never matches again, and 22 of the 25 failed runs with steps 2 and 3
  ended 20 m to 4 km away. Search around the last trusted pose, in a window that
  grows with the time, then by
  [place recognition](#place-recognition-from-the-points). Compare with the map from
  before the gap only, and check the place, not just the fit ("A Lost pose can be
  Tracking again at a wrong place", [above](#localization)).
- [ ] **5. No way back in time:** start a new piece of map and join the two when a
  place is recognised, instead of holding forever.
  [MM-LINS](https://github.com/lian-yue0515/MM-LINS) does this for blinded LiDARs,
  with Scan Context (code without a licence, so to read only).
- [ ] **6. No scans at all:** say so in the status, publish the IMU's pose
  meanwhile, and stop waiting 50 ms per scan for an IMU known to be gone.
- More than a few seconds need another sensor. Wheel odometry is the cheapest
  [judgment].

**Acceptance [judgment]:**

- A run that never holds equals the references to the last digit. `full-house` will
  move (0.03 mm in the experiment).
- Covered for up to 2 s, every run recovers. After that each one recovers or says
  that it has not, and none maps at a wrong place.
- The simulated corridor and new rooms are mapped as today.
- Live equals replay: the states follow from the scans, not from the clock.

**To decide (owner):**

- `AGENTS.md` says "Trust is read-only". Proposed: it stays so for the solve, but the
  fit of a scan may decide whether the scan enters the map.
- Whether step 5 is wanted, or a run without a way back stays Holding until a Reset
  or a `SetPose`, which mapping refuses today [code]. Proposed: step 5.

## Place recognition from the points

Idea of 2026-12-28, after [Scan Context](https://github.com/gisbi-kim/scancontext)
(Kim and Kim, IROS 2018): each keyframe gets a small descriptor of the shape around
it, and comparing descriptors finds the place again without a pose. Nothing is
built.

| Use | Today | With descriptors |
| --- | --- | --- |
| After a [blocked LiDAR](#blocked-sensors-and-a-map-that-grows-only-when-trusted) | nothing | candidates for the way back |
| Localization, start and Lost | one hint and a search window around it, at most the whole map (under [Features](#features)) | ranked hints |
| Loops | the nearest keyframe within 2 m of the drifted pose, so a loop with more drift is never tried [code] | candidates from the whole run |

### Where it stands

- **The input is there.** `Keyframe::view` is the cloud of everything a keyframe saw,
  and a run folder has it too, so descriptors can be computed when a run is loaded.
  Its format does not change.
- **The descriptor of the paper is a poor fit indoors.** It keeps the highest point
  of each bin of a polar grid, which is the ceiling. The README of its code says it
  was made for outdoor clouds. Counting the occupied height slices of a bin works
  better.
  Revisits in `full-house` whose first match, or one of the first three, is within
  1 m (engineering notes, "Finding a keyframe again from its points"):

  | A bin holds | one keyframe | five merged |
  | --- | --- | --- |
  | the highest point (the paper) | 30 / 54 % | 53 / 68 % |
  | the occupied height slices | 47 / 68 % | 74 / 84 % |

- **It proposes, ICP decides.** In `full-house` no threshold kept the wrong places out
  without losing most of the right ones. The heading of a right match is mostly within
  a few degrees; the position is only "near this keyframe".
- **Loops need it least.** The three recordings known to come back to their start have
  drifted less than 1 m by then (0.9 m on `neighboorhood`), so today's 2 m suffice.

| Code to compare with | Licence | Note |
| --- | --- | --- |
| Scan Context | CC BY-NC-SA 4.0, not commercial | the idea is about 200 lines to write ourselves [judgment] |
| [SOLiD](https://github.com/sparolab/SOLiD) | BSD-3 | made for a narrow field of view, comes with a Mid-360 configuration |
| [MapClosures](https://github.com/PRBonn/MapClosures) | MIT | bird's-eye images of the points; needs OpenCV |
| [STD](https://github.com/hku-mars/STD) | GPLv2, commercial use on request | triangles of key points; tried on a Livox Avia |

### Steps

- [ ] **1. A retrieval test on run folders**, offline: a second walk
  (`full-house-fast` and `living-room-v2` in `full-house`), outdoors
  (`neighboorhood`), similar rooms (msim's `office`). Compare our own height slices
  with SOLiD and MapClosures.
- [ ] **2. The descriptor in the back end**, computed when a keyframe is sealed, from
  its view and its neighbours'.
- [ ] **3. Hints for the `Localizer`** and for the way back: the best places in turn,
  each verified as today. Compare the accepted poses before taking one.
- [ ] **4. Loop candidates**, beside the radius, only when a recording needs them.
  From 1 m away the verification needs a coarse stage first: its gate is 0.2 m.

**Acceptance [judgment]:** no wrong place accepted in any run; the same poses to the
last digit with it off, and at any thread count with it on.

**To decide (owner):**

- What comes first. Proposed: the way back and localization, then loops, whose policy
  stays as it is by the owner's choice.
- Our own descriptor or a library. Proposed: decide after step 1.

## A map that captures the space

Idea of 2026-12-29; nothing is built. `map.ply` answers one question: where exactly
the sensor is, once the place is roughly known. What else can a map hold, for later
runs that localize in it and for people who look at it? The file format is not open:
it stays the [run folder](#saved-runs) (others were compared at commit `6c0a277`).

**Principle [judgment]: keep what was seen and from where, compute the rest.** The run
folder keeps it: keyframes with a pose, a cloud and an image, and the edges between
them. So the folder is the map, and `map.ply` is one form of it. Other forms answer
other questions, and each can be deleted and computed again, with a better method or
after another visit.

| A question to the map | What answers it | Today |
| --- | --- | --- |
| Where exactly am I? | points with normals | `map.ply` |
| Which place is this? | images with a pose, descriptors of the points | the images are in the folder, unused; planned: [camera landmarks](#self-localization-from-camera-landmarks), [place recognition](#place-recognition-from-the-points) |
| Is it empty there, or was it never seen? | a grid of occupied, empty and unknown cells | nothing |
| Does this stay, or does it move? | the same grid, over time and over several visits | nothing |
| What does it look like from there? | a coloured dense cloud, a mesh, a Gaussian splat | one image per keyframe; `dense_cloud --color`, with a placeholder calibration |
| What is it? | names: room, door, shelf | nothing |

### Where it stands

- **Localization uses one file of the folder.** `--map <folder>` takes its `map.ply`;
  the keyframes, their clouds and their images are not read [code].
- **The map knows only what was hit.** A point has a position, an intensity and a
  normal, but not when or from where it was seen [code]. Empty space and space never
  looked at are the same, and a person who walked by is as solid as a wall.
- **Localization cannot tell them apart either:** a scan point that matches nothing
  counts the same where the map is empty and where it ends [code].
- **A run that localizes adds nothing.** It makes no keyframes [code], so what it saw
  from another side, or in another light, is lost to the next run.
- **Real images to try this on** exist since 2026-12-29: `living-room-with-camera`,
  63 s with 629 frames, stamped within the time of the scans. A run of it has an image
  for each of its 137 keyframes: 14 MB of images, 16 MB of keyframe clouds and 4 MB of
  `map.ply`, from a recording of 223 MB.

### What images from known positions can do for localization

From the simplest to the hardest [judgment]:

1. **Find the place:** the image of a keyframe as a
   [landmark](#self-localization-from-camera-landmarks). It works near the mapped path,
   facing about the same way.
2. **Find it from other directions too.** Either later visits add their images (step 2),
   or views are rendered from the map where no photo was taken. In
   [a comparison of map forms](https://arxiv.org/abs/2408.11966), this many images of
   the way back were localized:

   | Mapped with | Found in the photos | Found in rendered views |
   | --- | --- | --- |
   | a front camera | 4 % | 33 % (mesh) |
   | a front and a side camera | 39 % | 75 % (NeRF) |

   So rendering helps, but a second walk or a second camera comes first [judgment].
3. **Hold the pose where the points cannot**, as along a corridor. The map keeps an
   image patch with each point and the live image is aligned to the patches, as in
   [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2) (GPLv2). That is a camera term
   in the estimator, which the landmarks leave out on purpose: not before 1 works.

### Steps

- [ ] **1. Occupied, empty, never seen.** A tool beside `dense_cloud` follows the rays
  of a run through a grid, from the sensor to each point. It needs the recording, but
  no camera.
  - First a test, offline: can the grid tell a wrong place? There, scan points should
    fall into cells known to be empty [judgment]. `full-house-fast` in the `full-house`
    map gives wrong places ([Localization](#localization)); `living-room-v2` is
    tracked in the same map to its end.
  - Then what moves: a cell seen filled and later empty. The points to align to can
    leave it out, for scenes that change (readme, "Limits"). msim's `office`, with and
    without its people, has the truth; moved furniture needs a new recording. To
    compare with: [DUFOMap](https://github.com/KTH-RPL/dufomap) (BSD-3), which shows an
    example with a Mid360.
  - A slice of the grid is a floor plan for path planning.
- [ ] **2. Later visits add to the map.** A run that localizes saves keyframes too,
  while it is Tracking: pose in the map frame, cloud, image. Each visit stays a folder
  of its own, because a saved run never changes, and its `run.json` already names the
  map it used, with the hash. `--map` then takes a map and its visits. The points to
  align to stay those of the first run, and no graphs are merged. It pays off once
  landmarks are read from the folder.
- [ ] **3. What it looks like.** Needs the intrinsics and the mounting pose
  ([Camera](#camera)).
  [direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration)
  finds the mounting pose without a target, also for LiDARs like the Mid360.
  - Colour for `dense_cloud` is there since 2026-12-30 (`--color`), with a
    [placeholder calibration](#camera). Open: seams between images of different
    brightness, and the tolerances of the test for hidden points, to be checked again
    with a real calibration.
  - An export of images, poses and points in
    [COLMAP's format](https://colmap.github.io/format.html). Existing tools make a
    Gaussian splat of that, for example
    [Brush](https://github.com/ArthurBrussee/brush) (Apache-2.0, also on a Mac).
  - First to look at, then as rendered views for the landmarks.
- Later, when something needs them: names of rooms and things, in layers above the
  geometry, as [Hydra](https://github.com/MIT-SPARK/Hydra) (BSD-2) builds them.

**Acceptance [judgment]:**

- The grid flags the wrong places of `full-house-fast`, and none of the 1465 scans of
  `living-room-v2`.
- Every new form is optional: without it a run opens and localizes as today, with the
  same poses to the last digit.

**To decide (owner):**

- What the map is for besides localization: path planning (the grid), looking at it (a
  splat) or finding things in it (names). That sets the order. Proposed: the grid
  first, because it needs no camera and may help localization as well.
- Whether the recording belongs to the map. The folder has averaged clouds and one
  image per keyframe; the grid, the colours and a splat need every point and frame.
  Proposed: yes, for a map worth keeping (3.5 MB per second with a camera).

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
- Whether the Mid360's `msensor_config.json` is included.

## Sensor weights and a calibrated covariance

The trust numbers (readme, "Trust in the pose") come from the scan match alone.
Until Step 3 they are optimistic and must not be presented as calibrated.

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

## Camera

The estimator uses no images; a saved run keeps one per keyframe. What is there:
`docs/engineering_notes.md`, "Camera".

- [ ] An on-board camera with `"remote_scanner": "local"`: mslam drives only the
  Mid360 there and links no camera driver, so there is nothing to relay.
- [ ] **Calibrate the camera** (2026-12-30). `config/camera_placeholder.jsonc` has
  rough values and no position. First a checkerboard for the intrinsics, with the
  lens distortion that `CameraCalibration` does not have yet. Then the mounting
  pose: measured by hand, or with the tool named in
  [the map's step 3](#a-map-that-captures-the-space). The two `msensor_config.json`
  (`config/`, `deployment/config/`) differ in `videoflip`, which changes both.
- [ ] Intrinsics and the camera's mounting pose: where they live (protocol,
  recording or config). Today a file given to `dense_cloud --color`. Proposed: one
  sensor description in msensor, with the [IMU extrinsic](#imu-extrinsic). Needed
  before any algorithm uses the images, and to draw the image in the 3D view at the
  sensor's pose.
- The stamps of image and scan are comparable on the real rig
  (`living-room-with-camera`). `OpenCvCamera` stamps on the host's wall clock
  (msensor `24dbd8b`), which a Mid360 follows only when the host is its PTP master.
- Who needs what: the images of a [run folder](#saved-runs) need comparable stamps;
  [self-localization](#self-localization-from-camera-landmarks) also needs the
  intrinsics and the mounting pose.
