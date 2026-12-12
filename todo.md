# TODO

## Localization-only mode (2026-12-08)

Run mslam against an existing, trusted map without adding to it: the map is
loaded at start and frozen, every scan is only registered against it, and the
pose is reported in the map's frame. A design review against the code
(software architect, Opus, max effort) found two blockers and fourteen
important issues in the first draft; its findings are folded in below. Tags:
**[code]** read in the source, **[computed]** worked out numerically,
**[judgment]** opinion, **[to measure]** not measured yet.

**Status (2026-12-08).** Plan, reviewed. Nothing implemented or measured.
The owner has not decided the design yet; "recommended" marks the proposal.

### Terms

- **Mapping session**: the run that made the map, for example
  `bench_slam --strategy pose_graph --save-map map.ply` on a recording. Its
  frame is the **map frame**: the sensor frame of its seed scans, z up when
  that session started level.
- **Localization session**: loads the map, takes a pose hint (the "origin":
  where the sensor is in the map frame), aligns once, then tracks.
- **Heading**: the direction of the sensor's x axis in the map's horizontal
  plane, `atan2(R(1,0), R(0,0))` (the ZYX yaw). It is not mslam's Euler `rz`.

### Facts the design rests on [code]

1. The pipeline is the only writer of the map, in three places: `addScan`
   (`SlamPipeline.cc:238`, from `insertAndPublish()` for seed and registered
   scans), `prune` (`:261`) and `clear` (`:343`, in `reset()`). `Slam` only
   reads it. `getPointCloudRepresentation()` is const but rebuilds a full copy
   (`VoxelHashMap.cc:287`); `initScan` calls it on every seed scan only to log
   a count (`SlamPipeline.cc:220`).
2. `Slam::ResetPose()` puts the state at the identity. The first IMU sample's
   `TryInitializeGravityAlignment()` (`Slam.cc:107`, called at `:133`) writes
   accelerometer roll and pitch into `rotation.x/y` and zeroes the velocity.
   `processImu` runs `Slam::Predict` and publishes the pose for every IMU
   sample (`SlamPipeline.cc:87-100`). Nothing can set the pose from outside.
3. Euler convention `R = Rx(roll) * Ry(pitch) * Rz(yaw)` (`Transform.cc`): yaw
   is innermost. The accelerometer formula (`estimateGravityAlignedRollPitch`)
   is only right at yaw 0.
   - A hint's heading must never be written into `rz` next to accelerometer
     roll and pitch: at a 90 deg heading that tilts gravity by 10 deg for a
     5/5 deg tilt and by 39 deg for 20/20 deg [computed].
   - `Rz(h) * Rx(r) * Ry(p)` is exact for gravity, but its heading is off by
     `atan2(sin r sin p, cos p)`: 0.44 deg at 5/5 deg, 1.75 deg at 10/10 deg,
     7.1 deg at 20/20 deg [computed]. The fine basin is a few degrees (fact 5).
   - The right composition: `R = Rz(h) * Ry(theta) * Rx(phi)` with
     `phi = atan2(g_y, g_z)` and `theta = atan2(-g_x, hypot(g_y, g_z))` from
     the mean specific force g, then `rotationToEuler(R)` (exact to 1e-16
     [computed by the review]).
4. Seeding assumes a still sensor: the first `kInitScans` = 10 scans are only
   range-filtered, inserted at the identity, each followed by
   `ResetImuPreintegration()`; `init_scan_count_` is never re-armed after a
   reset. The other map points went through the full preprocessing (range,
   intensity, voxel); `min_intensity` 50 alone drops about half the points.
5. The registration's basin is small: the gate (0.3 m in the integration
   config, 0.2 m in the owner's) and the map's search reach (`search_radius`
   x `resolution`, 0.1 m by default). `register_scans` (2026-11-16): a prior
   1.4 m / 0.47 rad off converged to a wrong pose and exited 0 (32 % matched,
   110 mm RMS); a prior 5 cm / 0.02 rad off was recovered.
6. Two different fits exist and their thresholds do not transfer.
   - `Slam::lastFit()` re-evaluates the last round's constraints at the final
     pose, over the preprocessed scan (`IcpWorkspace.cc:102`).
   - `ScanSequenceRegistration::add` searches afresh at the final pose in a
     second workspace, over the centroid-thinned cloud, on a private map whose
     search radius is `ceil(gate / resolution)`
     (`ScanSequenceRegistration.cc:40-46`, `72-90`). `LoopCloser` gates on
     that one and also needs a valid first round (`LoopCloser.cc:94-112`).
7. `NormalEstimator` is reset at every `Align` (`IcpWorkspace.cc:49`).
   - A normal is a pure function of the map content, the search radius, k and
     the query point; slots are only indices and constraints are assembled in
     correspondence order. Keeping the cache while the map is unchanged is
     therefore bitwise neutral.
   - Normals take 688 of 1759 ms on `living_room_garden`.
   - `setNumAdjacentVoxelSearch` changes every normal.
8. Maps on disk: `readPlyPointCloud` (`slam_io`) reads ascii and binary PLY,
   x y z, intensity optional, and skips unknown header keywords.
   - `bench_slam --save-map` writes the published map: with the pose graph the
     loop-corrected keyframe-owned voxels in the map frame
     (`living_room_garden`: 90311 points in 38234 voxels of 0.1 m); with
     odometry the registration map's increments.
   - `dense_cloud` writes the full-density cloud (3.67M points, 58.8 MB).
   - Live `mslam` cannot save a map.
9. Memory and transport limits:
   - `VoxelHashMap` reserves `max_points_per_voxel` slots per voxel
     (`VoxelHashMap.cc:45`): memory is voxels x N x 16 B, not 16 B per point.
   - `GetMap` fails above 64 MiB (`SlamServer.cc:17`).
   - `StreamMap` sends an oversized increment alone. The default chunk is
     65536 points, and a client may ask for up to 200000.
   - The viewer's map channel allows 64 MiB (`client/viewer.py:41`, `:323`);
     gRPC's default is 4 MiB.
10. Layering: `slam` (core) does no file I/O and does not link `slam_io`.
11. Control: gRPC handlers reach the SLAM thread through `ISlamControl`, and
    requests are applied between scans.
    - `requestReset` stops processing; the loop stays stopped until a Start
      RPC (`SlamRunner.cc:31`, `:65`).
    - `SlamPipeline::reset()` clears the map and calls `output_.reset()`. That
      bumps the map epoch, so every viewer drops its map
      (`SlamServer.cc:208`).
12. Strategy switch points that treat anything but `pose_graph` as odometry
    or fail on a new value:
    - `SlamServer.cc:734` (GetStatus);
    - `TumTrajectory.cc:132-141` ("frame = odom");
    - `toString(SlamStrategy)` throws on an unknown value (`IConfig.hh:95`);
    - the parsers in `JsonConfig.cc:40` and `bench_slam.cc:400`;
    - the server, which learns the strategy only from `updateGraphStatus`,
      called by the pose graph alone.
13. The live integration test counts `updateMapIncrement` calls as processed
    scans (`CountingOutput`, `test/integration/test_slam_integration.cc:209`).
14. On the first IMU-path update `previous_state_` is anchored at the
    predicted end state (`Slam.cc:273`).
15. `requirements.md`: MSLAM-REQ-005 says no scan shall be dropped because the
    previous one overran; MSLAM-REQ-007.1/.2 ask for a confidence figure and
    an interface for it.

### Design (recommended)

- **A. Frozen-map tracking.** The estimator runs directly in the map frame.
  The loaded map is the registration map and is never written. One
  registration per scan, as now; no odom frame.
  - For: the smallest change; no drift while the map covers the scene; no
    insertion cost.
  - Against: in unmapped or changed areas the scan finds few matches and the
    pose falls back to IMU-assisted dead reckoning. Every re-initialization is
    a jump in the only published pose.
- **B is rejected for v1.** B keeps odometry with its own local map and adds
  map matching that estimates `T_map_odom`.
  - It needs two registrations, still appends to a scratch map, and its
    output jumps at each correction.
  - Revisit only if a robot controller needs a continuous odom frame.
- **C comes later.** C is A plus a bounded scratch layer, used where the frozen
  map has no match and cleared at re-initialization. Build it only if
  measurements show the sensor getting lost in practice.
- **Where the code goes.**
  - The pipeline owns a `Localizer` only for this strategy, as it owns
    `backend_` only for the pose graph.
  - It dispatches to it at the top of `processSyncedScan`, `processScan` and
    `reset`, into methods used only by localization, so the odometry and
    pose-graph code stays textually unchanged.
  - The `Localizer` holds a pure `InitialAligner`, a pure state machine, and
    a `FrozenMap` value (fine map, coarse map, published chunks, statistics).
  - No second pipeline class: the runner, `bench_slam` and the tests share one
    `SlamPipeline`.
  - No general strategy interface yet: it would refactor the interleaved
    pose-graph code against the bit-exact references.
- **A third value of `slam.strategy`**, not a separate mode flag, so "pose
  graph + localization" cannot be represented.
- **Synchronous, on the SLAM thread.**
  - No result depends on timing.
  - Results are bit-identical at any thread count: the sweep runs in a fixed
    order, ties are broken by index, and the existing slot rules apply.
  - The live loop equals the synchronous replay.

### Switching to localization

- v1, at start: `slam.strategy: "localization"` with a top-level
  `localization` block (unknown keys rejected, like `pose_graph`).
  - `mslam --map <file.ply>` implies the strategy and overrides
    `localization.map`.
  - `bench_slam --strategy localization --map <file.ply>
    [--initial-pose x,y,z,heading]`.
- Later: a `FreezeMap` RPC that turns a running mapping session into
  localization.
  - With odometry it only means "stop inserting".
  - With the pose graph the registration map is in the odom frame while the
    trusted map is the keyframe map, so it means rebuilding the registration
    map from the corrected keyframes.
- Later: `LoadMap(path)` at runtime.

### Getting the map in

- v1: a PLY file, read at start by the program (`main.cc`, `bench_slam`, the
  tests) and handed to the core as points. A path in the config resolves
  against the config file's directory; a path on the command line, against
  the working directory. Recommended sources, all in the mapping session's
  frame:
  - `bench_slam --strategy pose_graph --save-map map.ply` (loop-corrected);
  - `dense_cloud -t traj.tum --voxel <m> -o dense.ply` (the densest). At load
    the first N points per voxel in file order survive, so thin it first.
  - `register_scans -o merged.ply`, or any external PLY in a z-up frame.
- v1, small: `mslam --save-map <file.ply>`.
  - On exit, after `finish()`, it writes the server's map (the `GetMap`
    concatenation). Today `finish()` only runs with `-t` (`main.cc:229-235`).
  - Live mapping can then feed localization without `bench_slam`.
  - Refused with the localization strategy: the map is the input.
- Provenance, as `comment` lines in the PLY header: strategy,
  `map.resolution`, `max_points_per_voxel`, the preprocessor settings, the
  recording and the config.
  - Readers that skip unknown keywords keep working; `plyFileSize()` must
    count the comment bytes.
  - At load, warn on a mismatch with the config, and check that the dominant
    floor normal is near +z.
- Later: a map bundle, `<name>.ply` plus `<name>.json` (format version, the
  mapping trajectory's TUM file, named poses such as `"dock"`), for named
  start poses and global search.

### Passing the origin

The hint is `[x, y, z, heading]` (m, rad) in the map frame.
- Roll and pitch always come from the accelerometer (the map frame is z up),
  and the alignment refines all six degrees of freedom.
- A hint also carries a search window: `position_sigma` (m) and
  `heading_sigma` (rad; pi or more is a full sweep). This is the role the
  covariance of rviz's `/initialpose` plays for AMCL.

| # | Way | When | For | Against |
| --- | --- | --- | --- | --- |
| 1 | Default: the identity, i.e. start where the mapping session started | robot with a dock | nothing to give | wrong if started elsewhere; the gates then reject it |
| 2 | Config `localization.initial_pose` (with the two sigmas) | fixed, known start | deterministic replays and tests | static |
| 3 | `--initial-pose x,y,z,heading` on `mslam` and `bench_slam` | scripts | no config edit | |
| 4 | gRPC `SetPose`: from `client/tools/set_pose.py`, a viewer tool (click the position, drag the heading, as rviz's 2D Pose Estimate) or a robot controller | someone knows roughly where | at runtime; the way out of `Lost` and `WaitingForPose` | proto and client work; hold still for the window |
| 5 | Resume: the last good pose, written by the program (temp file, then rename) every few seconds and at exit, read at the next start | robot switched off where it stopped | automatic | stale if moved while off (rejected, then 4) |
| 6 | Global search, no hint: candidates from the mapping trajectory x a heading sweep (or BBS, or FPFH + RANSAC as hdl_global_localization does), scored, refined, accepted only if unique | kidnapped robot | no operator | cost; symmetric places; needs the bundle |

v1 is 1 to 4.
- `Initializing` works through an ordered list of hint candidates.
- v1 fills the list with one hint: the command line's, else the config's,
  else the identity. 5 and 6 later append theirs.
- `SetPose` replaces the list at any time.

The `SetPose` contract (an additive proto change):
- `rpc SetPose(SetPoseRequest) returns (SetPoseReply)`, with
  `SetPoseRequest { double x; double y; optional double z; double heading;
  double position_sigma_m; double heading_sigma_rad; }`: the config's hint
  format.
  - Without z, the current z is used. Later: the map's floor height plus the
    sensor height seen in the scan, as Autoware's `map_height_fitter` does.
  - The review proposed a `PoseQuat` with roll and pitch ignored. The hint
    format is used instead so that heading is defined in one place.
- The reply returns at once with a `request_id`. `GetStatus` reports the
  outcome: accepted, rejected with a reason, or ambiguous.
- The latest request wins. It is applied between scans and does not stop
  processing, unlike `requestReset`.
- Errors:
  - FAILED_PRECONDITION for another strategy;
  - INVALID_ARGUMENT for non-finite values or a negative sigma;
  - UNAVAILABLE with no control attached (the server starts before
    `setControl`, `main.cc:155` against `:221`).

### Behaviour

States: `Initializing`, `Tracking`, `Lost`, `WaitingForPose`.

- **At construction:** publish the frozen map once, in chunks of at most
  65536 points (what `addScan` kept, in file order), and tell the output the
  strategy.
- **`Initializing`.**
  - The `Slam` estimator is not touched.
  - Every scan still goes through `sync_.take()`, or the 1000-sample
    synchronizer queue overflows.
  - Its IMU samples go to the `Localizer` (stillness check, mean specific
    force), not to `Slam::Predict`.
  - The window accumulates the normal `Preprocessor::process` output of
    `init_scans` scans (default 10). Ten scans cover the Mid360's elevation
    band; each scan sees only part of it.
  - Motion in the window restarts it: the gyro norm, or the specific force's
    distance from 1 g, above a threshold over contiguous samples.
  - When the window is full: compose the prior from the hint and the window's
    mean specific force (fact 3), align coarse to fine against the
    `FrozenMap` over the hint's window, then gate.
  - **Accepted:** `Slam::resetTo(T)`.
    - It sets position and rotation and zero velocity.
    - It keeps the biases: zero at start, the last good ones after a
      re-initialization.
    - It resets the preintegrator with those biases, sets
      `previous_state_ = state_` (fact 14), and marks the gravity alignment
      done.
    - Then `Tracking`. The window's scans get trajectory records at the
      accepted pose, because the sensor was still.
  - **Rejected:** a reason code goes into the status, and the next window
    starts, up to `init_attempts`; then `WaitingForPose`.
- **`Tracking`:** the normal per-scan path (predict, deskew, `Slam::Update`,
  publish), without insertion, pruning, back end or map increments. After
  each scan, `lastFit()` below `lost_min_matched_fraction` or above
  `lost_max_rms` for `lost_scans` consecutive scans moves to `Lost`.
- **`Lost`:** tracking goes on; ICP from the IMU prediction may recover when
  the scene comes back within the gate.
  - Back to `Tracking` after `recover_scans` scans that pass gates stricter
    than the Lost ones.
  - After `lost_timeout_s`, to `WaitingForPose`.
  - Never insert.
- **`WaitingForPose`:** no registration and no prediction. Only `SetPose` or
  Reset leaves it.
- **Reset RPC:**
  - The estimator (biases zeroed), the `Localizer` (back to `Initializing`
    with the start hints), the synchronizer and the records are reset.
  - The map is not cleared and `output_.reset()` is not called, so the map
    epoch stays and no viewer reloads the map.
  - Reset still leaves the loop stopped until Start, as for the other
    strategies.
- **`SetPose` RPC:** `Initializing` with the given hint; the window restarts.

Per processed scan the output gets exactly one `updateTransformedScan`, in
every state, and no `updateMapIncrement` after the initial publication. In
`Tracking` and `Lost` the pose is published per IMU sample, as now. In the
other states it is published once per scan:

| State | Pose | Transformed scan |
| --- | --- | --- |
| `Initializing` | the prior, constant (no prediction) | the scan at the prior, so the misalignment is visible |
| `Tracking` | the estimate | the scan at the estimate |
| `Lost` | the estimate, flagged | the scan at the estimate |
| `WaitingForPose` | the last good pose (or the prior), frozen | the scan at that pose |

The localization state travels in a new field of the pose message (`Pose3D`
field 7, stamped by the server from the last status) and in `GetStatus`.

### Steps

Each step is one engineer task with its tests, reviewed before the next.

- [ ] **Step 0a, feasibility probe.**
  - Add `register_scans --first-scans N` for `.pbscan` inputs. It drops the
    (0,0,0) misses, which `readPbscanPointCloud` keeps today
    (`PointCloudIO.cc:307`), and applies `min_distance_to_center`.
  - Measure the basin of the first scans of `living_room_garden` against its
    own pose-graph map: gates 0.3 / 0.5 / 1.0 m, map resolutions 0.1 / 0.25 /
    0.5 m, hint errors from 0.1 to 2 m and from 5 to 180 deg.
  - Find which recordings overlap (`living_room_garden`, `living-room-v2`,
    `full-house` and `full-house-fast` look like one house).
  - This only sizes the coarse stage. The numbers are optimistic: the first
    10 scans are keyframe 0 of that map, and they come from
    `ScanSequenceRegistration`'s settings, not the aligner's.
- [ ] **Step 1, configuration and switch points.**
  - `SlamStrategy::Localization`, and `LocalizationParameters` in
    `IConfig.hh`:
    - `map`, `initial_pose` (4 numbers), `initial_position_sigma`,
      `initial_heading_sigma`;
    - `init_scans`, `init_attempts`, the init gates and the stillness
      thresholds;
    - `lost_*`, `recover_*` and `lost_timeout_s`.

    The defaults are placeholders until Step 0b.
  - `parseLocalization`, with `rejectUnknownKeys`.
  - `validateLocalization(config)`, run after the command-line overrides as
    `validateDeskewTranslation` is (`JsonConfig.cc:142`, `bench_slam.cc:487`):
    a map is required, and `imu` and `lidar` must be on.
  - Every switch point of fact 12. The server is told the strategy at pipeline
    construction, for every strategy.
  - `mslam` moves to `getopt_long` (`--map`, `--initial-pose`, `--save-map`).
  - `bench_slam --strategy localization --map --initial-pose`.
  - Tests in `test_json_config`.
- [ ] **Step 2, the frozen map.**
  - A `FrozenMap`, built from points in the core:
    - the fine `VoxelHashMap` (the config's resolution, points per voxel and
      search radius), filled in file order;
    - the published chunks: what `addScan` kept, at most 65536 points each,
      as `shared_ptr<const PointCloud>`. The raw cloud is then freed.
    - statistics: points read and kept, voxels, bounding box, and the memory
      of the pool, the hash table, the chunks and later the normal caches;
    - an empty map is refused.
  - `VoxelHashMap::freeze()`: after it, `addScan`, `prune`, `clear` and
    `setNumAdjacentVoxelSearch` throw, so "never written" is enforced. The
    review proposed a read-only decorator instead; that would add a virtual
    hop to every neighbour query.
  - `std::optional<std::uint64_t> IMap::contentVersion() const`.
    - The default, `nullopt`, means unknown, which is today's behaviour, so
      the test doubles `StaticMap` and `TestMap` need no change.
    - `VoxelHashMap` takes a value from one process-wide atomic counter at
      construction and on every change: an `addScan` that inserted, a `prune`
      that erased, `clear`, `setNumAdjacentVoxelSearch`. The rebuild of the
      point copy is not a change.
  - `NullSlamOutput` overrides the shared `updateMapIncrement` overload as a
    no-op; today it copies (`SlamOutput.hh:42`).
  - PLY provenance comments: the writer, `plyFileSize`, the reader's warnings.
  - Tests: PLY round trip, chunk sizes, `freeze()` throws, the version changes
    exactly on changes.
- [ ] **Step 3, `Slam::resetTo(T)`.** Not `setPose`, which is a free function
  in `Transform.hh:28-30`. It does what Behaviour describes.
  - A helper composes a rotation from heading and specific force (fact 3). It
    refuses a pose whose x axis is within about 5 deg of vertical.
  - Tests in `test_slam`:
    - `R^T e_z = g` and `heading(R) = h` at several tilts and headings, 90 deg
      included;
    - the next IMU sample does not overwrite roll and pitch;
    - the first IMU factor after `resetTo` starts at the reset state.
- [ ] **Step 4a, the fresh fit, extracted.**
  - Move the fit measurement out of `ScanSequenceRegistration::add` into
    `RegistrationFit measureFit(IcpWorkspace &, const IMap &, const
    PointCloud &, const Eigen::Affine3d &)`.
  - It is a pure move: the same objects, the same call order, the same
    in-order RMS loop.
  - Accepted when the `register_scans` references (b and c on
    `test/data/registration`) and the pose-graph references are unchanged,
    compared with a binary built before the change with the same toolchain.
- [ ] **Step 4b, `InitialAligner`.** Pure: fine and coarse maps in, prior and
  window out.
  - The coarse map holds centroid-thinned frozen points at
    `init_coarse_resolution`, with its own search radius `ceil(gate /
    resolution)`.
  - The fine map's radius is never changed. At a radius of 8, a query with
    nothing near probes (2*8+1)^3 = 4913 voxels, and a radius change would
    invalidate the normal cache.
  - The window is thinned per stage with VoxelGrid centroids.
  - Candidates: a heading sweep from `heading_sigma` and position offsets
    from `position_sigma`. Score every candidate cheaply, run ICP on the best
    k, and keep the scores.
  - Acceptance, on the fresh fit:
    - a minimum absolute number of matches, a matched fraction and an RMS;
    - uniqueness: the best candidate must beat, by a margin, the best one
      that converged more than `d_sep` / `theta_sep` away;
    - degeneracy: the smallest eigenvalues of the 6x6 point-to-plane
      information `sum [n; q x n][n; q x n]^T` at the final pose. This is
      also a first confidence figure for MSLAM-REQ-007.1.
  - It returns pose, fit, ambiguity, degeneracy and a reason code.
  - A time budget, measured on the Pi 5: target 1 s or less.
  - Synthetic tests:
    - the basin, and rejection outside it;
    - a square room, whose 90 deg symmetry inside the sweep must come out
      ambiguous;
    - a tilted sensor at a 90 deg heading.
- [ ] **Step 4c, the `Localizer` state machine.** Pure, tested with a fake
  aligner.
  - It covers:
    - the states and their transitions;
    - the hint candidates, the attempts and the stillness check;
    - the Lost hysteresis and timeout;
    - Reset, and `SetPose` (latest wins);
    - the outputs of the table above.
  - It adds `lastScanTracked()`, answered after the scan is processed.
    `seeding()` is queried before a scan is processed (`bench_slam.cc:540`), so
    it cannot say whether the last init scan got a pose.
- [ ] **Step 0b, the real basin and gates.**
  - Measured with the aligner on the cross-session pairs of Step 0a, and in
    the simulator on a second scripted `two_rooms` trajectory that starts
    elsewhere after a still period (also used in Step 8).
  - What it measures:
    - the success rate per hint error;
    - the gate table (init and Lost) and its false-accept rate;
    - the coarse resolution and the sweep defaults;
    - the time per alignment.
  - Also try a robust loss against changed scenes, for localization only and
    off by default. moptim has Huber, Cauchy and Geman-McClure
    (`LossFunction.hh`, used by `ChunkedCost`).
  - The defaults of Step 1 are set from these results.
- [ ] **Step 4d, pipeline integration.**
  - The early dispatch, and the map published at construction.
  - The output contract above: one transformed scan per processed scan.
  - Records:
    - the accepted window's rows are written at acceptance;
    - rejected and waiting scans get no rows;
    - Lost rows are kept.
  - The TUM header says "frame = map (localized against <file>, frozen)" and
    carries the map path and a content hash.
  - A `bench_slam` `localization:` line:
    - the attempts, and the scan the alignment was accepted at;
    - tracked and Lost scans, with the longest Lost run;
    - the fit ranges, map points and voxels, and the time per alignment.
  - An exemption from MSLAM-REQ-005, in the docs, for the states other than
    `Tracking`: a synchronous alignment drops scans live.
  - The sensor must stay still until the first tracked scan. Motion, or a gap
    in the IMU stream, before it discards the acceptance. After about 5 s of
    stall the `SensorInput` IMU queue starts dropping samples
    (`SensorInput.hh:29`).
- [ ] **Step 4e, test harness and integration suite.**
  - `CountingOutput` counts transformed scans: one per processed scan in every
    strategy, so odometry and the pose graph keep working.
  - Suite `SlamLocalization` (one CTest entry): map `living_room_garden` with
    `mslam_pose_graph.jsonc` inside the test (no binary map checked in),
    freeze it, and localize the same recording from the identity.
  - It checks the plumbing, not accuracy, because the init window is the
    map's own keyframe 0. It checks:
    - no Lost scan;
    - the per-scan deviation from the mapping run's rows stays below the
      mapping trajectory's own seams (max 9.9 mm and 11.0 mrad);
    - `contentVersion()` unchanged;
    - 1 and 4 threads equal bit for bit, and the live loop equal to the
      synchronous replay.
  - A hint perturbed inside the basin converges to within [to measure] mm of
    the unperturbed run. A hint far outside ends in `WaitingForPose`.
  - Cross-session pairs from Step 0b, if any exist (for example the
    `full-house` map with `full-house-fast` localized).
- [ ] **Step 5, control and status (C++).**
  - `ISlamControl::requestSetPose`: latest wins, applied between scans, no
    stop.
  - The proto changes:
    - `SetPose`;
    - `SLAM_STRATEGY_LOCALIZATION = 2`;
    - the pose's state field;
    - in `SlamStatus`: the state, the reason of the last rejection, the request
      id it answers, the last fit, the init confidence, map points, and Lost
      scans.
  - `ISlamOutput::updateLocalizationStatus()`, a no-op by default.
  - The error codes above.
  - `test_slam_server` cases over the wire.
- [ ] **Step 6, clients (Python).**
  - Regenerate only `slam_pb2*`.
  - `client/tools/set_pose.py`.
  - The state next to the viewer's LEDs.
  - Then the viser tool: click the position, drag the heading, with the scan
    drawn at the prior as feedback.
  - Tests in `client/tests`. The viewer already treats an unknown strategy
    value as the `StreamMap` path (`keyframe_stream.py`, `sensor_status.py`).
- [ ] **Step 7, normals across scans.**
  - `IcpWorkspace::begin` keeps the normal cache when the map pointer and
    `contentVersion()` are equal and not `nullopt`.
  - A size cap clears it in `begin()`; that stays neutral.
  - Bitwise neutral in every strategy (fact 7).
  - Measure the normals time and the cache memory on `living_room_garden`.
- [ ] **Step 8, ground truth and references.**
  - Simulator, on the macOS host:
    - a `two_rooms` map built from the ground truth (`--gt-log`, then TUM,
      then `dense_cloud`);
    - the second trajectory of Step 0b, localized with the true start pose
      and with perturbed ones;
    - the error measured with `msim compare`. This is the only accuracy check
      against truth.
  - The odometry and pose-graph `bench_slam` poses and the `register_scans`
    references are unchanged to the last digit.
  - `ctest --preset gcc` and every integration suite pass.
- [ ] **Step 9, docs.**
  - readme: the strategy table, and a Localization section (making a map, the
    origin, the command line, the states, the REQ-005 exemption, the `GetMap`
    limit, the limits).
  - `docs/arch.md`: the frames, and the rule that the frozen map is never
    written.
  - `AGENTS.md` references and `client/README.md`.
  - A localization requirement in `requirements.md`, worded with the owner.

### Acceptance

- Odometry, pose-graph and `register_scans` results unchanged to the last
  digit.
- In localization the map is never written: `contentVersion()` is the same
  from load to the end, and `freeze()` throws on any write.
- `living_room_garden` self-localization: no Lost scan, and the per-scan
  deviation from the mapping trajectory stays within its seams.
- Over the Step 0b grid of perturbed hints, every accepted initialization lies
  within d / theta of the reference. A symmetry inside the sweep window is
  rejected as ambiguous; symmetries outside it are a documented limit.
- Bit-identical at 1, 4 and 0 threads, and live = synchronous.
- Simulator error within a bound set by the first measurement.
- Time per scan no more than odometry's on the same recording, and lower once
  Step 7 lands. Without the normal cache it only saves `map_insert`: 13.8 of
  1759 ms.

### Limits and open questions

- The map frame must be z up for the IMU factor. mslam's maps are, when the
  mapping session started level (the "Tilted start" open issue); an external
  map may need a transform first.
- Changed scenes (moved furniture, people): there is no robust loss today, and
  only the gate rejects outliers. Step 0b measures one.
- Unmapped areas end in `Lost`, then `WaitingForPose` (option C later).
- The sensor must be still for the init window (about 0.5 s) and until the
  first tracked scan, as mapping's seeding assumes.
- The hint's z: the viewer cannot give one, so it takes the current z.
- Large maps:
  - memory: voxels x N x 16 B, plus the hash table, the chunks and the normal
    caches;
  - load time;
  - `GetMap` fails above 64 MiB;
  - the Pi 5 is unmeasured.
- Self-similar places (square rooms, corridors, a window that sees mostly
  floor and ceiling) are rejected as ambiguous or degenerate only inside the
  sweep.
- Preprocessing should match the mapping session's (`min_intensity`, voxel,
  range): the map's points went through it, and the PLY comments make a
  mismatch visible.
- Out of scope: extending a map in a later session (multi-session mapping).

### Found during the review (not fixed)

- Start, Stop and Reset return OK silently when no control is attached
  (`SlamServer.cc:660-684`), and the server starts before `setControl`.
- `ResetImuPreintegration()` resets the preintegrator with
  `previous_state_`'s biases, which `ResetPose()` never clears
  (`Slam.cc:92-105`). After a Reset, the first window integrates with stale
  biases.
- `initScan` rebuilds the map's full point copy on every seed scan, only to
  log its size (`SlamPipeline.cc:220`).
