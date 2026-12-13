# TODO

## Localization-only mode (2026-12-08)
- Map saving (dense and sparse). Dense, offline: `dense_cloud` (readme, "Dense
  point cloud from a trajectory").
- [x] Trajectory saving for offline dense reconstruction (2026-12-07:
  `bench_slam --tum`, `mslam -t`; see "Trajectory export" below)
- [ ] Per-sensor confidence and pose covariance (REQ-007.1 / 007.2): plan in
  "Per-sensor confidence and pose covariance" below, not started.

Run mslam against an existing, trusted map without adding to it: the map is
loaded at start and frozen, every scan is only registered against it, and the
pose is reported in the map's frame. A design review against the code
(software architect, Opus, max effort) found two blockers and fourteen
important issues in the first draft; its findings are folded in below. Tags:
**[code]** read in the source, **[computed]** worked out numerically,
**[judgment]** opinion, **[to measure]** not measured yet.

**Status (2026-12-08).** Plan, reviewed. Nothing implemented or measured.
The owner has not decided the design yet; "recommended" marks the proposal.

**Update (2026-12-13).** The owner started the work (Steps 0a, 1, 2, 3 and
4a first, on the `localization` branch, then a stop before 4b) and added a
requirement: **the mode is mutable at runtime.** A `SetMode` gRPC call,
exposed in the Python client, switches mapping ⇄ localization while running,
and a config that starts in localization may switch to mapping. The owner's
choices:
- **mapping → localization** freezes the map built so far, i.e. what the
  session published: the loop-corrected keyframe map with `pose_graph`, every
  published increment with `odometry` (not the pruned registration map).
  Tracking goes on from the current map-frame pose, without an init window.
  Refused when the map is empty.
- **localization → mapping** extends the frozen map: it is unfrozen and
  mapping goes on into it from the current pose, in the same map frame, with
  `slam.strategy` from the config. With `pose_graph` the keyframes start at the
  switch and the loaded map is a fixed background (no loop closure against
  it).

So localization is a **mode** beside the strategy, not a third strategy value:
`slam.strategy` (`odometry` | `pose_graph`) stays the mapping strategy and a
new `slam.mode` (`mapping` | `localization`, default `mapping`) is the start
mode. The sections below are amended accordingly; see "Switching modes at
runtime".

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
- **A mode beside the strategy** (amended 2026-12-13): `slam.mode` (`mapping`
  | `localization`) is the start mode and can change at runtime; `slam.strategy`
  (`odometry` | `pose_graph`) is the mapping strategy used whenever the mode is
  mapping. "Pose graph + localization" now means: localizing, and mapping with
  the pose graph after a switch back. (The first draft made localization a
  third strategy value so that this combination could not be represented; the
  runtime switch needs it.)
- **Synchronous, on the SLAM thread.**
  - No result depends on timing.
  - Results are bit-identical at any thread count: the sweep runs in a fixed
    order, ties are broken by index, and the existing slot rules apply.
  - The live loop equals the synchronous replay.

### Switching to localization

- v1, at start: `slam.mode: "localization"` with a top-level `localization`
  block (unknown keys rejected, like `pose_graph`; parsed in every mode).
  - `mslam --map <file.ply>` implies the mode and overrides
    `localization.map`; `mslam --mode <mapping|localization>`.
  - `bench_slam --mode localization --map <file.ply>
    [--initial-pose x,y,z,heading]`.
- v1, at runtime (added 2026-12-13): a `SetMode` RPC, both directions; see
  "Switching modes at runtime" below. It replaces the earlier "later: a
  `FreezeMap` RPC". With the pose graph the registration map is in the odom
  frame while the trusted map is the keyframe map, which is why the switch
  freezes the published map and not the registration map.
- Later: `LoadMap(path)` at runtime.

### Switching modes at runtime (added 2026-12-13)

Implemented in Steps 4d to 6; Steps 1 to 3 lay the ground.
- `SetMode(mode)` is applied between scans like the other controls, does not
  stop processing, and the latest request wins. Switching to the current mode
  is a no-op that returns OK.
- **mapping → localization:**
  - Build a `FrozenMap` from the session's published clouds: with the pose
    graph the latest result's `map_clouds` plus any loaded background; with
    odometry every increment published since start, which the pipeline then
    keeps as shared pointers (no copy, no change to the results).
  - With the pose graph, move the estimator into the map frame with
    `Slam::changeFrame(T_map_odom)` (pose and velocity; biases and the
    preintegrator are body-frame and stay). The back end goes idle.
  - State `Tracking` directly: the pose is known, so no init window and no
    stillness requirement.
  - Nothing is re-published and the map epoch stays.
  - The build is synchronous on the SLAM thread: scans dropped during it are
    a documented MSLAM-REQ-005 exemption, like the init alignment.
- **localization → mapping:**
  - The frozen `VoxelHashMap` is unfrozen and becomes the registration map;
    the current map frame is the new odom frame (`T_map_odom` = identity).
  - With the pose graph a fresh keyframe sequence starts at the switch; the
    loaded map is a fixed background, not part of the graph, so no loop
    closes against it. Open point for the 4d design review: how keyframe ids
    and the keyframe-stream epoch continue across segments.
  - Pruning resumes on the registration map; the published map keeps
    everything for the next switch to localization.
- **Refusals:** FAILED_PRECONDITION when `imu` or `lidar` is off, or the map to
  freeze is empty; UNAVAILABLE with no control attached.
- **Status and output:** `GetStatus` and the pose message carry the mode; the
  TUM rows are always map-frame poses and the header lists the mode segments.
- **Replays:** `bench_slam --switch <scan>=<mode>[,...]` drives switches
  deterministically, so a switch is testable bit for bit.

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
  - Allowed in every mode (amended 2026-12-13): a localization start may
    switch to mapping and extend the map. Refused when it names the input map.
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
  mode (`ISlamOutput::updateMode`, every mode).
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
- [ ] **Step 1, configuration, mode and switch points** (amended 2026-12-13).
  - `enum class SlamMode { Mapping, Localization }` with `toString`, and
    `slam.mode` (optional, default `mapping`). `SlamStrategy` keeps its two
    values.
  - `LocalizationParameters` in `IConfig.hh`:
    - `map`, `initial_pose` (4 numbers), `initial_position_sigma`,
      `initial_heading_sigma`;
    - `init_scans`, `init_attempts`, the init gates (`init_min_matches`,
      `init_min_matched_fraction`, `init_max_rms`) and the stillness
      thresholds (`still_max_gyro`, `still_max_accel_deviation`,
      `still_min_samples`);
    - `lost_*`, `recover_*` and `lost_timeout_s`.

    The defaults are placeholders until Step 0b; the aligner's keys come in
    Step 4b.
  - `parseLocalization`, with `rejectUnknownKeys`, parsed in every mode; a
    relative `map` resolves against the config file's directory.
  - `validateLocalization(config)`, run after the command-line overrides as
    `validateDeskewTranslation` is (`JsonConfig.cc:142`, `bench_slam.cc:487`):
    the value checks always; with a localization start also a map, and `imu`
    and `lidar` on. A mapping start needs no map.
  - Every switch point of fact 12. The proto gets `enum SlamMode` and a `mode`
    field in `SlamStatus` now (additive; `SetMode` itself is Step 5).
    `ISlamOutput::updateMode(SlamMode)` (no-op default) is called by the
    pipeline at construction in every mode; `updateGraphStatus` stays pose
    graph only.
  - Until Step 4d the pipeline refuses a localization start with a clear
    error, so no binary silently runs mapping instead.
  - `mslam` moves to `getopt_long` (`--mode`, `--map`, `--initial-pose`,
    `--save-map`; `-c`, `-t`, `-h` kept).
  - `bench_slam --mode localization --map --initial-pose`.
  - Tests in `test_json_config`, `test_trajectory_export`, `test_slam_server`
    and `test_slam_pipeline`.
- [ ] **Step 2, the frozen map** (reversible since 2026-12-13).
  - A `FrozenMap`, built in the core from a list of clouds (the PLY's points
    at start, or the session's published clouds at a switch):
    - the fine `VoxelHashMap` (the config's resolution, points per voxel and
      search radius), filled in list and then point order;
    - at start, the published chunks: what `addScan` kept, at most 65536
      points each, as `shared_ptr<const PointCloud>`; the raw cloud is then
      freed. A build at a switch publishes nothing (already published);
    - statistics: points read and kept, voxels, bounding box, and the memory
      of the pool, the hash table, the chunks and later the normal caches;
    - an empty map is refused;
    - `releaseForMapping()` unfreezes the `VoxelHashMap` and hands it to the
      pipeline for a switch to mapping.
  - `VoxelHashMap::freeze()` / `unfreeze()`: while frozen, `addScan`, `prune`,
    `clear` and `setNumAdjacentVoxelSearch` throw, so "never written" is
    enforced. Freezing and unfreezing do not change the content version. The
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
- [ ] **Step 3, `Slam::resetTo(T)` and `Slam::changeFrame(T)`.** Not
  `setPose`, which is a free function in `Transform.hh:28-30`. `resetTo` does
  what Behaviour describes.
  - `changeFrame(T_new_old)` (added 2026-12-13, for the runtime switch with
    the pose graph): re-expresses the state and `previous_state_` (pose and
    velocity) in another frame; biases, preintegrator and IMU clock stay
    (body-frame quantities). Valid for z-up frames; a tilt in the transform
    tilts gravity by as much.
  - A helper composes a rotation from heading and specific force (fact 3). It
    refuses a pose whose x axis is within about 5 deg of vertical.
  - Tests in `test_slam`:
    - `R^T e_z = g` and `heading(R) = h` at several tilts and headings, 90 deg
      included;
    - the next IMU sample does not overwrite roll and pitch;
    - the first IMU factor after `resetTo` starts at the reset state;
    - after `changeFrame` with a yaw and translation, the same IMU samples
      predict the transformed trajectory.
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
  - The runtime switch (2026-12-13, "Switching modes at runtime"):
    `SlamPipeline::requestMode()` applied between scans; in odometry the
    pipeline keeps its published increments as shared pointers; the
    map-to-localization build and `changeFrame`; the localization-to-mapping
    hand-over; `bench_slam --switch <scan>=<mode>[,...]`; the TUM header's
    mode segments. Design review first on keyframe ids and the keyframe-stream
    epoch across pose-graph segments.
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
  - The runtime switch on `living_room_garden`, with odometry and with the
    pose graph: mapping → localization → mapping with `--switch`; no pose jump
    at either switch, `contentVersion()` constant while localizing, the map
    after the switch back contains the frozen one, 1 and 4 threads and the
    live loop equal to the synchronous replay bit for bit.
- [ ] **Step 5, control and status (C++).**
  - `ISlamControl::requestSetPose`: latest wins, applied between scans, no
    stop.
  - `ISlamControl::requestSetMode` (2026-12-13): the same rules, with the
    refusals of "Switching modes at runtime".
  - The proto changes:
    - `SetPose`;
    - `rpc SetMode(SetModeRequest) returns (SetModeReply)` (the `SlamMode`
      enum and `SlamStatus.mode` already came with Step 1, instead of a
      `SLAM_STRATEGY_LOCALIZATION` value);
    - the pose's state and mode fields;
    - in `SlamStatus`: the state, the reason of the last rejection, the request
      id it answers, the last fit, the init confidence, map points, and Lost
      scans.
  - `ISlamOutput::updateLocalizationStatus()`, a no-op by default.
  - The error codes above.
  - `test_slam_server` cases over the wire.
- [ ] **Step 6, clients (Python).**
  - Regenerate only `slam_pb2*`.
  - `client/tools/set_pose.py`.
  - `client/tools/set_mode.py`, and a mode control (mapping / localization)
    next to the viewer's Start, Stop and Reset buttons (`client/viewer.py`),
    showing a refusal's reason (2026-12-13).
  - The state and the mode next to the viewer's LEDs.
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
- The runtime switch: mapping → localization → mapping in a replay shows no
  pose jump at either switch, the frozen map is not written while localizing,
  and the extended map contains it; the same over gRPC from the client.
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
- Extending a loaded map is only the runtime switch to mapping (2026-12-13):
  the loaded map is a fixed background, so no loop closes against it and it
  is never corrected. Full multi-session mapping (merging graphs) is out of
  scope.

### Found during the review (not fixed)

- Start, Stop and Reset return OK silently when no control is attached
  (`SlamServer.cc:660-684`), and the server starts before `setControl`.
- `ResetImuPreintegration()` resets the preintegrator with
  `previous_state_`'s biases, which `ResetPose()` never clears
  (`Slam.cc:92-105`). After a Reset, the first window integrates with stale
  biases.
- `initScan` rebuilds the map's full point copy on every seed scan, only to
  log its size (`SlamPipeline.cc:220`).
- **Mode B (`imu_fusion: dead_reckoning`) diverges** on `full-house` and
  `full-house-fast`: they end 0.9 to 1.3 km from the start with the
  translation deskew off. With it on, the speed clamp fires about 250 times
  and the run still diverges. On `living_room_garden` mode B is fine. Also
  noted in AGENTS.md (IMU fusion mode).
  - Not investigated. A likely suspect [judgment]: its finite-difference
    velocity after a poor registration.
  - Mode B is not gated anywhere.
- **Seams of up to 137 mm** on `neighboorhood` with the test's 0.08 gate
  (scan 3574, about 171 s; scan 459). See Part A. The cause is not
  investigated.
  - With the default since 2026-12-08 (translation deskew, 0.05 gate) the
    largest of the 410 seams is 29.5 mm (median 0.10 mm). Where it is now was
    not looked at.
- Offline, `dense_cloud` translates the first scan after the seeds (and after
  a reset or a LiDAR-only scan) by the chord. The online run deskewed that
  scan by rotation only, so its pose is half a scan off for that one scan.
  A TUM row carries no per-scan mode, so this is accepted.
- The offline gyro bias is zero. The online estimate's run means are 3.7,
  4.7 and 5.8 mrad/s on `living_room_garden`, `full-house-fast` and
  `neighboorhood`. That is 0.2–0.3 mrad over a scan.
- `kMaxDeskewSpeed` (20 m/s) is an arbitrary bound. It never fired in mode A
  on any recording.
- The `neighboorhood` odometry pose (no loop closure) moves 1.6 m between
  off and on over the 214 m walk. There is no ground truth, so neither run
  is known to be better.

## Per-sensor confidence and pose covariance (plan, 2026-12-11)

**Status: not started.** It covers MSLAM-REQ-007.1 (compute a confidence) and
007.2 (expose it). Tags as in "Deskew": **[code]** read in the source,
**[computed]** derived, **[judgment]** opinion. Nothing here is measured yet.

### Where mslam is today [code]

- Nothing publishes a covariance or a confidence.
  - `Pose3D` is 6 numbers.
  - `GetStatus` reports the sensor link (streaming / idle / disconnected) and
    the age of the last scan and IMU sample: availability, not quality.
  - `GetCorrespondences` has a server handler, but nothing calls
    `SlamServer::updateCorrespondences`, so it never sends.
- Computed, but seen only offline (`bench_slam`, `--trajectory`):
  - `Slam::lastFit()`: final point-to-plane RMS and matched fraction;
  - `Slam::lastFirstRound()`: the first-round correction, i.e. the LiDAR
    innovation against the IMU prediction;
  - `Slam::registrationStats()`.
- `ImuPreintegrator::covariance()` (15×15) only whitens the factor. Then
  `kImuWeight` 0.003 multiplies the whitened residual (`ImuRegistration.cc`),
  so the IMU information is scaled by 0.003².

### Model

One scan's IMU-path problem (`ImuRegistration::Align`) has tangent dimension
n = 24: `[pose_j | v_j bg_j ba_j | v_i bg_i ba_i]`. Its cost has three
residual groups:

- **L, point-to-plane.** m_L ≈ 1000 residuals, unit weight. They touch only the
  6 pose columns. Row k of J is `−[n_kᵀ, (q_k × n_k)ᵀ]`.
- **I, preintegration.** 15 residuals, whitened by `chol(Σ_I⁻¹)` and multiplied
  by 0.003.
- **P, prior on `v_i, bg_i, ba_i`.** 9 residuals, also multiplied by 0.003.

Per group, at the final state (residuals already whitened and weighted as in
the cost):

```
H_s     = J_sᵀ J_s                     H = H_L + H_I + H_P   (24×24)
share_s = tr(H⁻¹ H_s)                  Σ_s share_s = 24      (state DOF each group determines)
χ²_s    = ‖r_s‖²,  ν_s = m_s − share_s Σ_s ν_s = m_L        (redundancy)
σ̂₀²     = χ²_tot / ν_tot                                     (variance factor of the scan)
ĉ_s     = (χ²_s / ν_s) / σ̂₀²                                 (consistency against the other groups)
P_pose  = σ̂₀² · [H⁻¹]_pose                                   6×6, [rho, omega], left increment
```

- `P_pose` is the pose block of `H⁻¹`: the marginal covariance. The inverse of
  the pose block of `H` would be the conditional one, which is too optimistic.
- **LiDAR localizability:** the eigenvalues and eigenvectors of the translation
  and the rotation 3×3 blocks of `H_L`, kept apart because metres and radians
  do not mix. Small eigenvalues mean unobservable directions, for example:
  - floor only: x, y and yaw;
  - a corridor along x: x.

Facts the design rests on [computed]:

- **The IMU groups have almost no redundancy per scan.**
  - `0 ⪯ H^-½ H_L H^-½ ⪯ I`, so `share_L ≤ rank(H_L) ≤ 6`.
  - Hence `ν_I + ν_P = 24 − share_I − share_P = share_L ≤ 6`.
  - So the consistency of the IMU groups is noise on a single scan: χ²/ν with
    ν = 6 has a relative standard deviation of √(2/6) ≈ 0.58. Only an
    accumulation over many scans says anything.
  - The LiDAR group's consistency is well determined (ν_L ≥ m_L − 6).
- **Only the ratio of the weights moves the estimate; the absolute scale sets
  the covariance.**
  - With unit-weight LiDAR residuals (an implied σ_L of 1 m), σ̂₀² ≈ RMS² of
    the final fit, so `P_pose ≈ RMS² · [H⁻¹]_pose`.
  - With the 13.2 mm final RMS of `living_room_garden`, `kImuWeight` 0.003
    corresponds to IMU sigmas about 4.4 times their white-noise model,
    relative to that LiDAR sigma (0.0132 / 0.003).
- **`P_pose` is a conditional covariance.** It is conditional on the previous
  pose, which is fixed in this problem, and on the map, which is treated as
  exact. It is the uncertainty of the scan-to-map step, not a global one. A
  global covariance needs a marginalisation prior carried from scan to scan
  (Step 5).
- **`P_pose` is optimistic.** Point residuals are correlated (shared map
  normals, a map built from the same sensor), so `H_L` is too large. The
  inflation this needs is to be measured (Step 3), not assumed.
- **The other two paths** (LiDAR-only and `dead_reckoning`) have only the L
  group, with n = 6: the same formulas with `H = H_L`.
- **Cost per scan:**
  - 21 multiply-adds per constraint to accumulate `H_L`, about 21k for 1000
    points;
  - one 24×24 factorisation;
  - two 3×3 eigen solves.

  That is microseconds, against about 1.6 ms per scan.

### Step 0: compute, report only (no pose may change)

- [ ] A `RegistrationConfidence` struct:
  - a valid flag;
  - per group: residual count, χ², share, ν, ĉ;
  - σ̂₀² and `P_pose`;
  - the LiDAR translation and rotation information eigenvalues and
    eigenvectors, and the sensor-only σ per direction.
- [ ] L group: `IcpWorkspace::informationAfter(delta)`, next to `fitAfter()`.
  It uses the same last-round constraints, moved by the same delta, so it
  describes exactly the fit `lastFit()` reports.
- [ ] I and P groups: in `ImuRegistration::Align`, after the loop, build an
  `ImuPreintegrationFactor(preintegrator, kImuWeight)` and call its
  `residual()` and `jacobian()` at the final state.
  - The jacobian is written transposed (tangent-major).
  - The factor held in `Solver` is private; building a new one costs one copy
    of `PreintegratedImu`.
- [ ] `Slam::lastConfidence()`, filled on all three paths. It is invalid when
  the last round found no constraints, as `lastFit()` is.
- [ ] **Read-only:** nothing in the solve changes. The `bench_slam` poses must
  equal the current references to the last digit (`living_room_garden` with
  `mslam.jsonc` and with `mslam_pose_graph.jsonc`, odom and map), and the
  integration suites keep their bit-identity checks.

### Step 1: expose

- [ ] `bench_slam`:
  - a `confidence:` line: median and p90 of the `P_pose` σ along the worst
    translation and rotation axes (mm / mrad), the LiDAR share, ĉ_L, the
    smallest LiDAR translation eigenvalue, and how many scans have a LiDAR
    share below 5;
  - new `--trajectory` columns, appended at the end (`sigma_t_max_mm`,
    `sigma_r_max_mrad`, `lidar_share`, `imu_share`, `lidar_consistency`,
    `variance_factor`, `loc_t_min`). `dense_cloud`, `plot_imu_fusion.py` and
    `msim compare` all read the columns by name [code].
- [ ] `ISlamOutput::updateConfidence(const ScanConfidence &)`, with a default
  no-op like `updateGraphStatus`. It is called from `SlamPipeline` on the SLAM
  thread after `Update`.
- [ ] gRPC message `ScanConfidence`:
  - the stamp;
  - per sensor: share, consistency, localizability;
  - the 6×6 pose covariance, row-major, in `[rho, omega]` order of a left
    increment, with the frame named in the proto comment.

  It goes either in `SlamStatus` (the latest one, polled at 1 Hz, which shows
  one scan in 20) or in a new `StreamConfidence` stream (every scan); the owner
  decides. Regenerate only `slam_pb2*` in `client/`.
- [ ] Pose-graph mode: the covariance is computed in the odom frame. Publish it
  in the map frame, transformed by the adjoint of `T_map_odom`.
- [ ] Optional: the Python viewer shows per-sensor bars and a covariance
  ellipsoid at the pose.
- [ ] Tests, on synthetic scenes (`test/SyntheticScene.hh`):
  - floor only: zero information in x, y and yaw. Corridor along x: zero in x
    only. Room: full rank.
  - `H_L` equals `JᵀJ` from central differences of the residuals, to 1e-6.
  - The shares sum to the tangent dimension, and the ν sum to the total
    redundancy.
  - Monte Carlo with independent Gaussian range noise on a synthetic plane
    scene: ĉ_L ≈ 1, and the sample covariance of the registered pose ≈
    `P_pose`. The noise is independent here, so no correlation inflation is
    expected.
  - IMU path: `H_I` equals the numerical `JᵀJ` of `NumericalCostCentral`,
    which is already the factor's test reference.

### Step 2: user-assigned confidence (opt-in; changes poses only when set)

- [ ] A config block (names open):

  ```jsonc
  "confidence": {
      "lidar": { "sigma": 0.0132 },     // m: scale of the reported covariance; prior mean of Step 4
      "imu":   { "sigma_scale": 4.4 }   // multiplies the preintegration sigmas (information / k²)
  }
  ```

  For the solve only the ratio σ_L / k matters, and it replaces `kImuWeight`
  (`kImuWeight = σ_L / k`).
- [ ] **Bit identity.** With the block absent, the solve uses the literal 0.003
  and unit LiDAR weight, with no arithmetic on them: `1 / (1 / 0.003)` need not
  equal 0.003. The poses then equal the references to the last digit.
- [ ] **Keep the LiDAR at unit weight in the solve.** LM damping need not be
  invariant to a global scale of the cost, so only the IMU weight changes, and
  σ_L only scales the reported covariance.
- [ ] `JsonConfig` rejects non-finite or non-positive values; add tests in
  `test_json_config`.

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
- [ ] A corridor scene (a long box in YAML). Along the corridor, check that:
  - the smallest LiDAR translation eigenvalue drops along its axis;
  - the LiDAR share falls toward 5 and the IMU share rises;
  - `P_pose` grows along the axis.
- [ ] Decide how to inflate: a fixed factor in the config, or a model of the
  correlation length (independent points per voxel) [judgment].
- **Acceptance** [judgment]:
  - mean NEES / 6 within [0.5, 2] after the chosen inflation on the noisy
    simulator runs;
  - the corridor is flagged by the localizability;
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

### Step 5: later, out of this plan's scope

- Directional LiDAR weights (one per eigen-direction of `H_L`) for degenerate
  scenes.
- A window of N ≥ 3 states with a marginalisation prior. The covariance then
  carries from scan to scan: a global uncertainty, and an innovation
  covariance `S` for a χ² test of the first-round correction.
- Marginal covariances from the pose graph (blocks of the sparse `H⁻¹` of
  `PoseGraphOptimizer`) for the map-frame pose.
- New sensors (wheel odometry, GNSS) as new groups with the same per-group
  report.

### Risks

- Until Step 3, the covariance is optimistic and must not be presented as
  calibrated: the point residuals are correlated and the map is treated as
  exact.
- The covariance is in the `[rho, omega]` tangent of a left increment, while
  `Pose3D` carries Euler angles. A σ in roll / pitch / yaw needs the Jacobian
  of the Euler map, which is singular at ±90° pitch.
- Some scans have only the L group: the first scan after the seeds or after a
  reset, and every LiDAR-only scan.
- A wrong data association gives a confident but wrong `H_L`. Only ĉ_L, or an
  innovation test (Step 5), can show it.

### Open questions for the owner

- Should the confidence be a status field or a stream?
- Config key names. Is σ_L a configured value, or always estimated (σ̂₀)?
- Should the covariance also be published for the Euler parametrisation?
