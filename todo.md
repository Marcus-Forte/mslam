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
    a `LocalizationMap` value (named `FrozenMap` until 2026-12-13) (fine map, coarse map, published chunks, statistics).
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
  - Build a `LocalizationMap` from the session's published clouds: with the pose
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
    `LocalizationMap` over the hint's window, then gate.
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

- [x] **Step 0a, feasibility probe** (2026-12-13).
  - Done: `register_scans --first-scans N [--min-distance m]` for `.pbscan`
    inputs (`readPbscanFirstScans`, next to `readPbscanPointCloud`, which is
    unchanged): the first N scans only, the file is not read further, the
    (0,0,0) misses dropped, and the points closer than `m` dropped (`|p|^2 >=
    m^2` in float, as `selectRawPoints`; default 0). `--min-distance` without
    `--first-scans` is an error, and so is `--first-scans` with no `.pbscan`
    input: a raw `.pbscan` keeps its misses and near points on purpose. The
    probe is `test/localization_basin.py` (`sweep`, `summarize`, `overlap`;
    stdlib only, kept for Step 0b). Reference runs of `bench_slam` (odometry and
    pose graph) and `register_scans` equal the pre-change binaries (poses and
    statistics lines, timings aside).
  - Setup of the numbers below (dev container, aarch64, GCC 16, 1 thread per
    run, 2026-12-13): map = `bench_slam mslam_pose_graph.jsonc
    living_room_garden --save-map` (90311 points, 0.1 m voxels, keyframe 0 =
    the 10 seed scans at the identity); cloud 1 = the first 10 scans of
    `living_room_garden`, `--min-distance 1.0` (the config's
    `min_distance_to_center`; no intensity filter, nothing deskewed, 26570
    points after the 0.05 m thinning); the hint is the pose of that cloud
    (horizontal offset in 4 directions, 8 at resolution 0.1 m; heading about z;
    roll and pitch 0); the truth is the identity; success = within 2 cm and
    0.5 deg. The registration is `config/registration.jsonc` with the swept
    `max_correspondence_distance` and `map.resolution` (`max_points_per_voxel`
    stays 8, `voxel_size` 0.05, 30 x 5 iterations). All 1743 runs of the grid
    ran (602 s with 9 in parallel), none cut; the 2 m / 180 deg corners are in.
    CSVs: `build/localization_probe/sweep.csv` (the grid),
    `sweep_heading_fine.csv` (20 and 25 deg), `timing_{1,2,3}.csv`,
    `overlap.csv`, `overlap_lattice.csv`, and `summary.md` (the 9 full tables;
    `build/` is a docker volume, so they are not in the repository).
  - Success rate, successes / runs, per gate x resolution. Position-error
    columns pool the headings 0, 5 and 15 deg (3 runs at 0 m, 3 x 8 or 3 x 4
    at the others). The radius is `ceil(gate / resolution)` voxels, at most 8:
    gate 1.0 / resolution 0.1 is clamped, an effective gate of about 0.8 m.

    | gate | res | radius | 0 m | 0.1 m | 0.25 m | 0.5 m | 1 m | 2 m | 30 deg, pos <= 0.5 | 30 deg, pos 1-2 | 60, 90, 180 deg |
    | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
    | 0.3 | 0.1 | 3 | 3/3 | 24/24 | 24/24 | 24/24 | 23/24 | 8/24 | 0/25 | 0/16 | 0/123 |
    | 0.3 | 0.25 | 2 | 3/3 | 12/12 | 12/12 | 12/12 | 12/12 | 5/12 | 0/13 | 0/8 | 0/63 |
    | 0.3 | 0.5 | 1 | 3/3 | 12/12 | 12/12 | 12/12 | 9/12 | 3/12 | 0/13 | 0/8 | 0/63 |
    | 0.5 | 0.1 | 5 | 3/3 | 24/24 | 24/24 | 24/24 | 24/24 | 11/24 | 0/25 | 4/16 | 0/123 |
    | 0.5 | 0.25 | 2 | 3/3 | 12/12 | 12/12 | 12/12 | 12/12 | 6/12 | 0/13 | 2/8 | 0/63 |
    | 0.5 | 0.5 | 1 | 3/3 | 12/12 | 12/12 | 12/12 | 12/12 | 5/12 | 0/13 | 2/8 | 0/63 |
    | 1.0 | 0.1 | 8 (clamped) | 3/3 | 24/24 | 24/24 | 24/24 | 24/24 | 17/24 | 0/25 | 4/16 | 0/123 |
    | 1.0 | 0.25 | 4 | 3/3 | 12/12 | 12/12 | 12/12 | 12/12 | 9/12 | 1/13 | 3/8 | 0/63 |
    | 1.0 | 0.5 | 2 | 3/3 | 12/12 | 12/12 | 12/12 | 11/12 | 9/12 | 0/13 | 1/8 | 0/63 |

  - Reading the table:
    - Up to 0.5 m and 15 deg every run succeeds in every configuration.
      Inside 1 m and 15 deg 5 of 603 runs fail: one at gate 0.3 / 0.1 (1 m,
      15 deg: ends 10 cm / 10 deg off), three at gate 0.3 / 0.5 (1 m: 5.5 cm /
      0.2 deg, 37.5 cm / 0.2 deg, 3.5 cm / 5.1 deg) and one at gate 1.0 / 0.5
      (3.7 cm / 13 deg).
    - The heading limit is between 15 and 30 deg and depends on the settings
      (`sweep_heading_fine.csv`: 20 and 25 deg at 0 m and at 0.5 m in 4
      directions, 5 runs each). Successes of 5 at 20 deg, gate 0.3: 4 / 5 / 2
      for resolution 0.1 / 0.25 / 0.5, gate 0.5: 5 / 5 / 5, gate 1.0: 5 / 5 /
      4. At 25 deg, gate 0.3: 0 / 0 / 0, gate 0.5: 3 / 4 / 3, gate 1.0: 1 / 5 /
      0. At 30 deg and more almost nothing works (the few successes are at
      0.5 to 2 m; none at gate 0.3); 60, 90 and 180 deg never did (0 of 747).
      So a heading hint has to be within about 15 deg, and a sweep of the
      heading in steps of 30 deg or less would be needed when it is unknown
      (the sweep itself was not run).
    - At 2 m the result depends on the direction (gate 0.3 / 0.1, heading 0:
      directions 180, 225 and 270 deg succeed, the other five do not; gate
      1.0 / 0.1: six of eight). That is the room's geometry, not a basin: do
      not read 2 m as supported. A larger gate widens it (8/24 at gate 0.3,
      17/24 at gate 1.0, resolution 0.1); the resolution matters less than the
      gate.
    - Resolution sets the RMS floor of a success: 5.5 mm (10.4 mm at most) at
      0.1 m, 12.9 mm (14.4) at 0.25 m, 45 to 47 mm at 0.5 m (probably the
      8-points-per-voxel map being a thin sample of the walls at 0.5 m; not
      checked). An RMS threshold does not transfer across resolutions, and
      fact 6 says it does not transfer across fits either.
  - Timing, `register_scans` as one process (reads the map and the scans,
    single thread, hint 0.5 m / 5 deg, always a success, 10 to 12 rounds;
    minimum of 3 runs, seconds): gate 0.3: 0.38 / 0.15 / 0.09 for resolution
    0.1 / 0.25 / 0.5; gate 0.5: 0.78 / 0.14 / 0.07; gate 1.0: 2.17 / 0.34 /
    0.11. A failing run uses all 30 rounds, so it costs about 3 times that.
    In the grid (9 processes in parallel, so inflated) the median per run was
    0.23 s (resolution 0.5) to 14.8 s (gate 1.0 / 0.1). Gate 1.0 / 0.1 is the
    expensive case, and its radius is clamped anyway. This is the cost to keep
    in mind for a heading sweep: 12 hints at 30 deg steps cost at least 12
    times this.
  - False-accept candidates (converged-wrong runs: outside 2 cm / 0.5 deg, 83
    to 181 per configuration in the grid):
    - No wrong run is at once as well matched and as small in RMS as the worst
      success of its configuration. The smallest wrong RMS against the largest
      successful RMS (mm): gate 0.3: 41 vs 10 (res 0.1), 74 vs 14 (0.25), 46
      vs 45.5 (0.5); gate 0.5: 20 vs 9.5, 132 vs 13, 87 vs 47; gate 1.0: 90 vs
      5.5, 26 vs 14, 243 vs 47.
    - The close calls are near misses, not far-off poses (within 10 cm and
      2 deg): gate 0.3 / 0.1, 2 m @ 180 deg, 5 deg hint: 9.8 cm / 0.18 deg,
      matched 100 %, RMS 41 mm; gate 0.3 / 0.5: 5.5 cm / 0.18 deg (RMS 52 mm,
      99.4 % matched) and 2.0 cm / 0.18 deg; gate 0.5 / 0.1: 1.4 cm /
      0.60 deg (matched 100 %, RMS 20 mm) and 2.9 cm / 1.9 deg; gate 1.0 /
      0.25: 0.25 m @ 270 deg, 30 deg hint: 1.5 cm / 0.74 deg, matched 100 %,
      RMS 26 mm (twice the 13.6 mm of its worst success). At resolution 0.5 m
      the RMS of the 2.0 cm miss (46 mm) equals that of a success (45.5 mm) and
      that of the 5.5 cm miss is 52 mm: that resolution hardly tells them
      apart.
    - The matched fraction alone does not separate them at the large gates:
      wrong runs with at least 99 % matched, gate 1.0 / 0.1: 2 of 167; gate
      1.0 / 0.25: 10 of 83; at least 90 %: 47 and 43. The median matched
      fraction of a wrong run is 89 to 90 % at gate 1.0, 76 to 77 % at gate 0.5
      and 56 to 60 % at gate 0.3, so the large gate needs the RMS (and the
      pose change) as well.
    - At gate 1.0 / 0.25 the wrong runs that look good in the matched fraction
      are 30 deg hints that end 4 to 6 cm and 2.7 to 5.5 deg off, matched
      100 %, RMS 79 to 149 mm: visible in the RMS only.
  - Overlap between recordings (first 10 scans of one recording against the
    pose-graph map of another, gate 1.0 m, resolution 0.25 m, `overlap.csv`,
    `overlap_lattice.csv`; maps of `full-house` 117264 points,
    `living-room-v2` 75969 and `living_room_garden` 90311):
    - `full-house`, `full-house-fast` and `living-room-v2` overlap pairwise,
      from the identity: matched 100 %, RMS 15.6 to 16.7 mm (self-fits 11.8 to
      12.4 mm), poses 1.4 to 3.4 cm and up to 4 deg from the identity. Found
      pose of the first 10 scans of `full-house-fast` in the `full-house` map
      `0.011 0.013 0.003 0.000 -0.002 0.046`; `living-room-v2` in `full-house`
      `-0.012 -0.008 0.001 -0.001 -0.001 0.069` (and `full-house` in
      `living-room-v2` `0.015 0.009 0.001 0.001 0.001 -0.069`, roughly the
      inverse); `full-house-fast` in `living-room-v2` `0.027 0.020 0.003
      0.001 -0.002 -0.023`. They start at the same place, within a few
      centimetres and degrees, so a cross-session pair exists (Step 0b).
      Hint headings 0 and 315 deg (-45) reached the fit, 45 deg and the
      others did not.
    - `living_room_garden` is not found in the house maps, and the house
      recordings are not found in its map: from the identity at 8 headings no
      RMS below 59.9 mm, and on a lattice of 7 x 7 positions 1 m apart (3 m
      each way) x 8 headings (392 runs per pair, 1960 in all, 5 pairs) none
      below 25 mm. The lowest RMS is 60 to 72 mm, in each case with matched
      99.9 to 100 % at a similar pose near `0.13..0.18 0.17..0.22 0`, yaw
      +-2.9 to 3.0 rad. That is a place-alike attractor, not a match, and the
      false accept to remember: matched 100 % at the 1.0 m gate with an RMS
      about 4 times that of a true overlap. Only the RMS (or a gate much
      tighter than 1 m) rejects it.
    - Inconclusive: this only covers starts within 3 m of the identity of the
      other's frame, with 10 still scans; `living_room_garden` may overlap the
      house elsewhere. No ground truth says the three house recordings are one
      place; the near-inverse poses above and the 16 mm RMS are the evidence.
  - Caveats: the numbers are optimistic. The first 10 scans are the map's own
    keyframe 0 (the same points, so a perfect overlap), the map is the
    session's own, the registration is `ScanSequenceRegistration`'s (centroid
    thinning, the map's 8-point voxels, no robust loss, 30 x 5 iterations),
    not the future aligner's, and the scan is not deskewed (the still start
    needs none). Nothing measured here covers a changed scene, a second
    session or a sensor that does not start still. The success bound of 2 cm
    / 0.5 deg is tighter than a coarse stage needs: several wrong runs are
    near misses that a refinement would fix.
- [x] **Step 1, configuration, mode and switch points** (amended 2026-12-13;
  done 2026-12-13, result below).
  - `enum class SlamMode { Mapping, Localization }` with `toString`, and
    `slam.mode` (optional, default `mapping`). `SlamStrategy` keeps its two
    values.
  - `LocalizationParameters` in `IConfig.hh`:
    - `map`, `initial_pose` (4 numbers), `initial_position_sigma`,
      `initial_heading_sigma`;
    - `init_scans`, `init_attempts`, the init gates (`init_min_matches`,
      `init_min_matched_fraction`, `init_max_rms`) and the stillness
      thresholds (`still_max_gyro`, `still_max_accel_deviation`,
      `still_motion_samples`: contiguous samples above a
      threshold that count as motion);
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
  - Result (2026-12-13, dev container, aarch64, GCC 16):
    - Done as written. `SlamMode` and `LocalizationParameters` (with an
      `InitialPose` struct) are in `IConfig.hh`, with one `parseSlamStrategy`
      and one `parseSlamMode` shared by `JsonConfig.cc` and `bench_slam`.
      `parseLocalization` rejects unknown keys and is parsed in every mode;
      a relative `map` resolves against the config file's directory.
      `validateLocalization` runs at the end of `load()` and, through
      `applyLocalizationOverrides` (shared by `mslam` and `bench_slam`: `--mode`,
      `--map`, `--initial-pose`), after the command-line overrides. Errors name
      the key (`localization.<key>`).
    - Beyond the brief's list, `validateLocalization` also requires the
      stillness thresholds (`still_max_gyro`, `still_max_accel_deviation`) > 0
      and `still_motion_samples` >= 1: a zero threshold would make the sensor
      never still. The key is `still_motion_samples` (renamed from the plan's
      `still_min_samples`).
    - Switch points of fact 12: the TUM header's frame line for a localization
      start, `enum SlamMode` and `SlamStatus.mode = 9` in the proto (additive;
      the Python stubs in `client/proto_gen` are not regenerated, Step 6),
      `ISlamOutput::updateMode` (called once at construction in every mode;
      `SlamServer` stores it in an atomic and `GetStatus` reports it), and
      `SlamServer::accumulatedMap()` (`GetMap` and it share
      `copyMapHistory()`). The pipeline throws `std::invalid_argument` for a
      localization start, before publishing anything.
    - `mslam` uses `getopt_long` (`-c/--config`, `-t/--trajectory`,
      `-h/--help`, `--mode`, `--map`, `--initial-pose`, `--save-map`). With `-t`
      or `--save-map` it runs `finish()` after the run, then writes the TUM
      file, then the map (checked live: `playback_publisher` at speed 1 into
      `mslam --save-map x.ply -t x.tum`, SIGTERM after 12 s: 54979 points,
      250 TUM rows). `main()` of both binaries prints a pipeline error as
      `error: ...` with exit code 1.
    - Checked: 31 new tests (`ctest --preset gcc` 490 tests, 25 s;
      `ctest --preset gcc-integration` 3 suites, 47.8 s). `bench_slam`
      odometry and pose-graph runs and `register_scans` equal the baseline
      binaries (poses and statistics lines, timings aside), and the `--tum`
      file of the pose-graph run is byte-identical.
- [x] **Step 2, the frozen map** (reversible since 2026-12-13; done
  2026-12-13, result at the end of the step).
  - A `LocalizationMap`, built in the core from a list of clouds (the PLY's points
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
  - Result (2026-12-13, dev container, aarch64, GCC 16):
    - Built as written. `VoxelHashMap`: `freeze()` / `unfreeze()` / `isFrozen()`
      (the four writers throw `std::logic_error` naming the method, also for a
      no-op call), `contentVersion()` from one process-wide atomic counter, and
      `memoryStatistics()` (voxels, pool capacity in bytes, hash table as an
      estimate: bucket count x (key + value + 4 bytes)). `IMap::contentVersion()`
      defaults to `nullopt`, documented for Step 7 (key = map pointer +
      version). `LocalizationMap` (`maps` library, `LocalizationMapParameters`):
      `forStartup()` publishes chunks of at most 65536 points and `forSwitch()`
      publishes nothing; both release their references to the input as each
      cloud goes into the map; `releaseForMapping()` returns the unfrozen map
      with its version unchanged, after which `map()`, `sharedMap()` and a second
      release throw. `NullSlamOutput` overrides the shared
      `updateMapIncrement`.
    - PLY provenance: `comments` (a `std::span<const std::string>`, default
      empty) on both `writePlyPointCloud` overloads, `PlyPointCloudWriter` and
      `plyFileSize`, written after the format line; a line end in a comment
      throws `std::invalid_argument` before anything is written;
      `readPlyPointCloudWithComments()` returns `PlyPointCloudFile`
      (`readPlyPointCloud()` is unchanged). `MapProvenance.hh` (`slam`):
      `mapProvenanceComments()`, `mapProvenanceWarnings()`, `provenanceLine()`.
      `bench_slam --save-map`, `mslam --save-map` and `dense_cloud` write them
      (`dense_cloud` its own set: no `map.*` keys, so nothing of those is
      compared; `source`, `trajectory`, `dense.*`). Not wired yet: the warnings
      at map load (Step 4d, with the floor-normal check).
    - Deviations: the preprocessor has no maximum distance, so none is written
      (`map.max_range` only prunes the registration map); `frame` is `map` also
      for a localization start (the loaded map's frame); the warnings do not
      compare `points_per_second` or the strategy; an unknown format version
      gives one line saying nothing was checked. `LocalizationMap` does not filter
      non-finite points (it equals `addScan`, which does not either): the PLY
      loader of Step 4d should.
    - Checked: 36 new tests (`ctest --preset gcc` 526 tests, 25 s;
      `ctest --preset gcc-integration` 3 suites, 47.7 s). `bench_slam`
      odometry and pose-graph runs and `register_scans` equal the baseline
      binaries (poses and statistics lines, timings aside); the pose-graph
      `--save-map` file has the same 90311 points byte for byte after its
      header, which gains 648 bytes of comments.
- [x] **Step 3, `Slam::resetTo(T)` and `Slam::changeFrame(T)`** (done
  2026-12-13). Not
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
  - Result (2026-12-13, dev container, aarch64, GCC 16):
    - Built as written. `ImuMath`: `headingOf(R)` and
      `rotationFromHeadingAndGravity(heading, f)` (exact to 1e-12 at every tilt
      tried, 90 deg heading and 20/20 deg tilt included, where the naive Euler
      composition is more than 10 deg off; refused for a non-finite or zero
      (norm below 1e-3) force and when `hypot(f_y, f_z) < sin(5 deg) |f|`, i.e.
      the x axis within 5 deg of vertical; 84.9 deg of elevation is accepted).
    - `Slam::resetTo(T, timestamp_ns = nullopt)`: pose through `setPose`,
      zero velocity, the state's own biases kept, the preintegrator reset with
      them, `previous_state_ = state_` with `has_previous_state_` on, gravity
      alignment marked done. **Time semantics:** `T` holds at `timestamp_ns`,
      which becomes the IMU clock. `Slam::Predict` then integrates
      `[timestamp_ns, first sample]` and every later interval once, and the
      next `Update` relates the reset state to the scan with exactly those
      samples (the localizer passes the stamp of the last sample or split
      sample it consumed, i.e. the init window's last `t_end`). Without the
      timestamp the clock is cleared as at seeding and the first sample only
      seeds it (at most one IMU period skipped). The timestamp parameter is the
      one addition to the brief: the pipeline feeds the window's samples to the
      localizer, not to `Slam`, so `Slam` cannot know the time otherwise.
    - Biases: `resetTo` takes `state_`'s, which is what `Update` carries on the
      IMU and dead-reckoning paths. A LiDAR-only `Update` leaves zeros in
      `state_` (`toSlamState`), so a re-initialization after one starts from
      zero biases; the stale `previous_state_` biases of `ResetPose()` are not
      used (test `FollowsTheStatesBiasesNotAStalePreviousState`). Step 4d may
      want to pass the last good biases explicitly.
    - `Slam::changeFrame(T_new_old)`: world-frame members audited. Handled:
      `state_` and `previous_state_` (position `T p`, rotation `R_T R` through
      the Euler conversion, velocity `R_T v`). `previous_state_` matters in
      dead-reckoning mode, which differences poses against it to get the
      velocity, and in the IMU path, where it is the factor's fixed pose and
      the prior of velocity and biases (tested for both). Left alone: biases,
      preintegrator deltas, IMU clock (body frame); statistics, first-round
      increment and last fit (norms and counts). Nothing in the registrations
      survives an `Update` in the world frame: `IcpWorkspace` rebuilds its
      source cloud from the scan and the state, the constraints and normals
      each round (the `NormalEstimator` is reset in every `Align`), and the
      kept `Solver`s are refreshed with `setData`/`setModel` and the previous
      state each scan. The registration map is the caller's: `Slam` has no
      setter, so the pipeline has to give the next `Update` a map in the new
      frame (Step 5/6). A tilt in `T_new_old` above 1 deg is logged as a
      warning and applied.
    - Added: `Slam::preintegrator()` (const accessor, for the tests).
    - Checked: 25 new tests (14 in `test_imu_math`, 11 in `test_slam`);
      `ctest --preset gcc` 551 tests, 25 s; `ctest --preset
      gcc-integration` 3 suites, 46.5 s. The odometry and pose-graph
      `bench_slam` runs and `register_scans` equal the baseline binaries
      (poses and statistics lines, timings aside). Mutation checks: with
      `has_previous_state_` left off, `TheFirstImuFactorStartsAtTheResetState`
      fails (0.5 m against 0.125 m) and `DeadReckoningVelocityIsRelativeToTheResetState`
      too; without the `previous_state_` transform `ThePreviousStateIsMovedToo`
      fails.
- [x] **Step 4a, the fresh fit, extracted.**
  - Move the fit measurement out of `ScanSequenceRegistration::add` into
    `RegistrationFit measureFit(IcpWorkspace &, const IMap &, const
    PointCloud &, const Eigen::Affine3d &)`.
  - It is a pure move: the same objects, the same call order, the same
    in-order RMS loop.
  - Accepted when the `register_scans` references (b and c on
    `test/data/registration`) and the pose-graph references are unchanged,
    compared with a binary built before the change with the same toolchain.
  - Result (2026-12-13). `measureFit(IcpWorkspace &, const IMap &, const
    PointCloud &, const Eigen::Affine3d &)` is declared next to
    `RegistrationFit` (`IcpWorkspace.hh`, with the contrast to
    `fitAfter` / `Slam::lastFit()`, fact 6) and defined in `IcpWorkspace.cc`:
    `begin`, `findPlaneConstraints`, the same in-order RMS loop; `points` is the
    cloud's size, `valid` is `matched > 0` (as in `fitAfter`), RMS 0 with none.
    `ScanSequenceRegistration::add` calls it on its second workspace and copies
    `matched` / `rms_m` into `SequenceStep`, whose fields are unchanged
    (`LoopCloser`, `register_scans` read them as before). Tests
    `MeasureFit.*` (`test_scan_sequence_registration`): equals the step's
    `matched_points` / `rms_m` with `EXPECT_EQ` on an independently built map,
    and the no-correspondence case. Against the pre-change binaries
    (`build/baseline/`, same toolchain): `bench_slam` on `living_room_garden`
    with `mslam.jsonc` and `mslam_pose_graph.jsonc`, `bench_slam` on
    `neighboorhood` with `mslam_neighborhood.jsonc`, and `register_scans` on
    `test/data/registration` give identical poses (odom and map), `registration:`
    first round and final RMS / matched, `loops:` ranges, `map:` and
    `pose_graph:` counters, and identical `register_scans` lines (matched, rms,
    first_round, pose); only timings differ. `ctest --preset gcc` 553 tests and
    `ctest --preset gcc-integration` 3 suites pass.
- [x] **Step 4b, `InitialAligner`** (done 2026-12-13, result below). Pure: fine
  and coarse maps in, prior and window out.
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
  - Result (2026-12-13, dev container, aarch64, GCC 16, 11 hardware threads):
    - **Built as briefed.**
      - `VoxelHashMap::isOccupied(point)`: one hash lookup.
      - `LocalizationMapParameters::coarse` (`CoarseMapParameters`: voxel, points per
        voxel, radius): `LocalizationMap` fills a second frozen `VoxelHashMap` in the
        same pass as the fine one (each input cloud goes into both before it is
        released), read through `coarseMap()` (throws when there is none or
        after `releaseForMapping()`, which drops it), with `coarse_points`,
        `coarse_voxels`, `coarse_pool_bytes` and `coarse_table_bytes` in the
        statistics. Without a spec nothing changes.
      - The 17 `localization.init_*` keys (flat in `LocalizationParameters`,
        parsed, validated, errors name `localization.<key>`).
      - `InitialAligner` (`include/mslam/slam/localization/InitialAligner.hh`,
        `src/slam/localization/InitialAligner.cc`, in `slam`): steps a to g of
        the brief. `InitialAlignment` holds the reason, pose, fit, runner-up,
        uniqueness, the six eigenvalues and the two information figures, the
        counts, every candidate with its score and whether it was refined,
        every distinct result, and the times. `searchRadiusForGate()` sits next
        to it (`ScanSequenceRegistration`'s copy is untouched), and
        `coarseMapParameters()` turns the settings into the coarse spec.
      - `test/bench_align.cc` (built by default, not a CTest entry).
    - **Deviations.**
      - The coarse map is a `VoxelHashMap` of the first N points per voxel in
        input order (0.25 m, 8 points, as Step 0a measured), not the
        "centroid-thinned frozen points" this plan said. It has the same
        insertion rule as the fine map, so it equals one `addScan` of the
        concatenated clouds (tested).
      - `alignmentHeadings()` and `alignmentOffsets()` take a `max_count` and
        return `std::optional`: a search over the limit (even a sigma of 1e12)
        is refused before anything is enumerated. `align()` throws
        `std::invalid_argument` for a non-finite hint or a negative sigma, the
        constructor for non-positive gates, steps and voxels or zero counts.
      - `InitialAlignment::pose` is valid when `has_pose`: not for
        `too_few_points`, `no_gravity` and `search_too_large`.
      - `NoConvergence` is "every distinct result's fresh fit has no
        constraint".
      - The specific force in `bench_align` is the mean of the IMU samples from
        the first window scan's stamp to its last point's time (the brief said
        "up to the last window scan's end time"; samples from before the window
        are not part of it). It is 95 samples for 10 scans of
        `living_room_garden`.
      - `bench_align --truth x,y,z,heading` is an addition: it prints the
        result's error and the rank of the candidate nearest the truth.
    - **The fine map's search radius is the config's** (`map.search_radius`,
      1 voxel of 0.1 m in `mslam_pose_graph.jsonc`), as briefed, so the fine
      ICP and the fresh fit see correspondences out to about 0.1 to 0.17 m
      although `init_fine_gate` is 0.3 m. Step 0a's registrations used
      `ceil(gate / resolution)` voxels. The figures below are with the 1-voxel
      map. For the 0.3 m gate to mean it the fine map needs a radius of 3,
      which also changes the tracking (a Step 0b / 4d decision, not made here).
    - **Tests** (50 new; `ctest --preset gcc` 603 tests, 32.3 s, up from 553
      and about 25 s; the aligner suite, `ctest --preset gcc -R
      "InitialAligner|AlignmentGrid|SearchRadiusForGate"`, takes 7.3 s; the
      first version took 24 s and was cut by lower point densities, short ICPs
      where a test checks a reason or the search and not the last millimetre,
      5-heading sweeps in the determinism tests and fewer hints per loop, with
      the 2 cm / 0.5 deg assertions and `expectNeverAcceptedWrong` unchanged;
      `ctest --preset gcc-integration` 3 suites, 49.0 s: `SlamIntegration`
      7.2 s, `SlamIntegrationNeighborhood` 35.1 s,
      `SlamIntegrationRotationOnlyDeskew` 6.7 s). 33 are in
      `test_initial_aligner.cc`, 8 are `LocalizationMapCoarse.*`, 3
      `VoxelHashMapOccupancy.*` and 6 are in `test_json_config`. The aligner
      tests use synthetic rooms (random samples of planes, a map from one
      sampling and a window from another, noise-free), with a fine map of
      **radius 1**, as `map.search_radius` is in the integration configs and
      what `bench_align` and the pipeline will use:
      - basin: an asymmetric room (a rectangle with a box and a shelf), hints
        within 0.5 m and 15 deg, accepted within 2 cm and 0.5 deg;
      - rejection: a window of one heading from 120 and -120 deg off is not
        accepted. This room converges from up to 90 deg (the basin of a
        noise-free room is wider than the +-15 deg of the real recording;
        which angle is the edge depends on the sampling density).
      - **Radius 1 and the place-alike, found by the radius change.** With the
        1-voxel fine map the room turned by half a revolution (hints from about
        150 to 180 deg off) is **accepted at the wrong pose**: 93 % matched at
        RMS 20 mm, 2.47 m and 180 deg from the truth (it was `high_rms` with
        a radius-3 map: 95 % at 35.6 mm). The reach of the 1-voxel map
        truncates the residuals, so the RMS gate of 0.03 loses its margin. The
        real-data place-alike of measurement b (38.9 mm with the radius-1
        map of `bench_align`) is still above the gate, but 7b's figures and
        this room say the same: with radius 1 the RMS gate does not hold in
        general. The aligner's logic was not changed; the rejection test keeps
        radius 1 and a hint it rejects, and
        `ThePlaceAlikeMinimumIsRejectedWhenTheFineMapReachesTheGate` shows the
        same hint at 180 deg rejected (`high_rms`) with a radius-3 map. This is
        input for the radius decision of Step 0b / 4d. No test accepts a pose
        more than 2 cm / 0.5 deg from the truth (`expectNeverAcceptedWrong`);
      - full sweep from 150 deg off: accepted at the truth;
      - a square room with the sensor at the centre: `ambiguous` with the full
        sweep, the runner-up turned by a multiple of 90 deg (which multiple
        depends on which three of the four symmetric candidates are refined);
        accepted with a window of one heading (the documented limit);
      - a corridor and a bare floor: `degenerate`;
      - a sensor tilted 20/20 deg at a 90 deg heading: accepted at the truth;
      - a search of 5 headings x 5 positions: accepted at the truth;
      - the candidate counts and order (position index x headings + heading
        index; 1, 3 and 12 headings, 1 and 9 positions), `search_too_large`
        (108 candidates, and a sigma of 1e12), `no_gravity` (a force along x,
        zero, NaN) before the size of the search, `too_few_points` before
        both, `no_convergence` (100 m away), `low_matched_fraction` and
        `too_few_matches` (half of the window far from the map), `high_rms`;
      - determinism (5 candidates, short ICPs): the same call twice, a call in
        between, a fresh object, and 1 against 4 threads give equal poses,
        fits, scores and results (`EXPECT_EQ`); skipped without TBB.
    - **Reference runs** (the three commands of the brief against
      `build/baseline/`): `bench_slam` odometry and pose graph and
      `register_scans` give identical lines (poses, `registration:`, `map:`,
      `loops:`, `pose_graph:` and the `register_scans` lines), timings aside.
      ASan and UBSan (GCC 16, `-O1`, Debug, the recipe of AGENTS.md):
      `test_initial_aligner` (32 tests, 524 s), `test_localization_map` and
      `test_voxel_hash` pass with no report (run on the first version of the
      aligner tests, before the speed-up and the radius-1 maps; the aligner
      code did not change).
    - **Measurements** (`bench_align -c test/integration/mslam_pose_graph.jsonc`,
      first 10 scans, window 82015 points, 9773 after the 0.1 m thinning and
      26570 after the 0.05 m; times are minima of 3 to 5 runs in one process;
      the Pi 5 is not measured):
      - **a. Self-alignment** (`lrg_pg.ply`, truth = the identity):

        | hint | candidates | reason | error | fit | uniqueness | information (t / r) | true-heading rank | total, 1 / 4 threads |
        | --- | --- | --- | --- | --- | --- | --- | --- | --- |
        | identity, defaults | 1 | accepted | 0.55 mm, 0.0007 deg | 26546 / 26570 (99.9 %), 5.9 mm | none | 0.2255 / 1.778 m^2 | 1 of 1 | 114 ms / not run |
        | 0.5 m, 15 deg off, defaults | 1 | accepted | same | same | none | same | 1 of 1 | 277 ms / 100 ms |
        | 1 m, 90 deg off, sigma 1 and 3.1416 | 12 | accepted | same | same | none (the other two results: 56 % and 55 % matched, 60 and 65 mm, not plausible) | same | 1 of 12 (score 5020 against 2455 for the second) | 1826 ms / 663 ms |

        The three results are the same pose to the last digit. Full sweep: 3
        coarse ICPs; scoring 1.7 ms, coarse 1419 ms, fine 404 ms at 1 thread
        (508 and 149 ms at 4). The outputs at `--threads` 1, 4 and 0 are
        identical (times aside) and `--repeats 5` reports identical results.
        The eigenvalues of H: 5431, 6187, 8172, 49107, 119194, 142683.
      - **b. Place-alike** (`living_room_garden` in `full-house_pg.ply`, full
        sweep, position sigma 1): `high_rms`, not accepted. The best result is
        92.7 % matched (24639 / 26570) at RMS 38.9 mm, pose `0.206 0.178 0.004
        -0.003 -0.002 2.977` (the 170 deg attractor of Step 0a); the other two
        results are 55 and 61 % matched at 62 and 51 mm. Only the RMS rejects
        it (92.7 % is above the 0.8 fraction), with a margin of 1.3 against
        0.03. 2127 ms at 1 thread, 712 ms at 4.
      - **c. Cross-session** (`full-house-fast` in `full-house_pg.ply`, full
        sweep; position sigma 0.5 and 1 give the same result): accepted at
        `0.010312182 0.012058308 0.001845775 -0.000031916 -0.002161509
        0.045720790` (Step 0a: `0.011 0.013 0.003 0.000 -0.002 0.046`), 25533 /
        25665 matched (99.5 %), RMS 11.8 mm. The true-heading candidate
        (index 0) scored 7683 against 3960 for the next. Information 0.242 /
        1.729; 522 ms at 4 threads.
      - **d. Information and gates.**
        - Translation information (`translation / matched`, dimensionless, at
          most 1/3): the recordings 0.19 to 0.24 (`living_room_garden` self
          0.225 and in the house 0.191, `full-house-fast` 0.242), synthetic
          rooms 0.218 and 0.227, a synthetic 20 m corridor 0.0036 (the noise
          floor of the estimated normals: the walls have an exact zero in
          `n_x`). A bare floor gives 0.0000 and a floor with one wall 0.0009.
        - Rotation information (m^2): the recordings 1.73 to 1.78, rooms 0.77
          and 1.35, the corridor 0.49 to 0.54 (its weakest axis is the roll
          about the corridor, lever arms of at most 1.25 m), floor plus one wall
          2.9, a bare floor 0.0000 (the heading is not observed).
        - Defaults set to **`init_min_translation_information` 0.03** (8 times
          the corridor, 6 to 8 times below the recordings) and
          **`init_min_rotation_information` 0.1** (5 times below the corridor,
          which is not rotation-degenerate, and 17 times below the recordings).
          The rotation one is the weaker choice: the only rotation-degenerate
          scene measured is exactly flat (0), and the noise floor of this
          figure grows with the lever arms and is not known. Both are
          placeholders for Step 0b, which needs real corridors. They replace
          the 0.05 / 0.05 the code started with.
        - `init_max_rms` 0.03 and `init_min_matched_fraction` 0.8: the accepted
          fits are 5.9 mm (self) and 11.8 mm (cross-session) at 99.5 to
          99.9 %; the rejected place-alike is 38.9 mm at 92.7 % (35.6 mm at
          95 % in the synthetic room with a radius-3 fine map; with radius 1 that room's
          half-turn gives 20 mm and is accepted, see Tests). **No change.** But the reject side has
          little room: the 0.03 gate is 2.5 times the cross-session RMS and
          only 1.3 below the place-alike one, and the matched fraction does not
          separate them at all (99.5 against 92.7 to 95 %). Step 0b should look
          at more pairs, and at the uniqueness and an RMS ratio against the
          self-fit, not at the fraction.
    - **Time.** The plan's 1 s target is for the Pi 5, which cannot be
      measured here. In the container (aarch64, M3 host, 11 hardware threads):
      a one-candidate alignment inside the basin takes 114 to 277 ms at 1
      thread and 100 ms at 4; a 12-heading sweep 1.8 s at 1 thread and 0.66 s
      at 4 (3 coarse and 3 fine ICPs of up to 30 x 5 iterations; scoring 2 ms);
      the two rejected cross-session starts 2.1 s and 0.5 s. The ICPs are the
      time, so the budget is `init_max_refinements` and the iteration counts.
      Not measured: the Pi 5, and a 100-candidate grid on a recording (the
      scoring was only run for 12).
    - **Found, not fixed.**
      - The fine map's radius (above).
      - `bench_align` stops with an error when no IMU sample falls inside the
        window's time span (a recording whose IMU stream starts after the
        first scan).
- [x] **Step 4c, the `Localizer` state machine** (done 2026-12-13, result
  below). Pure, tested with a fake aligner.
  - It covers:
    - the states and their transitions;
    - the hint candidates, the attempts and the stillness check;
    - the Lost hysteresis and timeout;
    - Reset, and `SetPose` (latest wins);
    - the outputs of the table above.
  - It adds `lastScanTracked()`, answered after the scan is processed.
    `seeding()` is queried before a scan is processed (`bench_slam.cc:540`), so
    it cannot say whether the last init scan got a pose.
  - **Result.** New `include/mslam/slam/localization/Localizer.hh`,
    `src/slam/localization/Localizer.cc` (in `slam`) and `test/test_localizer.cc`
    (`test_localizer`); `InitialAligner.hh` gained the interface
    `IInitialAligner` (`align()` with the aligner's signature) and the shared
    `isValidHint()`, and `InitialAligner` is a subclass with `override` (no
    behaviour change: `bench_align` prints the same pose). No change to
    `SlamPipeline`, `Slam`, `main.cc`, `bench_slam` or the config: no new key,
    and the one new constant, `kMaxStillImuGapNs` (100 ms), is not one.
    - **The API** (4d is a dispatch on it). The `Localizer` owns the
      `LocalizationMap` (`map()`), the aligner (`unique_ptr<IInitialAligner>`),
      the `LocalizationParameters`, the hint list and the accelerometer scale;
      the constructor refuses a map without a coarse map, an empty or invalid
      hint list, a zero count and a bad scale (`std::invalid_argument`).
      Per scan: `wantsScan()` (Initializing, WaitingForPose, or the first scan
      after an acceptance) then `onScan(imu, cloud, end_ns)` returns a
      `LocalizerDecision` (`Collecting`, `WindowRestarted` + `WindowRestart`
      {Motion, ImuGap, NoImu} + `acceptance_discarded`, `Rejected` and `GaveUp`
      with attempt n of N and the reason, `Accepted` with the map-frame pose
      and `reset_stamp_ns` for `Slam::resetTo` (provisional: no row yet,
      `lastScanTracked()` false, `window_stamps` empty), `Confirmed` with that
      pose and the stamps of every window scan, the accepting one last (4d
      writes their rows then), `Ignored`); after `Slam::Update`,
      `onTracked(fit, estimate, end_ns)` returns a `TrackTransition` (none,
      `EnteredLost`, `Recovered`, `TimedOut`). `setPose(hint)` and `reset()`;
      `output()` = {state, pose, `lost`, `per_imu_sample`}; `state()`,
      `attempts()`, `lastAlignment()`, `acceptedAtNs()`, `lastGoodPose()`,
      `counters()` (windows aligned, restarts, accepted, discarded acceptances,
      gave up, tracked scans, Lost runs, Lost scans, longest Lost run) and
      `lastScanTracked()`. 4d: `if (wantsScan()) { d = onScan(...); if not
      Confirmed: act on d, publish output(), done }`, then `Update`,
      `onTracked`.
    - **Decisions** (the brief's rules held; these are what it left open):
      - A restart (motion, gap, no samples) drops the collected scans and the
        scan that triggered it; the next scan starts the window, and the gap
        reference is forgotten. A rejected window keeps the gap reference.
        A moving run counts across scans; a NaN sample is moving; a
        timestamp going backwards is a gap.
      - The mean specific force is over the window's scaled samples, in order;
        a scan's samples are committed only if the scan is still.
      - `SearchTooLarge` gives up at once only when **every** hint of the
        window gave it (with several hints another one may still run). The
        reason of a rejected window is the last hint's.
      - The prior uses the first hint and the window's samples so far; after a
        restart the window is empty, so it is level again. A rejected or
        accepted window's prior is computed before the window is dropped.
      - The acceptance is provisional (review, 2026-12-13): rows wait for
        `Confirmed`, so a discarded acceptance writes and retracts nothing,
        and the confirmed scan is counted as tracked once, by `onTracked()`.
      - A discarded acceptance drops the last good pose again and gives the
        attempt back (`attempts()` is as before the window); it is not bounded,
        so a sensor that keeps moving after each acceptance repeats the
        alignment (a cost, not a loop: each needs `init_scans` still scans).
        A first scan with no sample counts as a gap.
      - Lost: the timeout runs from the stamp of the scan that entered Lost
        and fires when it is exceeded (`>`); a recovering scan wins over the
        timeout; the scan on which it fires ends in WaitingForPose, so it has
        no row (`lastScanTracked()` false) and `output()` is already the
        frozen last good pose. A Lost scan between the gates keeps Lost and
        resets the recover count, and counts as "not bad" for the last good
        pose. `lost_scans` counts scans that ended in Lost, the entering one
        included.
      - `lastScanTracked()` is true when `onTracked()` left the scan in
        Tracking or Lost (every tracked scan, the confirmed one through its own
        `onTracked()`); false for the accepting scan, and after `setPose()` /
        `reset()`.
      - `setPose()` and `reset()` keep the map and the counters and **clear the
        last good pose** (the operator says the sensor is elsewhere; the
        estimator starts afresh), so a WaitingForPose reached afterwards shows
        the new prior. `reset()` brings back the start hints.
      - `reset_stamp_ns` is the accepting scan's end stamp: the estimator's IMU
        clock goes where the synchronizer's split sample puts it.
      - `onScan()` in Tracking or Lost without a pending acceptance, and
        `onTracked()` anywhere else (or before the first scan is confirmed),
        throw `std::logic_error`: they are dispatch bugs.
    - **Tests** (86, all in `test_localizer`, 0.12 s; `ctest --preset gcc` 689
      tests, 30.9 s, up from 603): the window, the force and the hint passed to
      the aligner (bit for bit), motion from the gyro and the accelerometer at
      the limit and one below, runs across scans, gaps (at and over the limit,
      inside a scan, between scans, backwards), a scan with no samples,
      attempts and the give-up, `SearchTooLarge`, several hints (order, first
      acceptance wins, one attempt), the provisional acceptance, the confirmed and
      the discarded acceptance (motion, gap, no samples, no rows, no pose to fall back on),
      the Lost and recovery boundaries at N and N - 1 and at the gates, the
      timeout in stamps, `setPose` and `reset()` from each of six situations
      (`TEST_P`), `lastScanTracked()`, the output per state (a prior tilted by
      the force, level before a sample, frozen in WaitingForPose), and the real
      `InitialAligner` behind the interface accepting two still scans of the
      asymmetric room (0.12 s). Two mutations (`>` for `>=` in the motion run
      and in the timeout) fail 8 tests.
    - **Verified** against `build/baseline/`: `bench_slam` with
      `mslam.jsonc` and `mslam_pose_graph.jsonc` on `living_room_garden` and
      `register_scans` on `test/data/registration`: identical, timings aside;
      `bench_align` a1: `-0.000421344 -0.000096776 0.000340721 0.000020044
      0.000076582 -0.000011740`. Not run: the integration suites (nothing in
      them uses the new code), sanitizers.
- [x] **Step 0b, the real basin and gates** (done 2026-12-13, result below).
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
  - **Result (2026-12-13).** Dev container, aarch64, GCC 16, 11 hardware
    threads; `bench_align` grid mode driven by `test/localization_align.py`
    (raw data in `build/localization_probe/0b/`, git-ignored: one CSV per
    variant, window and pair).
    - Pairs (the first 10 scans of one recording against the pose-graph map,
      `mslam_pose_graph.jsonc`, of another; window = raw points, not
      preprocessed). Positive: `full-house-fast` and `living-room-v2` in the
      `full-house` map, `full-house` and `full-house-fast` in the
      `living-room-v2` map. Self: `living_room_garden` in its own map.
      Negative (any acceptance is a false accept): `living_room_garden` in
      both house maps, `full-house` in the `living_room_garden` map.
      Simulator: `two_rooms_loop` in its own map (self), and
      `two_rooms_relocalize` (new, `simulator/trajectories/`: starts 2.12 m
      and 75 deg from the loop's start, still for 2 s, then through both
      rooms) in that map, with the TRUTH of its start.
    - There is no ground truth for the real pairs: the reference of a
      positive pair is the pose accepted from the identity hint with the
      narrow window, and "correct" means within 2 cm and 0.5 deg of it (self
      pairs: the identity). The simulator reference is the truth, `1.5 -1.5 0`
      and heading 75 deg in the loop's map frame; the conversion from the two
      `--gt-log` files was checked by aligning the loop's own first scans (error
      0.14 mm) and against `bench_slam --trajectory` (41 rows: 2.6 mm mean,
      9.5 mm max, 0.03 deg).
    - Grid: hint error 0 / 0.25 / 0.5 / 1 / 2 m (4 directions, 1 at 0 m) x
      heading error 0 / 15 / 30 / 60 / 90 / 180 deg = 102 hints per pair and
      window; window (a) = the defaults (0.5 m, 0.26 rad, one heading), window
      (b) = 1.5 m and pi (full sweep: 12 headings x 5 positions = 60
      candidates, 6 coarse refinements). 10 pairs x 102 x 2 windows = 2040
      runs per variant. The 2 m and 180 deg corners were NOT cut.
    - Reading the error classes: the narrow window cannot contain a heading
      error beyond its 15 deg, so those rows measure what the gates do with a
      wrong answer, not the basin.
    - **Success rate per hint error** (final defaults, correct / runs, all
      positive, self and truth pairs pooled; window a at heading error 0 or
      15 deg / 30 deg / 60 deg and more):

      | hint error | window a, <= 15 deg | a, 30 deg | a, >= 60 deg | window b, all headings |
      | --- | --- | --- | --- | --- |
      | 0 m | 14/14 | 2/7 | 0/21 | 42/42 |
      | 0.25 m | 56/56 | 8/28 | 0/84 | 168/168 |
      | 0.5 m | 55/56 | 8/28 | 0/84 | 168/168 |
      | 1 m | 53/56 | 12/28 | 0/84 | 168/168 |
      | 2 m | 32/56 | 13/28 | 0/84 | 167/168 |

      Window (a) is reliable inside its contract (hints up to 0.5 m and 15
      deg: 125 of 126 runs, the miss is a self-pair run at 0.5 m and 15 deg),
      holds to 1 m (53 of 56 at heading 15 deg or less) and loses at 2 m (32 of
      56); at 30 deg it finds the pose in about a third of the runs by luck of
      the scene (43 of 119), beyond that never. Window (b) found the correct
      pose in 713 of 714 runs, 2 m and 180 deg included (the one miss:
      `living-room-v2` in `full-house`, 2 m, 15 deg, 0.5 m coarse voxels,
      which is outside the 1.5 m window; it ends `low_matched_fraction`, so
      the Localizer would try the next window). The pre-0b defaults (coarse
      0.25 m) found 714 of 714. By class, window (b): positive 407/408, self
      204/204, simulator truth 102/102.
    - **Gates** (`localization_align.py gates`; correct = 966 results, wrong
      = 1074 results with a pose, final variant):

      | figure | correct | wrong |
      | --- | --- | --- |
      | RMS | 1.4 to 11.8 mm | 14.0 mm and up (real recordings: 37.8 mm and up) |
      | matched fraction | 0.9906 to 0.9991 | 0.137 to 0.964 |
      | matched points | 24300 and up | 3647 to 26470 |
      | translation information | 0.2255 and up | 0.006 to 0.298 |
      | rotation information | 1.26 and up | 0.064 to 2.39 |
      | uniqueness (runner-up / best RMS) | 2.9 to 10.1 (where a runner-up exists) | no wrong result reached the test |

      Neither the RMS nor the matched fraction separates alone with margin:
      32 wrong results fit at 14 mm RMS (the simulator's half-turned fit of
      the symmetric `two_rooms`, 89 to 91 % matched, narrow window and a 180
      deg hint) and 117 wrong results are 95 % or more matched (the place-alike
      fits of the house maps, 38 mm RMS and up). With both gates, `init_max_rms`
      0.02 m (1.7 times the largest correct, 1.9 times the smallest real wrong)
      and `init_min_matched_fraction` 0.95 (0.04 from both the smallest correct
      and the largest simulator wrong), no wrong result passes. The old values
      (0.03 m, 0.8) accepted those 31 simulator fits (31 of 2040 runs). The
      matched count (1000) stays a floor against a tiny window: the correct
      results have 24300 and up. The information thresholds stay (0.03 /
      0.1): the smallest correct 0.2255 / 1.26 are 7.5 and 12 times above, the
      synthetic corridor of Step 4b (0.0036 / 0.49 m^2) 8 times below the
      translation one; no real degenerate scene exists in the recordings, so
      they never decided a result. The uniqueness ratio stays 1.5: the correct
      results that had a runner-up measured 2.9 to 10.1 and no wrong result
      got to the test, so it is a margin, not an edge. `ambiguous` and
      `degenerate` never occurred on the grid.
    - **False-accept rate** at the new defaults over the whole grid: 0 of 2040
      runs, and 0 of 612 runs of the three negative pairs (495
      `low_matched_fraction`, 117 `high_rms`). With the old defaults: 31 of
      2040 (all simulator, narrow window, heading error 180 deg).
    - **With the pipeline's window** (`bench_align --preprocess`: each scan
      through the config's voxel filter, `min_intensity` 50, 0.1 m; reduced
      grid, 200 runs of the ten pairs, final defaults): 106 correct results, 0
      false accepts, window (b) 70/70. The window is sparser: correct RMS 0.9
      to 8.5 mm, matched 0.9937 and up, 6981 matches and up, but the smallest
      information of a correct result is 0.054 / 0.35, only 1.8 times the
      translation threshold. Step 4d should re-run this grid with its real
      window and revisit that threshold.
    - **Fine-map radius** (1 as the configs have it, against 3 =
      `searchRadiusForGate(0.3, 0.1)`, old gates and coarse 0.25 m, the whole
      grid): window (b) both 714/714 correct, but radius 3 separates the
      wrong results better in RMS (smallest wrong 48.7 mm against 37.8 mm on
      the real pairs, largest correct 12.7 against 11.8 mm; the simulator's
      half-turned fit: 20.0 mm against 14.0 mm) and in the uniqueness of the
      correct results (5.5 to 7.5 against 2.9 to 10.1). The narrow window gains
      (150 against 131 of 408 positive runs correct, because 30 deg hints now
      work 38 % against 13 %), but the matched fraction gets less selective
      (smallest correct 0.9989, largest wrong 0.9933, against 0.9906 and
      0.964). The fine stage costs 2.5 to 6 times more (full-house-fast in
      full-house, wide window, 1 thread: 303 against 1497 ms with coarse
      0.25 m), the whole alignment 1.6 times (with coarse 0.5 m: 2 to 3.6
      times). Recommendation:
      keep the config radius for the tracking, and give the aligner its own
      wider fine view, because the gate (0.3 m) is only honoured at radius 3:
      `LocalizationMap` would hold a third `VoxelHashMap` of the same points
      for the aligner (fine and fit stages) at `searchRadiusForGate(
      init_fine_gate, map.resolution)`, built once at startup next to the
      coarse one (the same kind of copy, one more hash map and its own normal
      cache), so the tracking registration of 4d keeps the config radius and
      its behaviour, and nothing needs `setNumAdjacentVoxelSearch` on the
      frozen map (it throws there). The alternative, a const lookup overload
      that takes the radius per call, avoids the copy but changes `IMap`.
      Not implemented here (it is a 4b/4d change); with it the
      0b gate values should be re-checked, since the margins above are
      measured at radius 1: at radius 3 the RMS gate has more room and the
      matched fraction less, and the matched gate would move to about 0.996.
    - **Search defaults** (window b, reduced grid 0 / 0.5 / 1 m x 0 / 90 / 180
      deg, 10 pairs, 270 runs per variant unless noted; times are under 5
      parallel jobs and only for the ranking):

      | variant | correct | wrong accepted | note |
      | --- | --- | --- | --- |
      | coarse 0.25 m (old) | 189/189 | 0 | reference |
      | coarse 0.5 m | 189/189 | 0 | median 848 against 2600 ms here, 2.3 times on the isolated runs |
      | coarse 0.1 m | 189/189 | 0 | median 13199 ms, 5 times slower |
      | heading 20 deg | 189/189 | 0 | no gain |
      | heading 45 deg | 189/189 | 0 | |
      | position step 0.5 m (400 candidates) | 189/189 | 0 | no gain |
      | 2 refinements wanted (4 max) | 189/189 | 0 | |
      | 5 wanted (10 max) | 189/189 | 0 | median 5014 ms, 1.9 times slower |

      All of them use coarse 0.25 m and the old gates, and the times of the
      variants are not comparable with each other beyond the ranking (the
      variant runs overlapped with other work, 9 jobs for the first rows and 5
      for the others).

      A wider grid (0 / 1 / 2 m x 0 / 60 / 180 deg) with coarse 0.5 m: base
      189/189; heading 60 deg 189/189; heading 45 deg 188/189; heading 90 deg
      161/189 (28 misses, all at the 60 deg hints, 45 deg from a candidate);
      2 wanted / 4 max 183/189 (6 misses at 2 m); 1 wanted / 2 max 159/189 with
      3 false accepts (no runner-up, the half-turned simulator fit at 14 mm /
      91 %, which the new matched gate stops). Decisions: coarse resolution
      0.5 m (the one change), heading step 30 deg (60 deg also found all, but
      45 and 90 deg did not, so 30 deg keeps a factor of two on the basin),
      position step 1 m, 3 distinct results wanted and 6 refinements.
    - **Time per alignment** (`bench_align --repeats 3` minima, machine
      otherwise idle, `full-house-fast` in `full-house` / `living_room_garden`
      in its own map, 1 thread; 4 threads in parentheses). Narrow window (one
      candidate): 106 / 90 ms (43 / 40). Wide window (1.5 m, pi, 60 candidates): 790 / 868 ms (369 / 353). The old coarse 0.25 m: narrow
      159 / 125 ms (60 / 46), wide 2092 / 1665 ms (693 / 591). Radius 3 with
      coarse 0.5 m: narrow 215 / 220 ms, wide 2089 / 3089 ms (4 threads 695 /
      1064). Mostly the coarse stage on the wide window: 459 / 449 ms of the
      790 / 868. The Pi 5 is not measured (the cores are slower, expect 2 to 3
      times); the target of 1 s is met on the dev container at 1 thread.
    - **Lost and recover gates** (provisional, "revisit in 4e"): the per-scan
      fit of the mapping runs (`bench_slam --trajectory`, `mslam.jsonc`, final
      RMS / matched fraction) was, p50 / p99 / max RMS and min matched:
      `full-house-fast` 11.9 / 22.6 / 32.8 mm, 0.786; `full-house` 10.0 / 16.3
      / 24.2 mm, 0.754; `living-room-v2` 10.0 / 15.2 / 24.1 mm, 0.931;
      `living_room_garden` 11.1 / 25.0 / 28.0 mm, 0.943; `outside` 17.9 / 28.7
      / 32.6 mm, 0.867. The Lost values (0.08 m, 0.5) sit 2.4 and 1.5 times from
      the worst tracked scan, and the recover values (0.05 m, 0.7) just above
      it, so the values are kept. They measure tracking against the run's own
      map; a real loss and a changed scene are not measured and need Step 4e.
    - **Robust loss** (time-boxed; code in `PointToPlaneRegistration`,
      `setRobustLoss(RobustLossKind, scale)`, `None` default, bit-identical to
      before when not set: test `NoRobustLossIsBitIdenticalToNeverSettingOne`;
      used by the aligner through `InitialAlignerParameters::loss_kind` and
      `bench_align --loss huber|cauchy --loss-scale m`, not a config key).
      Window b, 0 / 1 m x 0 / 90 / 180 deg, eight pairs, 120 runs per variant.
      No loss: 75/75 correct positives, correct RMS 10.8 mm median. Huber 0.05
      m, Cauchy 0.05 m and Cauchy 0.02 m: 75/75, the correct results move by
      0.1 mm RMS and at most 0.7 mm in pose, so on these pairs (same house,
      other session, hardly any changed surface) the loss neither helps nor
      hurts the accepted pose. It lowers the wrong results (smallest RMS 38.9
      to 27.0 mm), i.e. it narrows the gap the RMS gate lives on from 3.3 to 2.3
      times, and their matched fraction. Decision: off, and not worth a key.
      What would show a benefit is a pair with a changed scene (moved
      furniture, a door), which the recordings do not have; the simulator could
      make one with an edited scene (move an obstacle between the map and the
      relocalization run) and the same grid, then the loss would be judged by
      the correct-result RMS and the margin to the wrong ones.
    - Defaults changed in `LocalizationParameters` (`IConfig.hh`):
      `init_min_matched_fraction` 0.8 -> 0.95, `init_max_rms` 0.03 -> 0.02,
      `init_coarse_resolution` 0.25 -> 0.5 (readme key table updated, and
      the tests that pinned them). Unchanged and now documented as measured:
      the sigmas, the counts, the steps, the gates of the fine stage, the
      information thresholds, the uniqueness ratio, the Lost and recover gates
      (provisional).
    - Caveats: no ground truth on the real pairs (the reference is the
      aligner's own accepted pose, so a shared systematic error would not
      show); the first 10 scans of a recording are still and level, which is
      the start the Localizer will wait for, but a recording that starts moving
      is not covered; the maps are the pose-graph maps of the same recordings
      the gates were measured on (the recordings of one house, two sessions
      each at most); the simulator is noise-free; the grid hints are
      deterministic offsets, not a distribution; times are for the dev
      container and one thread count per column.
- [x] **Step 4d, pipeline integration.** (done 2026-12-13: part 1, the
  localization start, commit e1fbe1e; part 2, the runtime switch, below)
  - The early dispatch, and the map published at construction.
  - The output contract above: one transformed scan per processed scan.
  - Records:
    - the accepted window's rows are written at confirmation (the first scan
      after the acceptance is still: `Localizer` returns `Confirmed` with the
      pose and the window's stamps); a discarded acceptance writes none;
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
    `SlamPipeline::setMode()` applied between scans; in odometry the
    pipeline keeps its published increments as shared pointers; the
    map-to-localization build and `changeFrame`; the localization-to-mapping
    hand-over; `bench_slam --switch <scan>=<mode>[,...]`; the TUM header's
    mode segments. Design review first on keyframe ids and the keyframe-stream
    epoch across pose-graph segments.
  - **Part 2 result (2026-12-13, `SlamPipeline::setMode()`, `bench_slam
    --switch`; design in `docs/arch.md`, "Switching modes").**
    - API: `ModeChange setMode(SlamMode)` (`switched` / `no-op` / `refused` with
      the reason, `build_ms`, `map_points`, `map_voxels`), `mode()`,
      `modeSegments()`, `backgroundClouds()`, `backgroundKeyframes()`;
      `Slam::setMap()`, `Localizer::startTracking()` / `releaseMap()` (additive);
      `ISlamOutput::resetKeyframes()` (default no-op; `SlamServer` bumps only
      the keyframe epoch); the TUM header's `# modes =` line (only after a
      switch); `bench_slam --switch`.
    - Odometry increments are now published through the shared overload
      (`make_shared<const PointCloud>`, kept for the freeze); `SlamServer` stores
      the same pointer. A localization start sets `init_scan_count_` to
      `kInitScans` (no seeding after a switch, `seeding()` is false there).
    - Tests: 9 `SlamPipelineSwitch.*` (both strategies, no pose jump, fixed
      records, refusals, no-op, loc-to-mapping content and pruning, keyframe
      epoch / background keyframes / pose table / re-send order, full
      M-L-M-L sequence, `reset()` in both modes), 1 `SlamServerStreamKeyframes`
      (`resetKeyframes()` over the wire: new keyframe epoch, same map epoch), 1
      header test; `ctest --preset gcc` 726 of 726 (35 s), `ctest --preset
      gcc-integration` 3 of 3 (46.5 s).
    - Unchanged outputs: `bench_slam` of `mslam.jsonc` and
      `mslam_pose_graph.jsonc` on `living_room_garden` (TUM, CSV and stdout with
      the timings normalised) and `register_scans` on the registration clouds
      equal `build/baseline/` byte for byte (the shared-pointer odometry change
      changes nothing).
    - Measured (dev container aarch64, GCC 16, `living_room_garden`, 1 run;
      `--threads 1` and `4` give byte-identical TUM and CSV in every run below).
      `800=localization,1000=mapping` odometry: frozen map 153068 points in
      39310 voxels built in 5.8 ms, pose jump 0.000 mm at both switches, the TUM
      step across the switches 36.9 and 43.6 mm against a median 33.3 mm
      (neighbours 28 to 44 mm), final pose 0.221 mm from the no-switch run.
      Pose graph: 87772 points in 37185 voxels in 4.0 ms; the drain moved the
      published pose by 2.697 mm / 3.068 mrad at the first switch (its final
      optimization, not a jump of the estimator), the TUM step 40.2 and 41.2 mm
      against a median 33.4 mm, final pose 1.6 mm from the no-switch run (which
      has its own loop corrections). With `1060=localization` added: second
      freeze 154355 points (odometry, 9.9 to 11.7 ms) and 92616 (pose graph,
      5.4 ms), 70 tracked scans and no Lost scan, final pose 0.33 mm (odometry)
      and 1.5 mm (pose graph) from the no-switch run, total time in the
      switches 23.8 and 36.7 ms.
    - The requested `400=localization,800=mapping` is refused at 800 on this
      recording, correctly: the walk leaves the 400-scan map at about scan 420
      (up to 6 m from it), the Localizer is Lost after 5 bad scans and
      WaitingForPose after 10 s, and mapping needs Tracking. The frozen map
      (77219 points, 19330 voxels, built in 3.1 ms; pose graph 54232 / 19315 in
      2.2 ms) is exactly the published one. Use `800=localization,1000=mapping`
      for a switch back. Both runs are bit-identical at 1 and 4 threads.
    - ASan and UBSan (`/tmp/mslam-asan`, `-O1`): the pose-graph run with
      `800=localization,1000=mapping,1060=localization` and the 20 tests of
      `SlamPipelineSwitch.*` and `SlamPipelineLocalization.*` are clean (38.6 s
      for the run). Its poses differ from the release build's in the last
      digits and the pose jump at 800 is 6.7 mm there (the loop decisions
      round differently), as for any other flags.
    - Not done: the RPC and the `ISlamControl` wiring (Step 5), the client
      (Step 6); no TSan (the runtime does not run in this container). The
      synchronous build of the frozen map is exempt from MSLAM-REQ-005 in the
      docs only (`requirements.md` untouched).
  - **Part 1 result (2026-12-13).** A localization start works end to end in `bench_slam` and
    `mslam`:
    - `SlamPipeline(slam, config, logger, output, std::optional<LocalizationStart>)`
      (`LocalizationStart`: map, path, hash, hints, optional aligner); the
      pipeline refuses a missing start, a start with the mapping mode, no IMU
      or LiDAR, and a `Slam` not built on `map.registrationMap()` (new,
      additive accessor of `LocalizationMap`); the loader is
      `loadLocalizationMap()` (library `slam_loader`, `LocalizationMapLoader.hh`:
      PLY with comments, provenance warnings, the floor-normal check, FNV-1a
      64 of the file); `startHints()` is the pure hint list.
    - Early dispatch in `processSyncedScan` and `reset`; `processImu` and
      `processScan` throw `std::logic_error` in localization (they bypass the
      synchronizer, so cannot say when to predict); `localizer()`,
      `lastScanTracked()`, `localizationMapPath/Hash()`,
      `localizationAcceptedScan/ConfirmedScan()`.
    - Design in `docs/arch.md`, "Localization" (with the MSLAM-REQ-005
      exemption); `requirements.md` untouched.
    - Measured (dev container aarch64, GCC 16, `living_room_garden`, map =
      `build/localization_probe/lrg_pg.ply`, `mslam_pose_graph.jsonc`):
      accepted at scan 10, confirmed at 11, 1119 tracked, 0 Lost; 1 and 4
      threads bit-identical (TUM and CSV byte for byte); final pose `0.043895746
      -0.000513901 0.001767714` against the mapping run's map pose `0.044370475
      -0.000735907 0.002387255`; per-row deviation from the mapping run's TUM:
      median 4.0 mm / 1.2 mrad, p99 28.6 mm / 8.4 mrad, max 61.6 mm / 11.8 mrad
      (the odometry TUM: 3.6 / 1.2, 29.7 / 10.9, 42.7 mm / 13.9 mrad), so the
      mapping trajectory's own seams (max 9.9 mm) are not the scale of the
      difference; the first 10 rows, the window, are 0.8 mm from the identity
      the mapping run seeds them at. Mapping outputs and `register_scans`
      are identical to `build/baseline/` (TUM and CSV byte for byte).
    - Cross-session in the `full-house` map (default hint, real preprocessed
      window, 4 threads): `living-room-v2` accepted at scan 10 (matched 100 %,
      RMS 8.1 mm, information 0.142 / 1.219), 1465 tracked, 0 Lost, ends
      Tracking; `full-house-fast` accepted at scan 10 (RMS 8.5 mm, information
      0.154 / 1.263), 1200 tracked, then Lost at scan ~1205 (5 bad scans), never
      recovered (209 Lost scans), `WaitingForPose` after the 10 s timeout, 1209
      TUM rows; the matched fraction was below 50 % from CSV row 986 on, the
      pose diverged from the same recording's mapping run (2.9 m at row 1100);
      with `map.search_radius` 3 the outcome is identical, so it is not the
      0.1 m reach. `living_room_garden` in the `full-house` map ends
      `WaitingForPose` with no acceptance (3 windows, last `low_matched_fraction`
      71.5 %, RMS 65.8 mm, information 0.217 / 0.859); with the preprocessed
      window the information thresholds still pass for both accepted pairs
      (0.14 and 1.2 against 0.03 and 0.1).
- [x] **Step 4e, test harness and integration suite.** (done 2026-12-13)
  - **Phase 1, the two open items of the Step 4d part 1 result, diagnosed
    before any bound was written** (dev container, aarch64, GCC 16;
    `test/bench_coverage.cc` is new and kept, see the readme):
    - **Self-localization deviation: not a localization defect.**
      `living_room_garden` in its own pose-graph map deviates from the
      pose-graph mapping rows by median 4.1 mm / 1.17 mrad, p99 28.6 mm / 8.3
      mrad, max 61.6 mm (row 729, 61.5 mm of it in z) / 11.8 mrad (row 742).
      - The mapping runs do not agree either: odometry rows against
        pose-graph rows differ by median 2.5 mm, p99 27.7 mm, max 28.6 mm /
        17.2 mrad (row 703 / 746). The deviation sits where they disagree:
        Spearman 0.70 of the per-scan deviation with the odometry-against-pose-
        graph one (0.64 with the scan's fit RMS; speed 0.30, angular rate
        0.24, the first-round correction -0.06). By blocks of 100 rows the
        median deviation is 1 to 6 mm everywhere except rows 600 to 800 (8.0
        and 13.7 mm), where the two mapping runs differ by a median 18 mm
        (against 0.3 to 4.5 mm elsewhere); the fit is the noisiest of the
        recording over rows 500 to 800 (21 to 23 mm RMS; 8 to 15 mm
        elsewhere).
      - The fit: localization's final RMS is 0.7 mm above the mapping front
        end's at the median (11.9 against 11.1 mm), and 5 mm above it at the
        worst rows (21.4 against 16.1 mm at row 729); matched fraction 0.995
        to 1.0. As a point-to-point check of the two poses against the frozen
        map (`bench_coverage`, RMS of the nearest distances within 0.1 m, a
        level dominated by the map's point spacing, so only the difference
        means anything): localization's pose and the pose-graph row differ by
        -0.01 mm on average over the run and by -0.12 mm in rows 700 to 760,
        where the localization pose is the nearer to the map in 62 % of the
        rows. Both trajectories fit the frozen map equally.
      - Localizing in the odometry run's own map deviates from the odometry
        rows by median 1.7 mm, p99 14.7 mm, max 34.1 mm (row 747); the two
        localizations (in the odometry map and in the pose-graph map) differ
        from each other by up to 36.3 mm at row 729. So this stretch is loosely
        constrained, in z above all, and the frozen map picks one of several
        trajectories that fit it equally well.
      - A hint 0.3 m / 10 degrees off and one 2 m off converge to the
        unperturbed trajectory to 3e-5 mm and 4e-6 mrad: the result is a
        stable optimum, not noise.
      - **Bound.** The 9.9 mm seam bound was the wrong yardstick: the seams
        are the mapping trajectory's own steps, not the uncertainty of the
        trajectory. The suite asserts the deviation from the pose-graph rows
        from row 10 on: median 8 mm and 3 mrad, p99 40 mm and 12 mrad, max 80
        mm and 16 mrad (1.3 to 2.6 times the measured figures, about the size of
        the two mapping runs' own disagreement, 28.6 mm / 17.2 mrad). It
        catches a frame, stamp or map mix-up (centimetres to metres), not
        millimetres of accuracy; accuracy against truth is Step 8.
    - **`full-house-fast` in the `full-house` map: the sensor leaves the mapped
      area (design A's known limit); the tracking does not fail inside the
      map.** `bench_coverage` with the fast recording's own mapping trajectory
      moved into the map's frame by the accepted start pose, 0.3 m gate: the
      covered fraction of a scan is 1.00 up to scan 920, 0.82 at 940, 0.70 at
      960, 0.30 at 1020 (median nearest distance 203 mm against 30 to 40 mm
      inside), 0.11 at 1060, 0.46, 0.78 and 0.50 at 1080, 1100 and 1120, and 0.95 to
      1.00 from scan 1140 on. The localization's matched fraction goes the same way
      (0.87 at 940, 0.46 at 1000, 0.26 at 1020, 0.16 at 1060, below 0.5 from
      scan 996), and at scan 1000 the covered fraction at the localization's own
      pose is 0.66 against 0.69 at the moved mapping pose. So the first
      collapse of the fit is the end of the map (about 190 scans, 9 s, rooms
      the `full-house` session did not walk), not a tracking failure at speed
      (0.2 to 1.3 m/s, up to 3.3 rad/s there, and tracking was fine at up to
      4.6 rad/s earlier, scan 500). Part 1's note was wrong in one number: the Localizer is
      Lost at scan 1001 (5 bad scans, matched 46.2 %, RMS 38 mm), not 1205;
      1209 is where it starts waiting for a pose (10 s Lost, 209 Lost scans).
      - What it shows about the policy: while Lost the estimator keeps
        registering against a map the sensor is outside of, and the pose
        diverges (0.2 m at scan 1000, 2.3 m at 1075, 14 m at 1150), so when
        the sensor is back in the map (scan 1140) the Lost pose is nowhere near
        it and `recover_*` can never be met. Recovery is a pose from outside
        (Step 5 `setPose`) or a new alignment from the last good pose; neither
        is in this version. Not changed here; the suite pins the outcome.
    - Tool: `test/bench_coverage.cc` (kept: a `bench_*` target, documented in
      the readme), driven with a TUM file moved by a few lines of numpy in
      scratch (not kept).
  - **Result.**
    - `CountingOutput` (now in `test/integration/ReplayHarness.hh`, with the
      playback source and the live loop, shared by both integration
      executables) counts transformed scans, one per processed scan in every
      strategy and mode. `SlamIntegration`, `SlamIntegrationNeighborhood` and
      `SlamIntegrationRotationOnlyDeskew` pass unchanged.
    - New executable `test_slam_localization`, three suites, one CTest entry
      each (label `integration`, in `gcc-integration`; each skips when a
      recording is missing). The map is built in the test: a synchronous
      `mslam_pose_graph.jsonc` replay whose published map (every increment since
      the last clear, as `--save-map` writes it) is kept as clouds in memory and
      given to `LocalizationMap::forStartup`; no PLY.
      - `SlamLocalization` (8.2 s, 8 tests): `living_room_garden` localized in
        its own map from the identity; no Lost scan, accepted at scan 10 and
        confirmed at 11, a row per scan; the deviation bounds above; the map
        never written (content version at the end equal to the start, one
        chunk publication and nothing after it, no clear or reset); one
        transformed scan per scan in every run; 1 and 4 threads and the live
        loop bit for bit (every row and the final pose); a hint 0.3 m / 10
        degrees off accepted at scan 10 and within 1e-5 m / 1e-5 rad of the
        unperturbed rows (measured 3e-5 mm); a hint 2 m / 90 degrees off ends
        `WaitingForPose` after 3 windows, no acceptance, no row.
      - `SlamLocalizationSwitch` (9.5 s, 8 tests): `800=localization,
        1000=mapping` with odometry and with the pose graph, at 1 and 4 threads,
        compared with the unswitched runs: both switches succeed, three mode
        segments, the output hears each, no map reset; the switch to mapping
        and, with odometry, to localization move the published pose by less
        than 1e-9; with the pose graph the jump at the switch to localization
        (2.70 mm / 3.07 mrad here) equals what a `finish()` right before the
        switch moves, and the switch adds nothing to it (a second run with
        `finish()` called by the test, stopped at scan 810); the frozen map's
        content version is constant between the switches and its point count at
        the switch back equals the one it was built with; after the switch back
        every frozen point is in the unfrozen map; no step above twice the
        median step at the switches; the end 0.2 mm (odometry) and 1.6 mm (pose
        graph) from the unswitched run; the odometry rows before the switch are
        the unswitched run's exactly; 1 and 4 threads bit for bit.
      - `SlamLocalizationCrossSession` (7.8 s, 2 tests): the `full-house` map
        (pose graph, 117264 points) with `living-room-v2` (accepted at scan 10,
        1465 tracked, no Lost scan, ends Tracking) and `full-house-fast` (accepted
        at scan 10, first Lost scan 1001, one Lost run of 209 scans, ends
        `WaitingForPose`, never Tracking after the first Lost scan, the map
        untouched).
    - The live loop with switches needed Step 5's `requestSetMode` (the
      switch is applied between scans by the loop thread); it is in Step 5.
    - `ctest --preset gcc` 726 of 726 (37 s); `ctest --preset gcc-integration`
      6 of 6 (SlamIntegration 7.3 s, Neighborhood 34.4 s, RotationOnlyDeskew 6.7
      s, SlamLocalization 8.2 s, SlamLocalizationSwitch 9.5 s,
      SlamLocalizationCrossSession 7.8 s). The odometry and pose-graph `bench_slam`
      TUM and CSV and `register_scans` equal `build/baseline/` byte for byte.
    - Left open: the Lost policy above (a Lost pose that diverges and cannot
      recover; `SetPose` is now the way out, Step 5); the accuracy against
      truth (Step 8).
- [x] **Step 5, control and status (C++).** (done 2026-12-13)
  - **Control path.** `ISlamControl::requestSetPose(hint, has_z)` and
    `requestSetMode(mode)` return a request id at once (one counter, from 1;
    the start hints are request 0), plus `modeSwitchUnavailable()` (the reason
    a switch can never succeed: `imu` or `lidar` off), which the server turns
    into FAILED_PRECONDITION.
    - `SlamRunner` keeps one pending slot per kind under a mutex (never held
      while the pipeline runs). Latest wins; a replaced id is reported as
      superseded when the loop next drains the slots (at most 64 are
      remembered; they only feed the status's recent list). Applied on the
      loop thread at the top of every iteration, so also while stopped and
      without stopping, and again right before each scan: mode first, then
      pose.
    - The determinism seam is `SlamRunnerOptions::before_scan(next_scan)`,
      null by default: called on the loop thread right before the pending
      requests are applied for the scan about to be processed (1-based, scans
      this runner handed to the pipeline plus one), so a request made in it is
      applied exactly where `bench_slam --switch N=mode` applies it.
    - `SlamPipeline::setPose(hint, has_z, id)` (localization only; refused in
      mapping and for a hint `isValidHint()` refuses, with a reason),
      `applyModeRequest(id, mode)` and `noteSuperseded(id, kind)`, each ending
      in a `RequestOutcome` (applied, no-op, refused with the reason, or
      superseded) recorded in the status. `setPose` does not touch the
      estimator; the Localizer returns to Initializing and the window deskews
      rotation-only. The guard in `preprocessLocalized` (a stale
      `previous_scan_used_imu_` after `setPose`) now has its test, and fails
      without the guard (checked by removing it).
    - `AlignmentHint` moved from `InitialAligner.hh` to `IConfig.hh` and the
      enums `LocalizationState` and `AlignmentReason` to the light
      `LocalizationStatus.hh`, so that `SlamOutput.hh` (and the gRPC server,
      which does not link moptim) can use them; no behaviour change.
  - **Status.** `ISlamOutput::updateLocalizationStatus(const
    LocalizationStatus &)`, a no-op by default, from the SLAM thread once per
    localization scan and at every change (start, request end, switch, reset).
    It carries the mode and state, the `episode_request_id` (the request whose
    hint the current episode came from; 0 for the start hints, a reset and a
    switch from mapping), `last_request` and the last 8 outcomes
    (`recent_requests`, oldest first: an addition to the brief, so that a poll
    does not miss a request a newer one overtook), the last alignment (reason,
    matched fraction, RMS, uniqueness, the two information values), the last
    tracking fit, the map's points and voxels, and the counters (attempts,
    Lost scans, Lost runs, longest Lost run). A SetPose's alignment verdict is
    that alignment once `episode_request_id` is its id.
  - **Proto (additive).** `rpc SetPose` and `rpc SetMode` with the messages of
    the brief (`SetPoseRequest` has `optional double z`); enums
    `LocalizationState` (`UNKNOWN` = 0), `AlignmentReason` (`NONE` = 0),
    `RequestKind`, `RequestResult`; `RequestOutcome`; the status as one nested
    message `SlamStatus.localization` (field 10; absent from a server without
    one, so its state reads `UNKNOWN`), not flat fields; `Pose3D` fields 7
    (`localization_state`) and 8 (`mode`), stamped from the last status (the
    state can lag a pose by one scan). The split between errors of the call and
    outcomes through the status is documented at the two rpcs.
  - **Errors, in this order.** UNAVAILABLE without a control;
    INVALID_ARGUMENT for a non-finite value, a negative sigma or an unknown
    mode; FAILED_PRECONDITION for `SetMode` with `imu` or `lidar` off and for
    `SetPose` when the server's mode is not localization. Everything that
    depends on the state when the request is applied (seeding, empty map, not
    Tracking, a `SetPose` after a pending `SetMode` that changed the mode)
    comes back through the status under the id. `Start`, `Stop` and `Reset`
    still return OK silently with no control (the item under "Found during the
    review", unchanged by choice). `main.cc` needed no change: the runner is
    the control and `setControl` runs before `run()`.
  - **Tests (24 new in `ctest --preset gcc`, 3 live ones in the integration
    suites).**
    - `test_slam_server`, over the wire with a fake control
      (`SlamServerControl`, 8): the three codes of each RPC and their order,
      ids increasing across the two RPCs, the hint forwarded (with and without
      z), `GetStatus` after `updateLocalizationStatus`, `Pose3D` carrying state
      and mode, an old-style status reading `UNKNOWN` and mapping.
    - `test_slam_pipeline`: `SlamPipelineSetPose` (every state, z, refused in
      mapping, refused hint), the deskew test, `SlamPipelineStatus` (one call
      per localization scan, per change, the request kinds, the bounded list),
      and `SlamRunnerRequests` (ids, `modeSwitchUnavailable`, latest wins with
      70 requests, mode before pose, the seam applies before its scan (the
      status index proves it), applied without stopping and while stopped, a
      race with a feeder thread for a thread sanitizer).
    - `SlamLocalizationSwitch.TheLiveLoopSwitchesLikeTheSynchronousReplay`: the
      live loop with `requestSetMode` made from the seam before scans 800 and
      1000 equals the synchronous `--switch` replay bit for bit (every row, the
      final pose, the segments and their start stamps), odometry and pose
      graph; both requests Applied in the status. The Step 4e note about this
      test is gone.
    - `SlamLocalization.ASetPoseRequestRecoversARunWaitingForAPose`: the live
      loop with the far hint (2 m, 90 degrees) gives up at scan 30, a SetPose
      with the true pose (identity, 0.1 m / 0.1 rad) made before scan 31 is
      accepted at scan 40 and tracked to the end; the status names the request
      as the episode, `ACCEPTED`, matched >= 0.95; the rows equal the
      unperturbed trajectory within median 0.22 mm, p99 8.4 mm, max 14.8 mm /
      2.7 mrad (a different window gives a slightly different start).
  - **Checks (dev container, aarch64, GCC 16).** `ctest --preset gcc` 750 of
    750, 37 s; `ctest --preset gcc-integration` 6 of 6: SlamIntegration 7.5 s,
    Neighborhood 32.8 s, RotationOnlyDeskew 6.7 s, SlamLocalization 10.4 s (was
    8.2: one more live run), SlamLocalizationSwitch 13.5 s (was 9.5: two more
    live runs), CrossSession 7.6 s. The odometry and pose-graph `bench_slam` TUM,
    CSV and stdout and `register_scans` equal `build/baseline/` byte for byte.
  - **Left for Step 6:** regenerate `slam_pb2*` only; the clients and the viewer
    (the contract is in the proto comments and the readme, "Control requests").
    Not done: TSan (the runtime does not run here; the locking is one mutex over
    the two slots and the superseded list, taken for a few instructions by the
    requesting threads and by the loop when it drains, never while calling the
    pipeline, plus an atomic flag to skip the lock).
- [x] **Step 6, clients (Python).** (2026-12-14)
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
  - **Result (2026-12-14).**
    - Stubs: `slam_pb2.py`, `.pyi` and `_grpc.py` only, from `../grpc/slam.proto`
      with the environment's grpcio-tools 1.78.0 (protobuf gencode 6.31.1, the
      header the files already had); `git diff --stat client/proto_gen` is
      those three files.
    - New: `localization_control.py` (send and poll, shared by the tools and
      the viewer), `localization_status.py` (the mode and state rows),
      `placement.py` (heading, candidate pose, the scan moved from the prior to
      it, the click ray), `localization_panel.py` (the viser controls),
      `tools/set_pose.py`, `tools/set_mode.py`. Changed: `viewer.py` (panel,
      scan hook), `sensor_status.py` (`on_localization` callback).
      Hidden until the status has a localization part, so an old server looks
      as before.
    - Tests: 133 `unittest` tests in `client/`, 85 before plus 48 new (22 in
      `test_localization_control`, 9 in `test_localization_status`, 17 in
      `test_placement`); ruff check and format clean.
    - Live (the dev container `bold_lichterman`, port 50052 published,
      `mslam_pose_graph.jsonc` with a `--map` made by `bench_slam
      --strategy pose_graph --save-map` of `living_room_garden`, replayed by
      `playback_publisher` at 0.25x): `set_pose` at the identity accepted
      (matched 100 %, RMS 7.5 mm, exit 0); `set_pose` 6 m / 4 m / 150 deg with
      0.3 m / 10 deg sigmas rejected, `low_matched_fraction` (28.9 %, 90.1 mm,
      exit 1); `set_mode mapping` while tracking applied, `set_mode
      localization` applied (back to Tracking at once), again a no-op;
      `set_mode mapping` while Initializing refused ("the Localizer is
      initializing: there is no trustworthy pose to map from", exit 1);
      `set_pose` in the mapping mode `FAILED_PRECONDITION` (exit 1); a request
      during motion times out (exit 2: the initialization needs a still
      window, and the recording moves after its first seconds).
    - The viewer's panel, driven through its handlers against that server (no
      browser): hidden before the first status, then `Mode: localization,
      Initializing`, `Tracking` with `Last alignment: accepted, 100.0 %
      matched, RMS 7.6 mm`, `Mode: mapping` with the set-pose controls
      disabled and the hint shown, back to `Mode: localization, Tracking`.
      Not seen: Lost and Waiting for pose live (unit-tested), and nothing
      was looked at in a browser.
- [x] **Step 7, normals across scans.** (done 2026-12-14, result below)
  - `IcpWorkspace::begin` keeps the normal cache when the map pointer and
    `contentVersion()` are equal and not `nullopt`.
  - A size cap clears it in `begin()`; that stays neutral.
  - Bitwise neutral in every strategy (fact 7).
  - Measure the normals time and the cache memory on `living_room_garden`.
  - **Result (2026-12-14).** The decision lives in `NormalEstimator::begin(map,
    max_entries)` (`Kept`, `Reset`, `ResetOverCap`); `reset()` still always
    drops (and records the version). `IcpWorkspace::begin` calls it with
    `kMaxCachedNormals` = 2^18 (`setMaxCachedNormals()` for tests) and counts
    the outcomes (`NormalCacheStatistics`: begins, kept, resets, over_cap, and
    entries and bytes read live), summed by `Slam::normalCacheStatistics()`.
    `bench_slam` prints a `normal cache:` line only for a run that localized (a
    localization start or any `--switch`); the aligner's workspaces are not in
    it.
    - Audit. Every writer of a `VoxelHashMap` bumps the version when a search
      could answer differently: `addScan` (only when it inserted; a full voxel
      inserts nothing), `prune` (only when a voxel was erased), `clear` (only
      when non-empty), `setNumAdjacentVoxelSearch` (only when the value
      changes); `freeze`, `unfreeze` and the lazy `getPointCloudRepresentation`
      rebuild change no search. The writers in the code are the pipeline
      (`insertAndPublish`, `prune`, `reset`), `LocalizationMap` (build, then
      freeze; `unfreeze` on the switch to mapping, then the pipeline writes),
      `ScanSequenceRegistration` (`addScan` after its `Align`) and `main.cc`
      (the radius, before the first scan); every one goes through those
      methods. Search order depends only on content: ties go to the lowest
      shift index (home voxel first, then `voxel_shifts_` order) and then to the
      insertion order inside the voxel's chunk; neither the hash table's layout
      (a rehash or `reserve` moves buckets, `find` is by key), the pool offsets
      nor recycled chunks (a recycled voxel starts at count 0) enter. Users of
      `IcpWorkspace`: `PointToPlaneRegistration` and `ImuRegistration` (Slam,
      one workspace each), `PointToPointRegistration` (begins, uses no normals),
      `ScanSequenceRegistration` (registration and `fit_`, separate
      workspaces; its map grows after every step, so they reset each step),
      `LoopCloser` (through it), `measureFit`, `InitialAligner` (coarse, fine
      and `fit_`: three workspaces, the candidates of one alignment share the
      fine and the coarse cache; the maps are frozen). None mutates a map
      between two `begin()` calls without a version change. The one gap is
      theoretical: `addScan` that throws `bad_alloc` half-way would have
      inserted points without a bump (the process is lost anyway); not
      changed. A pointer alone is not enough (a new map at the address of a
      destroyed one), hence the version: tested with an
      `std::optional<VoxelHashMap>` emplaced twice at one address.
    - Bitwise neutrality, `cmp` on stdout (times normalised), `--tum` and
      `--trajectory`, dev container aarch64 GCC 16: mapping `mslam.jsonc` and
      `mslam_pose_graph.jsonc` on `living_room_garden` at 1 and 4 threads and
      `register_scans` (`a`, `b`, `c`) against `build/baseline/`, all equal;
      self-localization of `living_room_garden` with both configs at `--threads`
      1, 4 and 0, the `--switch 800=localization,1000=mapping,1060=localization`
      run with both configs at 1 and 4, the `full-house-fast` run against
      `full-house_pg.ply` (Lost at 1001, 209 Lost scans) at 1 and 4 threads and
      seven `bench_align` runs (one to three candidates, `--repeats`, two
      `--grid` runs) against `build/pre-step7/`, all equal. Also with the cap at
      2^12 (222 clears in the localization run), all equal.
    - Tests (12 new, `test_normal_estimator` and `test_registration`): kept for
      the same map and version (also frozen, also an `addScan` that inserts
      nothing); dropped on an insert, a prune that erases, a radius change,
      another map with equal content, a map without a version, a new map at the
      same address, above the cap (and kept at the cap); `reset()` still drops;
      a frozen-map sequence with a kept cache equals a fresh workspace per scan
      bit for bit, constraints over several rounds and `Align` poses, at 1 and 4
      threads. `ctest --preset gcc` 762 tests, 36.9 s; `ctest --preset
      gcc-integration` 6 tests, 74.3 s (all pass).
    - Time, minima of 3 interleaved runs, `bench_slam` (total / register /
      normals ms), localization old -> new, against the mapping run of the
      baseline binary: `living_room_garden` `mslam.jsonc` 1 thread 1958 / 1539 /
      793 -> 1215 / 797 / 90 (odometry mapping 1769 / 1403 / 713); 4 threads
      1023 / 607 / 248 -> 825 / 404 / 57 (mapping 965 / 563 / 230);
      `mslam_pose_graph.jsonc` 1 thread 1923 / 1508 / 786 -> 1202 / 788 / 89
      (mapping 2468, back end included); 4 threads 1018 / 611 / 251 -> 823 /
      405 / 55 (mapping 1675). `full-house-fast` against `full-house_pg.ply`,
      `mslam.jsonc` 1 thread 1972 / 1406 / 682 -> 1312 / 768 / 82 (odometry
      mapping 2616 / 2070 / 1081); 4 threads 1121 / 571 / 219 -> 932 / 392 / 59
      (mapping 1433 / 862 / 350). Per scan (all scans of the recording) at 1
      thread: 1.73 -> 1.08 ms against odometry's 1.57 on `living_room_garden`,
      1.05 -> 0.70 against 1.39 on `full-house-fast`; at 4 threads 0.91 -> 0.73
      against 0.86 and 0.60 -> 0.50 against 0.76. The acceptance (localization
      no slower than odometry per scan, lower once Step 7 lands) holds at both
      thread counts. What is left of `normals` is the sequential slot
      resolution (a hash lookup per correspondence and round); search is now the
      largest part (513 of 797 ms at 1 thread). Mapping runs are unchanged
      within the noise of this host (1797 against 1769 ms at 1 thread, 1011
      against 965 at 4: one pair of runs; the pose-graph pairs differ by 0.1 %).
    - Cache. Entries at the end of a localization run: `living_room_garden`
      84633 (of 89492 fine-map points), `full-house-fast` 78549, `full-house`
      108630, `outside` 126304, `outdside2` 131089, `living-room-v2` 68755;
      one reset (the first `begin`), no cap clear. Memory 9.44 MB held (the
      capacity, 18.87 MB for `outdside2`). A mapping run keeps the cache
      almost never: `living_room_garden` 7 of 1119 `begin`s (the scans that
      inserted nothing), `full-house-fast` odometry 24 of 1872, with 1647 to
      2333 entries (0.29 MB) at the end. The switch run: 269 of 1119 kept.
    - Cap. An entry measures 72 to 95 bytes: 32 for the normal
      (`optional<Vector3d>`), 20 per robin_map bucket (checked with a counting
      allocator), 2 to 4 buckets per entry by the load factor; `memoryBytes()`
      agrees with the heap within 5 % (`mallinfo2` over 50k to 520k entries).
      The vector and the table grow in powers of two: full at 2^18 entries they
      hold 19 MB, one registration over the cap takes them to 38 MB, which is
      the peak of one workspace. 2^19 would peak at 75 MB. An entry is a map
      point, so only maps of 260k points or more visited in full can reach the
      cap (the 500k-point `neighboorhood_pg.ply` could: it drops the cache
      every 260k new entries and recomputes, as before; not run to the end, it
      never initializes from its start: the sensor moves in the init window).
      The aligner's three workspaces have a cache each, bounded the same way
      and not counted by the `normal cache:` line.
- [x] **Step 8, ground truth and references** (done 2026-12-14, result below).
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
  - **Result (2026-12-14).** No C++ changed, so the `bench_slam` /
    `register_scans` references hold by construction (the binaries are the
    ones of `3cbbfee`; not re-compared). `cmake --build --preset build-gcc`
    had nothing to rebuild and left no formatting diff. `ctest --preset gcc`:
    762 of 762 passed, 34.1 s; `ctest --preset gcc-integration`: 6 of 6
    suites passed, 72.7 s; `cd simulator && uv run pytest`: 100 passed (87 +
    13 new), 15.9 s. Dev container aarch64, GCC 16, 11 hardware threads.
    - Tools (host, Python): `msim gt-to-tum gt.csv -o out.tum [--frame
      world|first]` (new `msim/tum.py`: the stamp is formatted from integer
      ns, `1000.047995000`, never through a double; header `# deskew =
      translation`, frame, source) and `msim compare` reading a CSV or a TUM
      (by content; TUM offset 0, CSV 47.995 ms: `ScanRecord::stamp_ns` and the
      gt-log are both the scan's last point, checked against
      `ImuScanSynchronizer::scanEndTimestamp`: the first TUM stamp of a run is
      the gt-log's first, `1000.047995000`), `--frame first|world`,
      `--frame-of other_gt.csv`, the count of estimate rows without a match
      and the rows before initialization apart (a localization TUM repeats the
      accepted pose in the init window: found as the leading identical rows or
      `--after-init N`; a mapping TUM: `# seed rows = N`). Tests:
      `simulator/tests/test_truth_tum.py`. Driver:
      `test/localization_truth.py` (`--check`, `--perturbed`, `--record`;
      about 27 s without the grid, 65 s with it). Documented in
      `simulator/readme.md`.
    - Setup: `two_rooms` scene, measured pattern, default noise (none),
      `msim serve --headless --unpaced --no-wait-for-clients --gt-log
      --record --exit-when-done` (re-recording gives files byte-identical to
      those of Step 0b). Truth map: `msim gt-to-tum loop_gt.csv --frame world`,
      then `dense_cloud -c test/integration/mslam_sim.jsonc -t loop_gt_world.tum
      -o loop_gt_map.ply --voxel 0.05 two_rooms_loop.pbscan`: 829 of 829
      scans, 828 translated, 1 rotation-only, 7958400 read, 131954 kept,
      2.1 MB, 0.4 s, no mode warning.
    - **Map checks.** Loaded by `bench_slam --map`: 130705 points kept in
      34062 voxels of 0.1 m, no floor-normal warning (and no provenance
      comments to compare: `dense_cloud` writes none). Bounding box x -3.9 to
      9.9, y -2.901 to 2.9, z 0 to 2.8: the scene's inner faces (centre lines
      -4 to 10 and +-3, 0.1 m inside; wall height 2.8; floor at z = 0). Plane
      thickness (`test/plane_thickness.py`, 0.1 m radius, 13167 planar
      patches) median 0.02 mm, p90 0.07 mm (AGENTS.md: 0.04 / 0.07 mm for
      truth plus translation deskew on this scene). The SLAM map of the loop
      (`bench_slam mslam_sim_pose_graph.jsonc --save-map`, 61 keyframes, 25 of
      25 loops accepted, 118927 points): 0.11 mm median, 0.24 mm p90.
    - **Finding: the integration configs reject this start.** With
      `min_intensity` 50 (tuned on real recordings) the window of
      `two_rooms_relocalize` keeps too few floor and ceiling returns: the
      aligner ends `degenerate`, translation information 0.0252 against the
      0.03 gate (matched 98.0 %, RMS 12.2 mm), in the truth map with both
      `mslam.jsonc` and `mslam_pose_graph.jsonc` (3 windows, then
      `waiting_for_pose`, no TUM row). The information falls with the
      threshold, truth map built with each value: 0.27 at 0, 0.28 at 20, 0.19
      at 35, 0.025 at 50. A threshold of 0 against a map built with 50 ends
      `low_matched_fraction` (86.7 %): the map and the run must use the same
      value (the loader warns). The SLAM-built map of the loop with 50
      (`loop_pg.ply`, Step 0b) accepts it (information 0.054). Step 0b
      measured this start with raw windows, not preprocessed ones, so it did
      not see it. The runs below use `test/integration/mslam_sim.jsonc` and
      `mslam_sim_pose_graph.jsonc` (the integration configs with
      `min_intensity` 0, new), the maps built with the same value. Real
      recordings are unaffected (0.19 to 0.24 at 50), but the gate is a
      property of the scene's horizontal surfaces: a room with an empty ceiling
      and floor seen at grazing angles can fail it. Not changed here.
    - **Runs** (`test/localization_truth.py`; position mm and rotation mrad
      over the rows after the init window, against the truth of the run;
      `--frame world` for (a) and (d), `--frame-of loop_gt.csv` for (c),
      `--frame first` for (e); init = the error of the accepted pose, rows 0 to
      9 repeat it; every run accepted at scan 10, confirmed at 11, 0 Lost, 0
      estimate rows without a match):

      | run | rows | init | mean | rms | max | final | rot mean | rot max |
      | --- | --- | --- | --- | --- | --- | --- | --- | --- |
      | (a) relocalize in the truth map, true start (-1.0 -1.5 1.2, 75 deg) | 799 | 0.10 | 0.47 | 0.74 | 7.90 | 0.14 | 0.08 | 0.98 |
      | (c) the same in the SLAM map of the loop, start (1.5 -1.5 0), 75 deg | 799 | 0.21 | 0.85 | 1.10 | 6.86 | 0.58 | 0.14 | 1.18 |
      | (d) the loop in the truth map, start (-2.5 0 1.2), heading 0 | 819 | 0.08 | 0.28 | 0.37 | 2.25 | 0.22 | 0.06 | 0.31 |
      | (e) mapping the loop, `mslam.jsonc` (odometry), rows after the 10 seeds | 819 | - | 2.32 | 3.52 | 22.93 | 0.62 | 0.45 | 2.95 |
      | (e) `mslam_pose_graph.jsonc` | 819 | - | 4.26 | 5.12 | 22.69 | 0.62 | 0.95 | 4.63 |
      | (e) `mslam_sim.jsonc` (odometry, `min_intensity` 0) | 819 | - | 0.67 | 1.06 | 13.83 | 0.31 | 0.09 | 0.70 |
      | (e) `mslam_sim_pose_graph.jsonc` | 819 | - | 0.75 | 1.12 | 13.47 | 0.30 | 0.10 | 0.70 |

      (a), (c) and (d) with `mslam_sim_pose_graph.jsonc` give the same figures
      as with `mslam_sim.jsonc` (the strategy does nothing in localization;
      the TUMs differ only in their header). (a) at `--threads 4` is
      byte-identical to the 1-thread TUM. The mapping figures of (e) with
      `mslam.jsonc` reproduce AGENTS.md's (mean 2.3 mm, max 22.9 mm).
      - The map's own error is (c) minus (a): the mean goes from 0.47 to 0.85
        mm, the median from 0.30 to 0.68, p90 from 1.01 to 1.59, p99 from 2.51
        to 3.70 mm; rotation mean 0.08 to 0.14 mrad. Its maximum is not the
        same scan: 6.86 mm at row 545 in room B, against the start-up
        transient of (a) (below), which is 4.25 mm in (c).
      - The worst row of (a), 7.90 mm, is row 14, the fifth tracked scan, with
        the sensor still (ground-truth speed 0; z 1.2079 m, rotation 0.88
        mrad): a start-up transient of the IMU factor and the preintegration.
        The next rows are 4.2, 1.1 and 2.6 mm; the p99 of the run is 2.5 mm.
        Not investigated further.
      - Localizing in the truth map is 0.47 mm on average against 0.67 mm for
        mapping with the same preprocessing (`mslam_sim.jsonc`), and 4.9 times
        tighter than mapping with the integration config (2.32 mm; the two
        configs differ only in `min_intensity`). `mslam_pose_graph.jsonc`
        maps worse than odometry against the truth (4.26 against 2.32 mm,
        rotation mean 0.95 against 0.45 mrad) while the sim configuration
        shows no such gap (0.75 against 0.67 mm): not investigated.
    - **Perturbed hints** (run (a), `mslam_sim.jsonc`, `--perturbed`, 18
      hints in the world frame, default window 0.5 m / 15 deg): position only,
      0.10 m towards 45 deg, 0.25 m towards 180 and 90 deg, 0.50 m towards 0,
      135 and 270 deg; heading only, +-5, +-10 and +-15 deg; combined, 0.10 m
      towards 90 deg and +5 deg, 0.25 m towards 45 deg and +10 deg, 0.25 m
      towards 225 deg and -10 deg, 0.50 m towards 0 deg and +15 deg, 0.50 m
      towards 180 deg and -15 deg, 0.50 m towards 90 deg and -15 deg. All 18
      accepted at scan 10 with the same init pose error, 0.0985 mm and 0.047
      mrad, and the same tracking error (mean 0.466 mm, max 7.90 mm, rot mean
      0.079 mrad, max 0.98) as the true hint. The TUMs are not byte-identical
      (the aligner starts elsewhere), but their poses differ by at most 0.24
      um from the true-hint run, so the tracking does not depend on the hint.
      Beyond the window (by hand, the same run, one hint each): accepted at
      0.75 m (x), 1.0 m (x, and y), +20 deg and +30 deg, with the same fit
      (3.68 mm RMS, 99.9 %); rejected, `low_matched_fraction` and then
      `waiting_for_pose` after the 3 windows, at 1.5 m (x; 74.3 %), +62 deg
      (49.1 %) and +180 deg (90.8 %, 15.4 mm). So on this scene the basin is
      wider than the 0.5 m / 15 deg contract, and the gate rejects what
      Step 0b measured it to reject.
    - **Bound** (Acceptance): run (a), after the init window, with the truth
      map and the true or any perturbed hint inside the window: accepted at
      scan 10 with no Lost scan and every scan matched; init pose error at most
      1 mm (measured 0.10); mean position error at most 1.5 mm (0.47; 3 times);
      max position error at most 12 mm (7.90; 1.5 times, the start-up
      transient, which is the figure that moves with the compiler and CPU);
      mean rotation error at most 0.3 mrad (0.08; about 4 times). The mean and
      the init error have the large margins because they are what a regression
      in the registration or the frame would move first; the maximum is a
      single scan. For scale, the same bound's figures for mapping on this
      scene are 2.3 mm and 22.9 mm (mean, max): a localization that is no
      better than mapping has lost its map. This bounds the noise-free
      simulator only: no range, intensity or IMU noise, a box world, a map
      built from the exact poses; the real-data check is the cross-session
      pairs of Step 4e, which have no truth. `test/localization_truth.py
      --check` exits 1 outside it (checked with a tightened maximum).
    - Not done: the grid is on one scene with one start; no noise (`--range-noise`,
      `--imu-*`) was tried; (b) used only `mslam_sim.jsonc`; (e) is one
      trajectory.
- [x] **Step 9, docs.** (done 2026-12-14)
  - readme: the strategy table, and a Localization section (making a map, the
    origin, the command line, the states, the REQ-005 exemption, the `GetMap`
    limit, the limits).
  - `docs/arch.md`: the frames, and the rule that the frozen map is never
    written.
  - `AGENTS.md` references and `client/README.md`.
  - A localization requirement in `requirements.md`, worded with the owner:
    MSLAM-REQ-010 (2026-12-14, the owner chose the functional wording: a
    frozen map, an aligned start that refuses an ambiguous or
    under-constrained view, the pose in the map frame with a tracking state,
    the runtime switch and a new start pose over gRPC; no accuracy or deadline
    clause), and a "Known gaps" line (accuracy checked only against the
    noise-free simulator; a Lost pose needs `SetPose`).
  - **Result (2026-12-14).** Documentation only, no code changed.
    - `readme.md`: "Mode (localization, in progress)" is now "Mode
      (`slam.mode`)" with the mode x strategy table (map written, pose frame,
      published, loop closure), the validation, the key table (Lost / recover
      marked untuned, the one measured Lost case named) and the example; a new
      top-level "Localization" section (making a map with a tested `bench_slam`
      and a live `mslam` sequence, the origin and map frame, the command line and
      the tools, the states and reason codes, switching at runtime, the
      MSLAM-REQ-005 exemption, the `GetMap` limit, accuracy, limits); the stale
      cross-references ("a later step", "will pass", "Step 4d part 1") fixed.
      `docs/arch.md`: a "Frames" subsection (which frame `Slam`, the map and the
      TUM rows are in per mode and strategy, what `resetTo`, `changeFrame` and a
      switch do), "The frozen map is never written" (freeze, `contentVersion()`,
      the normal cache, `releaseForMapping()`, the tests that enforce it), the
      class model gained `Localizer`, `IInitialAligner`, `LocalizationMap` and the
      new `Slam` / `SlamPipeline` methods, the stale "Step 4e is not in this part"
      removed. `AGENTS.md`: a Localization bullet (files, tests, tools, rules to
      keep, references) and the test counts. `client/README.md`: an end-to-end
      walk-through and the known limit below.
    - Re-measured 2026-12-14 (dev container aarch64, GCC 16, `--threads 1`,
      minimum of 3 interleaved runs): `living_room_garden` in its own pose-graph
      map: pose `0.043895746 -0.000513901 0.001767714`, accepted at scan 10,
      confirmed at 11, 1119 tracked, 0 Lost, alignment 32 ms, normal cache 1118
      of 1119 kept, total 1129.4 ms (odometry mapping 1683.8, pose-graph mapping
      2310.6 in the same rounds); `--switch 800=localization,1000=mapping` with
      the pose graph: frozen map 87772 points in 3.3 ms, pose step 2.697 mm /
      3.068 mrad then 0, final pose `0.043819816 -0.001097408 0.000904783`; TUM
      files byte-identical at 1, 4 and 0 threads (localization) and 1 and 4
      (switch). `ctest --preset gcc` 762 of 762, 34.1 s; `ctest --preset
      gcc-integration` 6 of 6, 73.3 s. `test/localization_truth.py --check`
      reproduces Step 8 (inside the bound). The live path was driven in the
      container: `mslam --save-map` (143749 points), `mslam --map`, then
      `set_pose.py`, `set_mode.py` against it; 133 client tests pass.
    - Doc/code mismatches found: (1) in a mapping start `SlamPipeline` publishes
      no `SlamStatus.localization` until the first `SetMode` / `SetPose` request
      or a switch (the constructor calls `publishStatus()` only for a
      localization start, `SlamPipeline.cc:137`), so the viewer's Mode buttons
      and Set pose folder stay hidden in a mapping session until
      `tools/set_mode.py mapping` is run once (found by the coordinator's live
      demo). Fixed on 2026-12-14: the constructor's mapping branch now calls
      `publishStatus()` too (the cause was that only the localization branch
      did). (2) The readme said the
      client was a later step, the pipeline's own start "will pass" the
      preprocessed window, and arch.md that Step 4e was not in its part: all
      stale, rewritten to the code. (3) `GetMap`'s client-side failure is given as
      about 300,000 points in the readme and about 250k in AGENTS.md (4 MiB over
      13 to 17 bytes a point); the readme's figure is kept, not re-measured.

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
- Simulator error within a bound set by the first measurement (Step 8):
  `test/localization_truth.py --check`, run (a), the truth map and the true
  start: accepted at scan 10, no Lost scan, init pose error <= 1 mm, tracked
  rows mean <= 1.5 mm and max <= 12 mm, mean rotation <= 0.3 mrad (measured
  0.10, 0.47, 7.90 mm and 0.08 mrad). Noise-free simulator only.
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
  Step 5 left them as they are on purpose (a client that polls them before the
  loop is up gets OK and nothing happens); the new `SetPose` and `SetMode` return
  UNAVAILABLE in that case.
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
