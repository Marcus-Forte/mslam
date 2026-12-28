# mslam architecture

The main runtime structure: the estimator (`Slam`), the per-scan sequence
(`SlamPipeline`), the live loop (`SlamRunner`), the map (`IMap`) and the gRPC
endpoint (`SlamServer`). Then one section per subject: scan data flow, time,
deskew, IMU fusion, trust, threads, pose graph, trajectory export, saved runs,
localization, switching.

At a high level:
- `Slam` is the state estimator: `Predict` (IMU dead reckoning) and `Update`
  (scan-to-map registration). It does no I/O and owns no threads.
- `SlamPipeline` is the synchronous per-scan sequence: predict with the IMU
  samples of the scan's window (paired by timestamp, `ImuScanSynchronizer`),
  preprocess the scan, `Slam::Update`, insert into the map(s) and
  publish to an `ISlamOutput`. The live loop and the offline benchmark
  (`bench_slam`) both call it, so they run the same code.
- `SlamRunner` is the live loop: it pulls scans and IMU samples from the
  sensors (`SensorInput`) and feeds the pipeline. It implements `ISlamControl`;
  start / stop / reset requests may come from any thread and are applied by the
  loop thread between two scans. Stopping is a flag passed to `run()`;
  `src/main.cc` owns the signal handlers. In remote mode `src/main.cc` asks the
  sensor server for an IMU queue of 1000 (the depth of `SensorInput`'s IMU
  buffer, `SensorInputOptions::max_queued_imus`; about 5 s at 200 Hz, so a link
  stall shorter than that costs no IMU sample) and a scan queue of 5
  (`k_remote_scan_queue`; `SensorInput` itself keeps only the newest scan,
  `max_queued_scans` 1, and the comment in `main.cc` says a deeper queue is
  discarded on arrival, which disagrees with the 5: an open point).
- `SlamServer` implements `ISlamOutput` (the pipeline publishes pose, scan and
  map increment to it) and forwards the control RPCs to an `ISlamControl`.
  Neither the pipeline nor the runner depend on the server. Its two resumable
  streams are classes of their own, each with its data, lock and epoch:
  `MapStream` and `KeyframeStream`.
- `CameraRelay` (config `camera`, remote sensor server only) is an
  `msensor::ICamera` over msensor's `RemoteCameraClient`, outside the SLAM
  layers: `SlamServer` serves it with msensor's `CameraServiceImpl` on the same
  port and reads its `ICameraStatus` for `GetStatus`. It has its own reader
  thread and connection, one subscription whatever the number of viewers. The
  SLAM thread takes nothing from it, unless the run can be saved (`--save-run` or
  `runs_folder`): then `SlamRunner` polls a subscription of its own for the images
  of the keyframes ("Saved runs").
- In localization (`slam.mode`, readme "Localization") the pipeline also owns a
  `Localizer`: a state machine with no I/O that holds a `LocalizationMap` (the
  loaded map, frozen) and an `IInitialAligner`, and decides when the estimator may
  run. Mapping with either strategy never creates it; see "Localization" and
  "Switching modes" below.
- With the pose-graph strategy the pipeline owns a `PoseGraphPublisher`: the back
  end (`PoseGraphBackend`), the correction it gives to everything published, and
  the record of what the output already has. See "Pose-graph strategy".
- The library `slam_run` saves a run as one folder: `RunWriter` writes the files,
  `RunSaver` has them written on a thread of its own, also while the run goes on,
  `RequestedSaves` makes the folders of the saves clients ask for, and
  `RunFolder.hh` reads them back. See "Saved runs".
- `VoxelHashMap` is the `IMap` implementation. Its points live in one contiguous
  pool, one fixed-size chunk per voxel, behind a `tsl::robin_map`. Beside each
  point it keeps the surface normal there, once a registration has computed one.
  See "Surface normals".
- Registration: `PointToPlaneRegistration` registers a scan from a first guess;
  `ImuRegistration` also takes the previous state and the preintegrated IMU data
  and solves for both states. Each owns an `IcpWorkspace` (configuration,
  correspondence search, normals, constraint buffers), which also holds the loop
  over the ICP rounds that they share. `slam.registration_metric` selects what
  a correspondence constrains: the distance to the map point's plane (default)
  or, for `point_to_point`, to the point itself, written as three plane
  constraints whose normals are the coordinate axes, so the cost model and the
  solvers are the same.
- `SE3Manifold` (`SE3Manifold.hh`) is the pose manifold the registrations hand
  to moptim: 12 doubles `[R | t]` (the 3x4 matrix, column-major), a 6-vector
  tangent `[rho, omega]`, `plus(T, delta) = se3Exp(delta) * T`. The optimizer
  variable is the pose itself (the full state for `ImuRegistration`, through a
  product manifold with a Euclidean block for velocity and biases).
- `Point3PlaneDistance` is the point-to-plane model with a scalar residual and
  the jacobian with respect to the left increment at zero (`-n`, `-(q x n)`);
  both registrations use it through `moptim::AnalyticalCost`. Its inputs are
  source points already moved by the pose of the current round, which the
  model is told as `source_pose`.

```mermaid
classDiagram
direction LR

class SlamRunner {
	live loop
}
class SensorInput {
	queues of the sensor callbacks
}
class SlamPipeline {
	per-scan sequence
}
class ImuScanSynchronizer {
	IMU samples of a scan, by timestamp
}
class Preprocessor {
	deskew and voxel filter
}
class TrustMonitor {
	log and warning
}
class Slam {
	estimator: Predict, Update
}
class ImuRegistration {
	pose, velocity and biases
}
class PointToPlaneRegistration {
	pose only
}
class IcpWorkspace {
	ICP rounds, constraints
}
class IMap {
	<<interface>>
}
class VoxelHashMap
class PoseGraphPublisher {
	correction, map re-sends
}
class PoseGraphBackend {
	keyframes, loops, optimizer
}
class KeyframeImages {
	one camera frame per keyframe
}
class RunWriter {
	a run as one folder
}
class RunSaver
class RequestedSaves {
	saves clients ask for
}
class IRunSaving {
	<<interface>>
}
class Localizer {
	state machine
}
class LocalizationMap {
	frozen fine and coarse map
}
class IInitialAligner {
	<<interface>>
}
class InitialAligner
class ISlamOutput {
	<<interface>>
}
class ISlamControl {
	<<interface>>
}
class SlamServer {
	gRPC
}
class MapStream
class KeyframeStream
class CameraRelay

SlamRunner *-- SensorInput
SlamRunner --> SlamPipeline : feeds
ISlamControl <|.. SlamRunner
SlamRunner ..> RunSaver : save point, between two scans
SlamPipeline *-- ImuScanSynchronizer
SlamPipeline *-- Preprocessor
SlamPipeline *-- TrustMonitor
SlamPipeline --> Slam : Predict / Update
SlamPipeline --> IMap : inserts scans (mapping only)
SlamPipeline o-- PoseGraphPublisher : pose_graph only
SlamPipeline o-- Localizer : localization only
SlamPipeline *-- KeyframeImages
RunSaver ..> SlamPipeline : copies the run
RunSaver --> RunWriter : on its own thread
IRunSaving <|.. RequestedSaves
RequestedSaves *-- RunSaver
SlamPipeline --> ISlamOutput : publishes
PoseGraphPublisher *-- PoseGraphBackend
PoseGraphPublisher --> ISlamOutput : keyframes, map re-sends
Slam --> IMap : registers against
Slam *-- ImuRegistration
Slam *-- PointToPlaneRegistration
ImuRegistration *-- IcpWorkspace
PointToPlaneRegistration *-- IcpWorkspace
IMap <|.. VoxelHashMap
Localizer *-- LocalizationMap
Localizer --> IInitialAligner : first alignment
IInitialAligner <|.. InitialAligner
LocalizationMap *-- VoxelHashMap
ISlamOutput <|.. SlamServer
SlamServer --> ISlamControl : control RPCs
SlamServer --> IRunSaving : SaveRun, GetStatus
SlamServer *-- MapStream
SlamServer *-- KeyframeStream
SlamServer --> CameraRelay : serves its frames
```

## Scan data flow

The path of one scan from the sensors to the map, and the loops back into
localization. Solid edges run on the SLAM thread for every scan; dotted edges
exist only with `slam.strategy` `pose_graph`.

```mermaid
flowchart LR
  LID[LiDAR scans] --> SI
  IMU[IMU samples] --> SI
  SI["SensorInput (SlamRunner)<br/>newest scan, IMU queue 1000"]
  SI -- every IMU sample --> SYNC
  SI -- "scan, held until imuCovers or 50 ms" --> SYNC
  SYNC["ImuScanSynchronizer<br/>samples ≤ t_end + split at t_end"]
  SYNC -- "first 10 scans: near-center filter, identity pose" --> MAP
  SYNC -- IMU window --> PRED["Slam::Predict<br/>dead reckoning + preintegration"]
  SYNC -- "scan + same window" --> PRE["Preprocessor<br/>deskew → voxel filter"]
  PRED -- "state at t_end: R^T v, gyro bias" --> PRE
  PRE -- filtered scan --> REG["Slam::Update<br/>ImuRegistration / PointToPlane"]
  PRED -- "prior + preintegrated IMU" --> REG
  MAP[("VoxelHashMap<br/>odom frame")] -- "1-NN + normals" --> REG
  REG -- "pose, v, biases (next interval)" --> PRED
  REG -- T_odom_scan --> INS["transform → addScan → prune"]
  INS --> MAP
  INS -. pose_graph only .-> BE["PoseGraphBackend<br/>keyframes, loops, optimizer"]
  BE -. "T_map_odom (output side only)" .-> OUT
  REG -- pose --> OUT["ISlamOutput / SlamServer"]
  INS -- "scan, map increment" --> OUT
```

- **Intake.** `SlamRunner` passes every IMU sample to `SlamPipeline::pushImu`
  and holds a scan until the IMU covers its `t_end` (or `kMaxImuWait`
  expires), then calls `processSyncedScan`. `bench_slam` and the integration
  tests drive the same two calls. See "Time convention".
- **Seed scans.** The first `SlamPipeline::kInitScans` (10) scans are only
  range-filtered and inserted at the identity pose (`initScan`); they are not
  deskewed or registered. With `pose_graph` they form keyframe 0.
- **Predict.** The scan's IMU window, plus the sample split at `t_end`, is
  integrated by `Slam::Predict` (`processImu`), so the state sits at `t_end`
  when the scan is processed.
- **Predict → deskew.** In translation mode `makeDeskewMotion()` takes the
  gyro bias and `R^T v` from that predicted state; the deskew uses the same IMU
  window. See "Deskew".
- **Map → registration.** `Slam::Update` registers the filtered scan against
  the map in the odom frame (correspondence search and normals), starting from
  the predicted prior, with the preintegration factor or dead reckoning. See
  "IMU fusion modes".
- **Registration → predict.** The registered pose, velocity and biases are the
  starting state of the next IMU interval; only the preintegrator restarts at
  the scan.
- **Registration → map.** The scan is moved by `T_odom_scan`, inserted
  (`IMap::addScan`), and the map is pruned around the new pose
  (`insertAndPublish`, `pruneMap`).
- **Output.** The pose (after every IMU sample and after the update), the
  transformed scan and the map increment go to `ISlamOutput`.
- **Back end (`pose_graph`).** It receives the scan in the odom frame and
  publishes `T_map_odom`, which the pipeline applies to what it outputs; the
  published map increment is the voxels the scan added to the open keyframe
  (`onScan`), not the registration map's increment. It never feeds back into
  the front end: `Slam` and the registration map stay in the odom frame. See
  "Pose-graph strategy".

## Time convention

One timeline, the sensors' nanosecond clock; every scan is registered at its
last point's time.

- **Scan window.** A scan covers `[t0, t_end]`: `t0 = scan.header.timestamp` is
  the first point (the first packet), and
  `t_end = t0 + (N - 1) / preprocessor.points_per_second` the last. This is the
  rule `deskewInto` uses for the point times.
- **Deskew reference.** Both deskew modes express the points in the sensor
  frame at `t_end` (the last point is unchanged, the first is moved the most).
  Two modes, see "Deskew" below.
- **Which IMU samples belong to a scan.** Those with `timestamp <= t_end`, not
  yet used by an earlier scan, taken by timestamp and not by arrival
  (`ImuScanSynchronizer`; LiDAR and IMU are separate streams). Later samples
  wait for the next scan. The deskew gets the same samples.
- **Where the state time sits.** On `t_end` when `Slam::Update` runs. When
  `t_end` falls between two samples the interval is split: the synchroniser
  returns a copy of the later sample stamped `t_end`, which `SlamPipeline`
  feeds first (integrating `[last sample, t_end]`); the real sample then
  integrates `[t_end, sample]`. So every IMU interval is integrated exactly
  once, and the IMU clock in `Slam` is not touched at a scan (the IMU path of
  `Slam::Update` only restarts the preintegrator). The clock is re-seeded, and
  the interval skipped, at start-up, after a backwards step or a gap over 1 s,
  after the init scans and after a LiDAR-only registration
  (`ResetImuPreintegration`: the velocity is dropped there on purpose). An
  interval longer than 1 s is not split: scans inside an IMU outage get no IMU
  data and register LiDAR-only.
- **Waiting.** `SlamRunner` feeds every IMU sample to `pushImu` as it arrives
  and holds a scan until `imuCovers(scan)` (the newest IMU timestamp reached
  `t_end`), for at most `kMaxImuWait` (`SlamRunner.hh`; 50 ms: about one
  scan period, ten IMU periods). On expiry it logs a warning, counts it and processes the
  scan with what has arrived. Scans are never reordered; the sensor input keeps
  one waiting scan, replacing it counts a dropped scan (logged). `bench_slam`
  holds a scan until coverage arrives or the recording ends.
- **No IMU (`with_imu` false).** Samples are ignored, every scan is covered
  and registers LiDAR-only. **No `points_per_second`.** There is no `t_end`, so
  a scan is always covered and takes every queued sample (the old arrival
  grouping, no split); deskew is off in that mode anyway.
- `Slam::registrationStats()` counts the scans registered through the IMU path
  versus LiDAR-only, and the mean size of the first registration round's pose
  increment (how wrong the IMU-predicted prior was); `bench_slam` prints it.

## Deskew

`preprocessor.deskew` (with `points_per_second` and the IMU) removes what the
sensor's own motion did to the points of one scan, which are taken over
48 ms: point i is expressed in the sensor frame at the scan's last point
(`t_end`). The point times come from the index, `i / points_per_second`; the
points carry none. There are two modes. A config file gets the second one
unless its `preprocessor.deskew_translation` says `false`: the key is on when
absent and `deskew`, `points_per_second` > 0 and `imu` allow it (so a config
without an IMU still loads, with the rotation-only mode), an explicit `true`
without them is an error, and the default of a hand-built
`PreprocessorParameters` (`config/Configuration.hh`, the unit tests) stays off.

- **Rotation only (`preprocessor.deskew_translation` off).** Each
  point is rotated by the gyro's integral between its time and `t_end`
  (`deskewInto`). The translation the sensor made in that time,
  `v (t_end - t_i)` (53 mm for the first point at 1.1 m/s), stays in the
  points, so a pose's translation lags its rotation by about half a scan. The
  gyro is used as it is (no bias), the point times are doubles of nanoseconds,
  and the range test of the voxel filter runs on the rotated point. Unchanged
  since before the translation mode existed: its results are bit-identical.
- **Rotation and translation (`preprocessor.deskew_translation` on, the
  default of a config file).**
  `q_i = R_end^T R_i p_i - v_end tau_i`, with `tau_i = t_end - t_i`. It needs
  `deskew`, `points_per_second` and `imu` (`loadConfig()` refuses an explicit
  `true` without them, `validateDeskewTranslation`).
  - *Order.* `Preprocessor` selects first, on the raw points
    (`selectRawPoints`: not an exact (0, 0, 0), which is how the driver writes a
    miss, and not closer than `min_distance_to_center`), then deskews only the
    selection (`deskewSelected`), then the voxel filter runs with its range test
    off (keep-first order and the intensity test on the representative as
    before). A translated miss would be a ghost point and the range of a
    translated point is not the sensor's.
  - *Times.* Integer nanosecond offsets from the first point,
    `llround(i * 1e9 / points_per_second)`; the scan end is the offset of the
    last point (`ScanTiming.hh`), so the IMU window and the deskew share
    `t_end`. IMU samples with offset in `[0, t_end]` are used (their
    stamp minus the scan's, a signed 64-bit difference: no doubles of epoch
    nanoseconds). The hold convention is the rotation-only one (each sample
    held forward over its interval, the first back to the scan start, the last
    forward to `t_end`; the split sample goes to `Slam::Predict`, not to the
    deskew).
  - *Motion* (`DeskewMotion`: `gyro_bias`, `velocity_end_body`, `translate`).
    `SlamPipeline::processScan` builds it from `slam_.state()` right before the
    preprocessor: after the scan's window and its split sample that state is
    the IMU prediction at `t_end`, in live and in replay. The gyro bias is the
    state's (subtracted from every sample, in the total rotation and in the
    sweep); the velocity is `R^T v` of the state, `R` from the state's Euler
    angles (the only use of that orientation: the deskew integrates its own
    SO(3)). `translate` is true only if the previous registered scan went
    through the IMU path (preintegration or dead reckoning); it is false for
    the first scan after the seed scans, after a reset, after a LiDAR-only scan
    (whose `ResetImuPreintegration` zeroes the velocity) and with the IMU off,
    and the scan is then deskewed by rotation only (bias still subtracted).
    `|v|` is limited to `kMaxDeskewSpeed` (20 m/s) and the clamps counted. A
    scan with no IMU sample in its window is used as it is.
  - *Counters* (`Preprocessor::Stats`, printed by `bench_slam` on its `deskew:`
    line, in the TUM header): scans translated, scans rotation-only because the
    velocity was not valid, velocity clamps, points selected and deskewed,
    scans without an IMU sample (both modes; the first one is logged at warning,
    the rest only counted).
  - The lever arm between the LiDAR and the IMU is ignored unless the config
    has `imu_extrinsic` ("Frames" below); then the samples are already in the
    LiDAR frame and the velocity is the LiDAR origin's.
- The mode is in the header of the TUM trajectory (`# deskew = translation` or
  `rotation-only` or `off`).

## Surface normals

Point-to-plane needs the direction of the surface at every matched map point. It is
computed from the 5 map points nearest to it (`NormalEstimator`), and kept in the
map (`IMap::storeNormal()`).

- **Computed once.** The first scan that matches a point has its normal computed,
  from the neighbours of that moment. It stays with the point until the point is
  pruned: later scans get it from `getClosestNeighbor()`, together with the point,
  and points that land nearby later do not change it. Computing it again whenever a
  neighbour changes is slower and not more accurate (measured against the
  simulator's ground truth: `docs/engineering_notes.md`, "Surface normals").
- **Not kept while incomplete.** With 3 or 4 neighbours in reach the normal is used
  and computed again the next time, until there are 5. With fewer there is none, and
  the match is left out.
- **The same in every map**: the registration map, a loop closure's, the frozen map
  of a localization, the map of `register_scans`.
- **Not a change of the map.** A stored normal changes neither a search nor
  `contentVersion()`, so a frozen map takes it as well.
- **Threads.** The normals a round is missing are computed in parallel, each into a
  slot of its own, then stored one after the other. Nothing may read the map while
  a normal is stored.

`map.ply` and `--save-map` files have the normals too, so a localization run
computes almost none. They are computed when the file is written, from the points in
the file, in a map filled the way the loader fills its own. Those of the
registration map would not fit: loop closures move the saved points, and the loader
keeps only some of them. The header names what they depend on (`map.resolution`,
`map.max_points_per_voxel`, `map.search_radius`, the number of neighbours), and the
loader takes them only if all of it equals the configuration (`mapNormalsFit()`). So
a localization gives the same poses with and without them, only sooner.

## IMU fusion modes

`slam.imu_fusion` (used when `imu` is on) selects how `Slam::Update` uses the
IMU. `Slam::Predict` is the same in both: it integrates every sample forward
into `state_` (dead reckoning) and feeds the `ImuPreintegrator`.

- **`preintegration_factor` (default, A).** `ImuRegistration` solves one joint
  problem over the new state (pose, velocity, gyro and accel bias) and the
  previous state's velocity and biases. Costs: point-to-plane scan residuals
  plus `ImuPreintegrationFactor` (weight 0.003) tying the two states to the
  preintegrated measurements. Velocity and biases are estimated, so a wrong
  bias is corrected by the scans.
- **`dead_reckoning` (B).** The dead-reckoned `state_` is only the initial
  guess of `PointToPlaneRegistration`, a pose-only (6-DOF) problem with the
  scan term alone: no IMU term, nothing constrains the IMU error beyond the
  prior. One pose does not observe velocity, so it is re-derived from the
  registered poses, `v = (p_k - p_{k-1}) / dt` with `dt` the preintegrated time
  (the dead-reckoned velocity on the first scan). The biases are carried over
  unchanged (zero: nothing estimates them).

Both restart only the preintegrator at a scan and keep the IMU clock running
(see "Time convention"): the interval across the scan boundary belongs to the
next scan. `ResetImuPreintegration()` is not used by B because it would zero
the velocity and re-seed the clock. A scan with no integrated IMU time
registers LiDAR-only in both modes. `bench_slam --imu-fusion` selects the mode
per run and `--trajectory` plus `test/plot_imu_fusion.py` compare two runs;
the first-round correction (how far the prior was from the registered pose) is
recorded for both.

## Trust in the pose

`ScanTrust` (`include/mslam/slam/registration/ScanTrust.hh`) says how tightly one
scan fixes the pose on the map. Both registrations compute it after the solve and
it changes nothing in it. The input is the last round's point-to-plane
constraints, moved to the final pose (`IcpWorkspace::informationAfter()`, the
constraints `lastFit()` evaluates; accumulated in constraint order, so it does not
depend on the thread count).

```
H         = J^T J                      6 x 6, a step of the sensor: [position, rotation]
sigma0^2  = chi2 / (m - rank H)        m constraints; about the final RMS^2
P         = sigma0^2 H^-1
sigma     = sqrt(largest eigenvalue of P's position block; of its rotation block)
structure = smallest eigenvalue of H's translation block / m; of its rotation block / m
```

- **Centred at the sensor.** The optimizer's step turns about the map's origin.
  200 m away from it (`neighboorhood`) that would put the rotation's uncertainty,
  times the distance, into the position. A step about the sensor does not.
- **A free direction is infinite.** On a floor alone x, y and yaw are free, in a
  corridor its axis. An eigenvalue of H at or below 1e-12 of the largest counts as
  zero, and the sigma of a block it touches is infinite. So are both when no
  redundancy is left (`m <= rank H`, no constraints included).
- **The scan only.** The IMU's part of the solve is left out, so a number means
  the same in every mode, and a scan that matched almost nothing says so instead
  of being covered by the IMU term.
- **What it does not say.** It is relative to the map, which is taken as exact,
  and optimistic: the residuals of neighbouring points are correlated (shared map
  normals, a map from the same sensor), so H is too large.
- **Structure** is dimensionless for the translation (at most 1/3) and in m^2 for
  the rotation: the definition of `InitialAlignment::translation_information` and
  `rotation_information`, with the same gates.

`SlamPipeline` hands every registered scan's `ScanTrust` (mapping: all but the
seeds; localization: Tracking only) to a `TrustMonitor`, which applies the
3-of-the-last-5 rule, logs, and counts for the run's summary in constant memory.
The result is a `PoseTrust` (two sigmas and the flag) and goes out through
`ISlamOutput::updateTrust()`, on the SLAM thread, as a `std::optional`: empty at a
reset and for every localized scan that does not end in Tracking. `SlamServer`
serves it as `SlamStatus.trust`. User guide: readme, "Trust in the pose".

Until 2026-12-23 there was a larger confidence subsystem: shares and consistency
per residual group, covariances, windows. The owner found it too convoluted.
`docs/engineering_notes.md`, "Confidence", has its measurements and says where the
code is.

**Adding a sensor.** Add its cost to the registration's `moptim::FusedCost`
(`Solver` in `ImuRegistration.cc`), whitened and weighted, with its state, if it
has any, after the pose in the tangent, and its jacobian for the left increment.
The trust numbers stay the scan's.

## Threads and control

- The SLAM thread runs `SlamRunner::run`. It is the only thread that touches
  `Slam`, the maps and the pipeline.
- gRPC handler threads call `SlamServer::Start/Stop/Reset`, which call the
  runner's `ISlamControl`. `startProcessing`/`stopProcessing` set an atomic
  flag; `requestReset` stops processing and posts a request that the loop
  applies before the next scan (`SlamPipeline::reset`, which clears the pose,
  both maps and the server's accumulated map history). Nothing clears the map
  or state from another thread.
- `SetPose` and `SetMode` (`requestSetPose`, `requestSetMode`) return a request
  id at once and are applied by the loop between two scans, also while stopped,
  without stopping. The runner holds one pending slot per kind under a mutex
  (never held while the pipeline runs): the latest request wins, the replaced
  id is reported to the pipeline as superseded, and when both are pending the
  mode is applied first. The pipeline (`applyModeRequest`, `setPose`,
  `noteSuperseded`) records each outcome and publishes it with the localization
  status (`ISlamOutput::updateLocalizationStatus`, SLAM thread only), which the
  server stores for `GetStatus` and for the state stamped on each pose. The
  handlers answer the argument and configuration errors themselves
  (`UNAVAILABLE`, `INVALID_ARGUMENT`, `FAILED_PRECONDITION`); what depends on the
  state at the time of applying comes back through the status under the id.
- The server's stream and `GetMap` handlers only read data published through
  `ISlamOutput`, under the server's own mutexes. Published clouds are
  `shared_ptr<const PointCloud>`; the latest map increment and the newest
  history entry are the same object. `StreamMap` gives each client its own
  cursor `(epoch, offset)` into the history of `MapStream`: the handler thread
  copies chunk pointers under the mutex (a bounded number at a time) and concatenates and
  writes outside it, and `reset()` bumps the epoch in O(1) so open streams
  announce it; see the readme.
- A save of the run takes its copy at the loop's save point
  (`SlamRunnerOptions::save_point`): between two scans, also while stopped. A Reset
  asked for after a save waits until the copy is taken; nothing else waits for it
  ("Saved runs").
- With a camera and a run that can be saved (`--save-run` or `runs_folder`) the
  loop also takes the queued camera frames, each time round, before the save point
  (`SlamRunnerOptions::camera`, an msensor `Subscription` that holds 64). It never
  waits for one, and a slow viewer cannot reach it: every viewer has a subscription
  of its own. While processing is stopped the frames are dropped, as the scans are.
  Frames the queue lost are reported when the run ends.

## Pose-graph strategy

`slam.strategy` selects the estimator (`odometry`, the default, or
`pose_graph`; see the readme). `pose_graph` keeps the odometry exactly as it is
and adds a back end that corrects its drift with loop closures. The pipeline
owns a `PoseGraphBackend` (`include/mslam/slam/posegraph/`) only in this mode;
with `odometry` nothing of it exists or runs, and the results are bit for bit
those of the odometry alone.

**Frames.** (The three frames and what each mode uses are in "Localization",
"Frames".) `Slam`, the registrations and the registration map stay in the
**odom** frame, the frame of the drifting odometry. The back end only reads
their output and never feeds anything back. Its result is `T_map_odom =
pose_kf * pose_kf_odom^-1` of the newest keyframe: the correction of the odom
frame into the **map** frame, in which the optimized keyframes live. Exactly the
identity until the first optimization. The pipeline applies it on the output
side only: the published pose, transformed scan and per-scan map increment are
`T_map_odom * odom`. The registration map is never rebuilt.

**Keyframes and mini maps.** The msensor driver already accumulates each scan
(`accumulate_scan_count`), so a scan is dense enough and there is no minimum
scan count. `KeyframeSelector` opens a keyframe when a scan moved more than
`keyframe_distance` or turned more than `keyframe_angle` from the current one
(or `keyframe_max_interval_s` passed). Every scan between two keyframes, the
one that opens the keyframe included, goes into two clouds of that keyframe,
thinned per `map.resolution` voxel (so memory and per-scan cost are bounded by
the occupied voxels) and expressed in the keyframe's own frame once it is
sealed:
- the **view** (`MiniMapBuilder`): everything the keyframe saw. Only the loop
  verification reads it, because a keyframe that revisits a place owns almost
  nothing there. Views of different keyframes overlap.
- the **owned mini map** (`OwnedMapBuilder`): only the voxels no earlier keyframe
  owns. A voxel belongs to the FIRST keyframe that observes it, decided on the
  voxel in the odom frame, which never changes (so no re-keying after an
  optimization). Sealed voxels are a hash set that only grows. With
  `map.max_points_per_voxel` 1 the open keyframe keeps one centroid per voxel it
  owns, emitted in first-seen order; with more it keeps the first N raw points of
  each voxel it owns (the rule of `VoxelHashMap::addScan`) in arrival order, and
  keeps filling its voxels until N while it is open. Sealing freezes its voxels,
  filled or not, and a later keyframe never refills them. Everything published
  (the keyframe stream, the `StreamMap` re-send, `--save-map`) is this cloud, so
  the published map has each voxel owned once and at most N points in it. The
  view stays one centroid per voxel, so loop verification does not depend on N.
`onScan` returns what this scan added to the open keyframe's owned voxels (one
mean point per newly owned voxel at N = 1; at N > 1 every accepted point, also
in voxels the keyframe already owned), and the pipeline publishes those, moved
by `T_map_odom`, as the per-scan map increment instead of the registration map's
own (odometry keeps the latter). At N > 1 the sealed cloud is the concatenation
of the increments published while the keyframe was open. Ownership is decided on
the caller thread; the worker only ever sees sealed clouds.

A keyframe is sealed (its clouds final) when the next one opens. The first one
is the **origin keyframe**: the pipeline calls `sealOpenKeyframe()` after the
last seed scan, so keyframe 0 is exactly the seed scans at the identity pose
(the gauge), in the graph and published before the first registered scan, and the
next scan opens keyframe 1. The interval trigger is ignored for seed scans, so a
short `keyframe_max_interval_s` cannot split them. After a reset there are no
seed scans (see "Reset."), so the pipeline counts `kInitScans` scans and seals
keyframe 0 then, unless the motion or the interval already sealed it: without
that a still sensor's map would not be published. The back end gets each scan
with the time of its last point, the registration time (see "Time convention").

**Loop closure.** When a keyframe is sealed it gets an odometry edge from its
predecessor (`pose_odom_a^-1 * pose_odom_b`, information from
`odometry_sigma_*`), and `LoopCloser` looks for the nearest keyframe whose graph
pose is within `loop_search_radius` and at least `loop_min_separation` keyframes
older. It verifies it with `ScanSequenceRegistration`: the target is the
candidate's view plus `loop_submap_keyframes` neighbours' views on each side
(in the candidate's frame, through their current graph poses), the new keyframe's
view starts from the graph's relative pose. Gates: `matched / used points >=
loop_min_matched_fraction` and `rms <= loop_max_rms`; ICP uses a 0.2 m
correspondence gate and 0.1 m map voxels. An accepted candidate becomes a
robust (Huber) loop edge with information from `loop_sigma_*`; each attempt is
logged at debug. There is no policy beyond that: in a room-scale recording almost
every keyframe finds a candidate and verifies.

**Optimizer.** `PoseGraphOptimizer`: sparse Levenberg-Marquardt over keyframes
1..N-1 (`Eigen::SparseMatrix`, `SimplicialLDLT`), run when a loop edge was
added. The residual is `se3Log(Z^-1 * T_i^-1 * T_j)` in the `[rho, omega]`
order of `SE3.hh` with the LEFT increment `T <- se3Exp(d) * T`, as in
`SE3Manifold`. The Jacobians are `dr/dd_j = Jl^-1(r) * Ad((T_i Z)^-1)` and
`dr/dd_i = -dr/dd_j`, checked against central finite differences
(`test_pose_graph_optimizer`); keyframe 0 never moves.

**Threads.** With `pose_graph.synchronous` the whole back end runs inside
`onScan`, so a replay is deterministic (`bench_slam`, the integration test).
Otherwise sealed keyframes go through a queue to one worker thread that closes
loops, optimizes and renders, and the SLAM thread only inserts points into the
open mini map. The worker publishes an immutable `PoseGraphResult` (versions,
`T_map_odom`, poses, edges, keyframe clouds in both frames, counters) through a
`shared_ptr`; the pipeline reads it between scans, so every `ISlamOutput` call
stays on the SLAM thread. Both modes process the same keyframes in the same
order, so the graph after `flush()` is identical (the number of map re-sends can
differ, because the worker batches results). `finish()` seals the open keyframe
at the end of a recording and drains the worker. Each optimization logs two
info lines: the cost and chi2/dof (`2 * cost / (6 * edges)`, about 1 when the
residuals match their sigmas) before and after, whether it converged, and for
each new loop edge its residual in mm and mrad before and after plus its
verification RMS and matched %; then the max and RMS residual of the odometry
and loop edges after it, the worst edge by sigma-normalised error, and the
largest keyframe displacement and the change of `T_map_odom` (`bench_slam
--log-level info` shows them). Each keyframe also logs one info line as it enters
the graph: its id and time since keyframe 0, the scans and time it covers, why it
closed (`seed`, `distance`, `angle`, `interval` or `finish`), its odom pose (and
the map pose once an optimization made it differ), the step from the previous
keyframe, and the points it owns (with the running total) and holds in its view. Known limits: views still
overlap in memory (the total is printed by `bench_slam`); after a correction
keyframes move against each other in the map frame, so two keyframes' owned
voxels can overlap by the size of the correction (0.6 mm and 2.7 mm on the two
recordings against a 50 mm voxel), and a long loop with a pruned registration map
(`map.max_range`) would own the revisited area twice; merging on closure is the
follow-up for that.

**When the map is re-sent.** `PoseGraphResult::map_version` increases only when
an optimization moved existing keyframes. When the pipeline sees it change it
calls `ISlamOutput::clearMap()` and publishes each keyframe's rendered cloud
(`pose * mini_map`, owned voxels only, shared, not copied) as one map increment,
then the open keyframe's owned voxels placed by `T_map_odom * pose_odom`, so `StreamMap` clients
see one epoch change and then the corrected map. Keyframes queued in the worker
at that moment are published when their result arrives. `finish()` does a final
re-send.

**Viewer paths.** Two, chosen by `GetStatus.strategy`:
- `StreamMap` (every strategy): the re-send above. No client change; a closure
  costs the whole map once.
- `StreamKeyframes` (pose graph): the pipeline also gives the output each
  keyframe once (`addKeyframe(id, pose, mini_map)`, the cloud in the keyframe's
  own frame) and, when `map_version` changed, the pose table
  (`updateKeyframePoses`). `SlamServer` keeps the pointers and the latest table;
  a stream sends `KeyframeAdded` per keyframe and `KeyframePoses` when the table
  changed, so a closure moves nodes and re-sends no points. It has its own epoch,
  bumped only by `reset()`: the map epoch also changes at every re-send, while
  the keyframes stay valid. The open keyframe is not in the stream; the viewer's
  live transformed scan (published in the map frame) covers the gap of up to one
  keyframe. See the readme for the contract and `client/README.md` for the
  viewer.

## Offline benchmark

`test/bench_slam.cc` (target `bench_slam`, not in CTest) reads a
`.pbscan` synchronously and drives `SlamPipeline` as fast as possible; see the
readme for how to run it. `--strategy pose_graph` adds the back end's counters
and the final pose in both frames. Camera frames are skipped, except with
`--save-run` and `--save-run-at`.

## Trajectory export

`SlamPipeline` keeps one `ScanRecord` per scan that reaches the back-end step
(`scanRecords()`; `processScan` after the update and `initScan` for the seeds):
the registration time (`t_end`), the odom pose given to the back end, the
keyframe it went into (`PoseGraphBackend::sealedKeyframes()` right after
`onScan`, because the builder seals the old keyframe before it adds the scan; -1
for the odometry strategy) and whether it is a seed. The map-frame pose is not
known when the scan is processed, since a later loop closure moves its keyframe:
`resolveTrajectory()` (`ScanTrajectory.hh`) computes it at the end from the
records and the final `PoseGraphResult`, as `(poses[k] * poses_odom[k]^-1) *
T_odom_scan` (the correction of the keyframe applied to the scan, the model of
the published map; a keyframe not in the result yet gets `T_map_odom`), and
`TumTrajectory.hh` writes and reads the TUM file. Nothing in the estimator reads
the records, so no pose changes. Readme, "Trajectory export (TUM)".

## Saved runs

`--save-run <folder>` keeps a run as one folder (contents: readme, "Saving a
run"). The library `slam_run` writes and reads it for `bench_slam`, `mslam` and
`dense_cloud`; it links `slam` and `slam_io`, and neither knows of it.

**Writing.** `RunWriter` creates the folder. `--save-run` does so before the run
starts, so an existing one is refused before any work is done. `collectRun()` takes
what is to be saved from the pipeline, all of one moment: `SlamPipeline::snapshot()`
makes the trajectory, the graph and the map from one and the same result of the back
end. What it returns owns or shares all of it, so `RunWriter::save()` can run on any
thread. `--save-map`, `--tum` and `-t` use the same functions (`writeMapFile()`,
`writeTrajectoryFile()`). `run.json` comes last, once the file system has the
others: it is there only if they are. After that nothing changes the folder: every
program that writes a file asks `refuseToOverwriteRunFile()` first.

**While the run goes on.** `RunSaver` saves a run without ending it, one save at a
time. `request()`, from any thread, gives it the writer of a new folder. The SLAM
thread calls `poll()` between two scans, which copies the run (pointers, the scan
records, the points of the open keyframe); a thread of the saver writes it. The
live loop calls it through its save point, so `slam` does not know `slam_run`.
Three rules:

- *A save never changes the run.* The pipeline is only read. The open keyframe is
  copied, not closed: `PoseGraphBackend::snapshot()` appends it, with its odometry
  edge, to a copy of the latest result. `finish()` would close it and move every
  keyframe after it.
- *The SLAM thread waits for nothing.* If the back end still has closed keyframes
  to work through, `poll()` returns false and the save is taken at a later scan. So
  a save has the loops of every closed keyframe, and does not depend on how far
  the worker happened to be.
- *A save is the run stopped at that scan*, byte for byte, but for the loops of the
  open keyframe: they are looked for when it closes.

Only a Reset drops data, so only a Reset waits: the loop reads the reset flag,
then passes the save point, then resets. A save asked for before the Reset is seen
in that order whatever the timing between the threads.

**Who asks.** `mslam --save-run` saves at the end, after `finish()`, and
`bench_slam --save-run-at` at given scans of a replay. With `runs_folder` clients ask
a live `mslam`: `SaveRun` reaches `RequestedSaves` through the interface
`IRunSaving`, so the server does not know `slam_run`.
`RequestedSaves` makes the folder, named after the time, and gives its writer to a
`RunSaver` of its own, whose `poll()` is the loop's save point. The handler returns the
name without waiting for the copy, and `GetStatus` reads `RunSaver::status()`, which
never waits either.

Requests are taken only while the loop runs, from `open()` to `close()`: before it no
scan has a pose, and after it nobody would take the copy. A save still under way at the
end is completed before the program exits, and one that was not copied yet has the
finished run. What the command line asked for is written first, and `--save-run` uses a
`RunSaver` of its own: no client can be in its way.

**Reading.** `openRun()` is the only way in. It reads `format_version` 1 (a
`map.ply` without normals) and 2, and refuses a folder without `run.json`, of
another version or with a missing field. `resolveMapFile()` gives the `map.ply` of a
folder and any other path unchanged; `loadLocalizationMap()` calls it, so `mslam` and
`bench_slam` take a folder wherever they take a map (`bench_align` and
`bench_coverage` read a PLY themselves and need the file).
`loadRunConfiguration()` gives the configuration of the run again, and
`checkRecording()` compares the hash of the recording.

**The configuration** of a run is the text of its file and a list of
`ConfigOverride` (key, value, where it came from). `parseConfig()` puts the
overrides into the JSON before it is parsed, so they pass the same checks as the
file. A program that changes a setting must record it. `checkConfigSource()`
parses both again before the run starts and refuses to save a run whose
configuration would not come back.

**Keyframes.** `SlamPipeline::runGraph()` gives the keyframes and edges of every
mapping stretch since the last Reset. A switch to localization releases the back
end, so its final graph is kept (the clouds are shared, not copied), and the ids of
the next stretch go on from there. No edge joins two stretches.

**Images.** `SlamPipeline::pushFrame()` takes a camera frame as `pushImu()` takes
a sample. `KeyframeImages` gives it to the scan that was being taken at its stamp,
and so to that scan's keyframe, which keeps the frame of the scan with the lowest
mean turn rate (gyro). The others are released at once, so memory grows by one
JPEG per keyframe. Only stamps decide, never the order of arrival: a live run and
the replay of its recording choose the same images. No frame reaches the estimator.

## Localization

`slam.mode` localization (user guide: readme, "Localization"; design history:
docs/localization_history.md) runs the same `SlamPipeline` with a
`LocalizationStart` (the loaded `LocalizationMap`, its path and file hash, the
hints, an optional aligner) and a `Localizer` (the state machine, no I/O). The
loader (`loadLocalizationMap()`, library `slam_loader`, shared by `mslam`,
`bench_slam` and the tests) reads the PLY, logs the provenance and floor-normal
warnings and builds the map; the core never reads a file. The strategy key is
ignored while localizing; there is no back end, no keyframe stream and no
`StreamMap` re-send. The map is published once, at construction, as the chunks of
`LocalizationMap::chunks()` in order, after `updateMode(Localization)`.

### Frames

Three frames occur.
- **Sensor (body) frame**: the LiDAR's. Every pose the program publishes or writes
  is the sensor's pose in one of the two frames below. Without `imu_extrinsic`
  the IMU frame is taken to be the same (no rotation, no lever arm). With it,
  `ImuToLidar` converts each IMU sample to the LiDAR frame where it enters
  (`SlamPipeline::pushImu`, `DenseCloudBuilder::pushImu`): `omega_L = R omega_I`,
  `f_L = R f_I - (omega_dot x r + omega_L x (omega_L x r)) / imu_acceleration_scale`,
  `omega_dot` the backward difference of the converted gyro (the interval
  `Slam::Predict` integrates the sample over). Everything after that point (prediction,
  preintegration factor, gravity alignment, deskew, Localizer stillness, biases)
  is in the LiDAR frame and unchanged; the state velocity is the LiDAR origin's,
  which is what the translation deskew needs. Absent, the samples are not
  touched, so results are bit-identical to the code before the key.
- **Odom frame**: the frame of the estimator while mapping. `Slam::ResetPose()` puts
  it at the identity, the first IMU sample's gravity alignment sets roll and pitch
  (z up), and the seed scans go into the map in the raw sensor frame at the
  identity. It is the sensor's pose at the start of the session and it drifts.
- **Map frame**: the frame of everything published and recorded: the pose, the
  transformed scan, the map, the keyframes and the TUM rows. `T_map_odom` is the
  correction of the odom frame into it (`PoseGraphPublisher::mapFromOdom()`;
  `corrected()` is false while it is the identity, and the published pose is then
  `Slam`'s own).

| Mode, strategy | `Slam` state and registration map | `T_map_odom` | Published pose, scan, map; TUM rows |
| --- | --- | --- | --- |
| mapping, `odometry` | odom | none (never applied) | odom, which is the map frame |
| mapping, `pose_graph` | odom (the back end only reads it) | the newest keyframe's `pose_kf * pose_kf_odom^-1`, the identity until the first optimization; applied on the output side only | map |
| localization | the loaded map's frame: the estimator registers in the frozen map | none | map |

What moves between frames:
- **Accepted alignment, `Slam::resetTo(T, stamp)`.** `T` is a pose in the map frame,
  already fixed by the loaded map, so this places the estimator in the frame
  instead of changing it: zero velocity, the state's own biases kept, the
  preintegrator reset with them, `previous_state_` set to the state, the gravity
  alignment marked done, and the IMU clock put at `stamp` (the accepting scan's end,
  so the next prediction integrates exactly the interval since). `SetPose` does not
  touch the estimator: the `Localizer` goes back to Initializing with the new
  hint, and the estimator is reset at the next acceptance (`Reset` calls
  `ResetPose()`).
- **Switch to localization, `Slam::changeFrame(T_map_odom)`.** Only when the pose
  graph has corrected the frame (`corrected()`): the state and `previous_state_`
  (pose and velocity) are re-expressed in the map frame. Biases, the preintegrator
  and the IMU clock are body-frame and stay. With `odometry` the odom frame already
  is the map frame and nothing is called. `Slam::setMap` points the estimator at the
  frozen map, and the back end is released with its correction. The transform must be
  z up (a tilt above 1 deg is logged as a warning and applied).
  The records so far are resolved to map-frame rows (`resolveTrajectory`) and fixed.
- **Switch to mapping.** `T_map_odom` is the identity: the map frame is the new odom
  frame, and the frozen map, unfrozen, is the registration map in it. With the pose
  graph a fresh back end opens its first keyframe at the current pose (its gauge), so
  its `T_map_odom` is the identity until its first optimization. A switch never
  seeds again.
- **TUM rows** are map-frame poses in every mode, written as `(poses[k] *
  poses_odom[k]^-1) * T_odom_scan` in mapping and as the estimator's own pose in
  localization (keyframe -1).

### The frozen map is never written

Localization is only meaningful if the map stays the trusted one for the whole run,
so this is enforced in the types and not left as a convention.
- `VoxelHashMap::freeze()`: while frozen, `addScan`, `prune`, `clear` and
  `setNumAdjacentVoxelSearch` throw `std::logic_error` naming the method, also for a
  call that would change nothing. The readers keep working and stay safe for
  concurrent use (`IMap`'s contract). `LocalizationMap` freezes its fine map and its
  coarse map at the end of the build, and `registrationMap()` returns the frozen
  object as the `IMap` that `Slam` registers against; the pipeline refuses a `Slam`
  built on any other map object, so a stray write through the estimator throws too.
- `IMap::contentVersion()`: `VoxelHashMap` takes a value from one process-wide
  counter at construction and whenever a search could answer differently: an
  `addScan` that inserted, a `prune` that erased, a `clear` of a non-empty map, a
  changed search radius. `freeze()`, `unfreeze()` and the lazy rebuild of the point
  copy keep it. While localizing it is constant, from load to the end of the run.
  An `IMap` that does not keep one returns `nullopt` ("unknown").
- The surface normals are not part of this: a registration still stores those the
  map does not have yet ("Surface normals"), which changes no search and no version.
- `LocalizationMap::releaseForMapping()` is the only way back to a writable map: it
  unfreezes the `VoxelHashMap` and returns it with its content and version
  unchanged, and the `LocalizationMap` is empty afterwards (`map()` and a second
  release throw). The pipeline then writes through the ordinary mapping path.
- Tests that enforce it: `VoxelHashMapFreeze.*` (every writer throws and names
  itself, reads keep working, `unfreeze()` restores writes),
  `LocalizationMap.TheMapIsFrozenAndKeepsItsVersion` and
  `LocalizationMapCoarse.IsFrozenAndKeepsItsVersion`,
  `SlamLocalization.TheMapIsNeverWrittenAndNothingIsRepublished` and
  `SlamLocalizationSwitch.TheFrozenMapIsNotWrittenWhileLocalizing` (the version at
  the end equals the one at the start, one chunk publication and nothing after).

### Dispatch and per-scan sequence

`processSyncedScan` starts with `if (localizer_)` and calls `processLocalizedScan`;
mapping never reaches the localization methods. `reset()` does not dispatch: it is
the same in every mode (below). `processImu` and `processScan` are low-level entry
points that bypass the synchronizer and cannot say when the estimator may be
predicted, so in localization they throw `std::logic_error`; scans come in through
`processSyncedScan` (the live loop and `bench_slam` do).

The synchronizer's window is always taken. Initializing: `Slam` is not touched (no
`Predict`); the scan is preprocessed as `processScan` does (rotation-only deskew,
since no scan was registered since the reset) and given to `Localizer::onScan` with
the window's samples; on `Accepted` the estimator is reset (`Slam::resetTo`) at the
accepted pose and the end stamp of the accepting scan. The acceptance is
provisional: the next scan's samples must still be still (`Confirmed`), and only
then are the rows of the window's scans written (at the accepted pose; a discarded
acceptance writes nothing). Tracking and Lost: the samples and the split sample are
predicted (the pose is published per sample), the scan is preprocessed (translation
deskew when the previous scan used the IMU path), `Slam::Update` registers it, and
`Localizer::onTracked` gets the fit and the estimate; the row of a scan that ended
Tracking or Lost is the map pose, keyframe -1, not a seed. WaitingForPose: the scan
is ignored, nothing is predicted. In every state exactly one transformed scan is
published per scan, at the pose of the table in the readme ("States": the prior while
Initializing, the estimate while Tracking or Lost, the frozen last good pose or the
prior while waiting), and outside Tracking and Lost the pose is published once per
scan from `Localizer::output()`.

**Reset.** A reset, in any mode, starts an empty mapping run (owner's decision of
2026-12-16). In localization `reset()` takes the frozen map back
(`Localizer::releaseMap()`, the same object as the registration map, as in a switch
to mapping), drops the `Localizer` and the localization-only state (acceptance
stamps, episode request id, tracking fit, the map's path and hash), then does what a
mapping reset does: it clears the synchronizer, the estimator, the map (now
writable), the records, the background and the mode segments (one Mapping segment),
starts a fresh pose-graph back end if the strategy needs one (there is none after a
localization start), and tells the output to `reset()`, so every viewer's map and
keyframe streams get a new epoch and clear. The output also gets `updateMode(Mapping)`
and a status. No seed scans are run again (`init_scan_count_` is already
`kInitScans` after a localization start). With the pose graph the origin keyframe
is instead sealed after the first `kInitScans` registered scans (see
"Pose-graph strategy"; a reset during seeding just finishes the seed scans).
Before this a localization reset kept the frozen map and the epoch, and a user
whose pose could not recover was left with a map the viewer kept showing;
`SetPose` is the way to keep the map.

**Deadline (MSLAM-REQ-005).** The requirement is about the per-scan time in
steady state. In Initializing the synchronous alignment of the window (about 30 ms
for a hint inside the window, 0.8 to 0.9 s for a full sweep at 1 thread, dev
container; `bench_slam`'s `alignment time`) runs inside one scan's processing, so
live a scan can overrun the sampling interval and the next one be dropped by the
input queue; this is accepted: the requirement is read for the Tracking state
only, and the states Initializing, WaitingForPose and the Lost timeout are exempt.
The synchronous build of the frozen map at a switch to localization (below) is
exempt too: it runs between two scans, once per switch, and is timed and logged.
The Lost policy (`lost_*`, `recover_*`) is untuned (readme, "Mode"); the one
measured Lost case ends in WaitingForPose and needs a `SetPose`.

## Switching modes

`SlamPipeline::setMode(SlamMode)` switches a running pipeline between mapping
and localization (docs/localization_history.md, "Switching modes at runtime";
the frames it moves between are in "Localization", "Frames"). It is called by
the thread that owns the pipeline, between two scans, and is applied at once;
it returns a `ModeChange` (switched, no-op when already in the mode, or
refused with a reason, in which case nothing changed). It is refused with the
IMU or the LiDAR off, to localization while the first `kInitScans` scans seed
the map or when nothing was published, and to mapping unless the `Localizer`
is in `Tracking` with its acceptance confirmed (Initializing, Lost and
WaitingForPose have no trustworthy pose to map from). `updateMode()` is called
at each switch; `modeSegments()` lists the stretches in order, each with the
registration time of its first scan, and the TUM header says them in a
`# modes =` line (written only when there is more than one, so an unswitched
file is unchanged). Every row is a map-frame pose in all of them.

**Mapping to localization.** With the pose graph the back end is sealed and
drained first, as `finish()` does, and its final result is applied (the map is
re-sent only if the drain moved it; the final optimization can move `T_map_odom`
by a few millimetres, which is the one pose step a switch can make, and
`bench_slam` prints it). Every record is then resolved with `resolveTrajectory`
and stored fixed (keyframe -1, the map pose), the estimator is moved into the
map frame (`Slam::changeFrame(T_map_odom)`) and the back end is released; its
keyframes stay for a saved run ("Saved runs"). The frozen map is
`LocalizationMap::forSwitch` over the clouds the session published: the final
result's keyframe clouds (pose graph) or every increment published since the
start (odometry: the pipeline keeps them as shared pointers, publishing through
the shared overload, which stores the same pointer), plus the background, i.e.
whatever was loaded or frozen before (the PLY chunks of a localization start, or
the map of an earlier localization segment). It is built synchronously, timed
and logged; `Slam::setMap` points the estimator at it and the `Localizer` starts
directly in `Tracking` at the current map-frame pose (no window, no
confirmation). Nothing is re-published and the map epoch stays.

**Localization to mapping.** `LocalizationMap::releaseForMapping()` unfreezes
the same `VoxelHashMap` that `Slam` already registers against, so pruning
resumes and the frame stays: the map frame is the new odom frame
(`T_map_odom` identity). Every cloud published so far becomes the background
list. Odometry goes on publishing increments. With the pose graph a fresh back
end opens its first keyframe at the current pose (its gauge; no seed scans), and
the keyframe stream starts a new sequence next to the point map:
`ISlamOutput::resetKeyframes()` (`SlamServer` starts a new epoch of the
`KeyframeStream` and clears its keyframes and pose table; the `MapStream` keeps
its points and epoch), then the background goes out as fixed keyframes 0..m-1 (one per
background cloud, identity pose), then the back end's keyframes with their ids
offset by m, and a pose table is m identities followed by the back end's poses.
Only the output side is offset: the back end's ids, records and
`resolveTrajectory` are not. `GraphStatus.keyframes` counts the back end's
keyframes. No loop closes against the background, and a re-send publishes the
background clouds first, then the back end's. A switch never seeds again.

Small odometry increments are merged into clouds of at most 65536 points when
they become the background, in order, so the frozen map is built the same and
the stream does not carry hundreds of one-scan keyframes. `reset()` clears
everything (the background, the segments, the offset and what is kept for a saved
run included) in every mode; in localization it also leaves localization, see
"Reset" above.
