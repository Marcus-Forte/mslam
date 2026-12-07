# TODO

- Map saving (dense and sparse)
- Trajectory saving for offline dense reconstruction (plan: "Trajectory export"
  below)

## Deskew (2026-12-07)

A code review of `deskewInto` (`src/slam/Deskew.cc`), plus a second review of
that analysis. Nothing in this section has been measured on recordings yet:
the LFS data and the toolchain were not available. Tags: **[code]** read in the
source, **[msensor]** read in the driver at the pinned commit f3618da,
**[computed]** from numpy models, **[judgment]** opinion.

### Limitations

1. **Translation is not compensated (highest impact).** Only the rotation to
   the scan-end orientation is applied (`Deskew.cc:184-221`) [code].
   - The error left on point i is `v·(t_end − t_i)`: 53 / 72 mm for the first
     point at 1.1 / 1.5 m/s, about 0.48 m at 10 m/s.
   - The Mid360 elevation nods up and down every ~102 ms, so one 48 ms scan is
     about half a nod. A point's time is therefore tied to its elevation. The
     skew shows up as a per-scan pose error that depends on where the nod is,
     not as a constant lag.
     - Toy box room, 1 m/s [computed]: translation error 0 to −48 mm and pitch
       error ±2.3 mrad, alternating from scan to scan.
     - With the old rosette pattern (full field of view every scan) the error
       is a steady lag of about v·24 ms. This matches the simulator result in
       AGENTS.md (16.3 / 27.3 mm measured against 15.4 / 24.3 mm predicted).
   - The header's reason (`Deskew.hh:52-54`, "accelerometer dead-reckoning is
     too noisy") does not hold [computed]. Over 48 ms, ½aT² is about 1.2 mm per
     m/s². The missing piece was the starting velocity, and the state already
     has it.
   - The joint solve does not pull the translation back to t_end [computed].
     With `kImuWeight` 0.003 the IMU factor's one-sigma is about 20 mm per
     scan, so the scan decides the translation.
   - The idea that this explains the 54-74 mm outdoor loop-verification RMS on
     `neighboorhood` is weak: the leftover skew RMS is about v·T/√12 ≈ 19 mm
     [computed]. Test it, don't rely on it.
2. **Gyro bias not subtracted.** `angularVelocityOf()` uses the raw gyro, while
   `Slam::Predict` subtracts `state_.gyro_bias` [code]. With a 5 mrad/s bias,
   about ±0.12 mrad survives the rigid fit: 1.2 mm at 10 m, 6 mm at 50 m
   [computed]. The 5 mrad/s figure predates the 2026-11-17 Q fix, so re-check
   it from the `--trajectory` bias columns. Mode B always has bias 0.
3. **The two integrators hold the gyro rate in opposite directions** [code].
   - Deskew holds sample k forward over `[t_k, t_k+1]`. At the head it holds
     the first in-window sample backward. At the tail (last sample to t_end) it
     holds forward, so the tail is extrapolated in every scan. The split
     sample goes to `Predict` but not to the deskew (`SlamPipeline.cc:71-74`).
   - `Slam::Predict` and the preintegrator hold backward.
   - Which hold is right depends on the gyro output [computed]:
     - instantaneous samples: first-order hold (linear interpolation) is exact;
     - samples averaged over the previous 5 ms (typical MEMS filtering): the
       backward hold is exact and first-order is 2.5 ms late.
   - The Mid360's behaviour is unknown. Size: 2.5-6 mm at 10 m for a
     0.2-0.5 rad/s change in rate across a scan.
4. **Point time comes from the index:** `t_i = t0 + i/points_per_second`; points
   carry no timestamp [code]. What the driver does [msensor]:
   - It keeps misses as `(0,0,0)` and copies `min(dot_num, 96)` points per
     packet.
   - A scan is 100 *received* packets, with no gap detection. The timestamps of
     packets 2-100 are discarded.
   - A lost packet makes later points 0.48 ms late and places t_end early. It
     does not accumulate, because the next scan's t0 is correct.
   - The same rule defines t_end for the IMU sync and for the registration
     time.
5. **Degraded or silent paths** [code].
   - The tail extrapolation is silent. IMU-wait timeouts are already warned and
     counted by `SlamRunner`.
   - `imu: false` with `deskew: true` is accepted, warns every scan and
     deskews nothing. There is no constant-velocity fallback; those overloads
     are used only in tests.
   - Every scan logs an info line from `Deskew.cc:142-148`.
   - Stale comments:
     - `IConfig.hh:192` and `config/mslam.jsonc:15` say "constant-velocity
       twist";
     - `IConfig.hh:190-191` and `config/mslam.jsonc:16` ("0 to disable
       time-aware deskew"): `points_per_second: 0` also turns off the timestamp
       sync and the split.
6. **Extrinsics fixed to identity.** This is fine for the Mid360's internal IMU
   and for rotation-only deskew. It is wrong for an external IMU, and the lever
   arm (a few cm, not verified) matters once translation is added. Low
   priority.
7. **Seed scans (first 10) are not deskewed.** Each one also zeroes the
   velocity. Already known; low priority.
8. **Cost:** all 9600 points are deskewed, on one thread, before the range
   filter. How much the range filter and the misses would remove has never
   been measured (AGENTS' "11% survive" covers all filters). Filtering first
   needs each point's original index to be carried along.
9. **Timestamps are doubles in ns.** With an epoch clock the resolution is
   256 ns, which is negligible today [computed]. It becomes a bug once
   boundary samples are passed in: the split sample (stamped at the integer
   t_end) would fall outside the double window in about 47% of scans. Use
   int64 offsets from t0.

### Plan

**Step 0: measure first.** Bench-only additions; no estimator change.

- [ ] Baselines: `bench_slam --trajectory`, in odometry and pose_graph mode, on
      every recording in `test/data/` (`rooms` was removed in 1c0b5d0; the
      `rooms` references in AGENTS.md are stale).
- [ ] Add the mean final-round point-to-plane RMS and the matched fraction per
      scan to `bench_slam`.
- [ ] Real-data signature: regress the high-frequency position residual
      (`x_k − (x_k−1 + x_k+1)/2`), the roll/pitch jitter and the first-round
      correction against smoothed speed. Skew predicts they grow with speed,
      are about 0 when static, and alternate from scan to scan.
- [ ] Simulator ground truth (macOS host): `two_rooms` with `--pattern rosette`
      and with the measured pattern. `msim compare` matches exact timestamps,
      so project the position error onto the ground-truth velocity rather than
      using a time offset.
- [ ] Time audit: histogram of the t0 gaps between scans (expected
      48.000 ms) and of points per scan, i.e. the packet-loss rate.
- [ ] Optional: an IMU time-offset sweep (−5 to +5 ms) on walking recordings.
      It decides item 3.
- **Go/no-go for Step 1:** an error that grows with speed in the real-data
  signature or in the simulator.

**Step 1: translation and bias deskew** (items 1, 2, 8, 9), behind a
`preprocessor.deskew_translation` switch, default off until accepted.

- [ ] `DeskewMotion{gyro_bias, velocity_end_body, valid}`, built in
      `SlamPipeline::processScan` from `slam_.state()`. After Predict has run
      through the window and the split, that state is the IMU prediction at
      t_end, the same in live and replay.
  - Mark it invalid after seed scans, a reset, a LiDAR-only scan, or with
    imu off. Clamp |v| and count the clamps.
  - Take only velocity and bias from the state. Keep the deskew's own SO(3)
    integration so the Euler singularity does not leak in.
- [ ] `deskewInto`:
  - subtract the bias;
  - `q_i = (R_endᵀ R_i)·p_i − v_body_end·τ_i`;
  - leave misses at `(0,0,0)`;
  - integer time offsets.
- [ ] Preprocessor: apply the range and miss filter to raw points first,
      carrying each point's index; the voxel filter then runs with its range
      test off. This is required: once translated, misses become ghost points
      and carrier/operator points escape the filter.
- [ ] Config key validation in `JsonConfig` and its tests; fix the stale
      comments and `docs/arch.md`.
- [ ] Tests:
  - a translating, yawing sensor gives deskewed points equal to the landmark in
    the t_end frame;
  - a gyro reading equal to the bias leaves the points unchanged;
  - misses stay at the origin;
  - the range filter uses raw distances;
  - the pipeline's deskew velocity equals the predicted state;
  - switch off is bit-identical to today;
  - update the memo reference test and `ProcessDeskewsBeforeFiltering`.
- [ ] Validation:
  - `ctest --preset gcc`;
  - `gcc-integration` with the switch on (0.1 m gate, 4-thread bit-identity,
    live == sync);
  - `bench_threads.py`;
  - an interleaved on/off A/B with one binary on all recordings, in modes A
    and B;
  - simulator ground truth.
- **Acceptance** [judgment]:
  - simulator mean position error ≤ 1/3 of the baseline, rotation error not
    worse;
  - first-round translation correction and speed-related jitter lower on the
    walking recordings, and none worse beyond noise;
  - `living_room_garden` still < 0.1 m from the origin;
  - pose graph: no fewer accepted loops and lower RMS ranges; on `neighboorhood`,
    check whether the default `loop_max_rms` 0.05 now closes the loop;
  - no new LiDAR-only scans; preprocess time not higher.
- [ ] Then flip the default, re-measure every reference in AGENTS.md, re-pin
      `NeighborhoodLoopClosure` and revisit its "correction > 0.5 m" assertion.
- **Risks:**
  - A wrong velocity shears the scan: after a reset, in mode B (finite-difference
    velocity) and in degenerate geometry.
  - Velocity noise can feed back through the deskew; check v in `--trajectory`.
  - One full reference re-measure.
  - The lever arm is still ignored.

**Step 2: hold convention** (item 3), only if the time-offset sweep or the
simulator supports it.

- [ ] Default: give the deskew `Predict`'s backward hold by passing it the
      split sample. This needs Step 1's integer times.
- [ ] If the gyro is shown to be instantaneous, move `Predict`, the
      preintegrator and the deskew to a first-order hold together (an unused
      midpoint overload exists in `ImuPreintegration.cc`). This needs:
  - the previous sample (a pipeline member);
  - the next sample with its true timestamp (a sync change);
  - a replacement for `RotationIncrementMemo`, whose premise is a constant
    rate per interval.
  - All references move again.

**Step 3: robustness.**

- [ ] Scan-timing counter (t0 gap against N / points_per_second) in
      `ImuSyncStats`, printed by `bench_slam`.
- [ ] msensor driver: compare each packet's timestamp with the previous one +
      0.48 ms and pad gaps with 96 misses, so that index = time still holds.
- [ ] `imu: false` with `deskew: true`: warn once, or use a constant-velocity
      fallback from the last relative motion.
- [ ] Move the per-scan deskew info log to debug, and turn the per-scan "no IMU
      samples" warning into a counter.
- Items 6 and 7 stay documented limitations unless an external IMU or a moving
  start is needed.

## Trajectory export for offline dense reconstruction (2026-12-07)

Export a loop-corrected trajectory, then rebuild a dense cloud from the raw
`.pbscan` with it. A second pass reviewed the design against the code and its
findings are folded in. Nothing is implemented or measured; the review could
not read the LFS recordings or build. Tags as in the Deskew section.

### Why

- The published map is thinned on purpose (`min_intensity`, range filter,
  voxel filter, `max_points_per_voxel`) and `--save-map` writes that map. The
  raw recording holds everything: 10.8M points on `living_room_garden`.
- `bench_slam --trajectory` cannot be used for this [code]:
  - it writes `slam.state()`, i.e. the odom frame without the pose-graph
    corrections;
  - its timestamp is the scan header (first point) while the state is at the
    last point, 47.995 ms later;
  - rotation is in Euler angles.
  It stays as it is: `plot_imu_fusion.py` and `msim compare` read it.
- The live viewer looks corrected only because `SlamPipeline` applies
  `T_map_odom` on the output side and re-sends keyframe poses after each
  optimization. No corrected per-scan trajectory exists anywhere [code].

### Facts the design rests on

- Per scan, `T_map_scan = (poses[k] · poses_odom[k]⁻¹) · T_odom_scan`, k = the
  keyframe the scan went into. It is the model of the published map
  (`pose_k · mini_map_k`) [code].
  - `Keyframe::pose_odom` is the odom pose of the scan that opened it
    (`KeyframeBuilder.cc:273`).
  - Keyframe 0 is the gauge at the exact identity, so seed rows resolve to the
    identity.
  - A keyframe not yet in the result gets `T_map_odom · pose_odom` when it is
    inserted, so `T_map_odom · T_odom_scan` is the right fallback for the open
    keyframe and for keyframes queued for the worker.
  - After `finish()` synchronous and worker mode end with the same graph.
- One row per scan, no IMU-rate rows: the per-IMU-sample states are open-loop
  predictions overwritten at each registration (they jump by the first-round
  correction, about 9 mm / 1.2 mrad on `living_room_garden`), and the IMU
  samples are in the recording anyway [code].
- The exported pose is the LiDAR frame's: the map is built from LiDAR points
  and the driver applies no extrinsic [code, msensor]. The IMU sits a few cm
  away (not verified). Gyro rotation does not need the lever arm; any use of
  the accelerometer would.
- **Translation lags rotation.** The online deskew is rotation-only (Deskew
  item 1), so the point-to-plane fit puts the translation at about mid-scan
  while the rotation is at t_end [computed]. The IMU factor (weight 0.003,
  previous pose fixed) does not pull it back. The simulator figures fit:
  16.3 / 27.3 mm mean / max position error with 0.41 mrad rotation error,
  against v·24 ms = 15 / 30 mm at that trajectory's 0.63 m/s mean and 1.25 m/s
  peak. If Deskew Step 1 lands, the lag goes away and the file's meaning
  changes.
- Scans are contiguous only in the normal case: 100 packets × 96 points,
  48 ms, t_end = header + 47.995 ms, 5 µs to the next header [msensor]. It
  breaks at the first row, after a Reset, at live drops, at raw-empty scans
  (both loops skip them), at stale data or clock jumps, and at UDP packet loss
  (the scan then spans more than 48 ms and `t_i = header + i·5 µs` is wrong
  after the gap).

### Part A: export

Results stay bit-identical; only new outputs.

- [ ] Record per back-end scan: `{stamp_ns, T_odom_scan, keyframe_id}`.
  - One helper, called where `backend_->onScan` is called (`processScan` and
    `initScan`), in both strategies (odometry: no keyframe). Not in
    `processSyncedScan`: `processScan` is public and the tests call it
    directly, and seed scans and `!with_lidar` return inside it.
  - `stamp_ns` = `registrationTimeNs(scan)` (t_end). Seed scans record the
    identity, not `slam_.getTransform()` (the state moves during the seed
    scans: roll and pitch from the accelerometer, IMU integration).
  - keyframe id = `backend_->sealedKeyframes()` right after `onScan` and
    before `sealOpenKeyframe()`, so the 10th seed scan stays in keyframe 0. No
    `onScan` signature change.
  - `reset()` clears the records and logs it. After a Reset there are no seed
    scans and the first scan opens keyframe 0.
  - Size: 144–160 B per record (`Affine3d` is 4×4 doubles), about 12 MB per
    hour at 20.8 Hz. Unbounded, accepted.
- [ ] `PoseGraphResult::poses_odom` (one per keyframe).
- [ ] Pure `resolveTrajectory(records, result)` using the expression
      `(poses[k] * inverseRigid(poses_odom[k])) * T` of
      `PoseGraphBackend.cc:354-355` and `bench_slam.cc:214`, so the last row
      equals the printed map pose bit for bit once an optimization ran (before
      that, to rounding). Fallback as above.
- [ ] TUM writer: 8 columns (`t x y z qx qy qz qw`; evo rejects more), t =
      t_end in seconds formatted from the integer ns, written once at the end
      (a later loop closure changes earlier rows). `#` header lines: t_end
      convention, `points_per_second`, strategy, config, deskew mode with the
      translation-lag caveat, keyframe and loop counts.
  - Refuse to export, or flag it in the header, where the stamp or the pose
    means something else: `points_per_second` 0 (stamp falls back to the
    header); deskew off, IMU off or no IMU sample in a scan (the pose is a
    scan average); LiDAR off (`bench_slam` would write 10 identity seed rows,
    live none).
- [ ] `bench_slam --poses <out.tum>` (name open), written after `finish()`.
      Fix the `--trajectory` doc comment (`bench_slam.cc:28`): it writes one
      row per processed scan, seed scans included.
- [ ] `mslam` flag: after `runner.run()` returns (the main thread is the SLAM
      thread), restore `SIG_DFL`, call `pipeline.finish()`, write. Today
      `main.cc` never calls `finish()`, so the last keyframe, and a loop it
      would close, are lost.
  - Caveats: a Reset requested just before the stop is not applied; the held
    scan is dropped; `finish()` re-sends the whole map to viewers;
    `docker stop` gives 10 s before SIGKILL. If killed, nothing is written:
    the recording is the source of truth and `bench_slam` reproduces it.
  - Live runs drop scans, so the reference path is: record, then
    `bench_slam`. In local mode there is no sensor server for
    `remote_recorder`; use `sensor_publisher` and remote mode.
- [ ] Tests:
  - `resolveTrajectory` unit: a synthetic two-keyframe graph with a known
    correction; an empty result gives the odom poses; the fallback for a
    keyframe not in the result.
  - `test_slam_pipeline` (synthetic scans): one row per back-end scan in both
    strategies; odometry rows equal the recorded `T_odom_scan` (seed rows are
    the identity); the 10th seed scan in keyframe 0 and the next scan in
    keyframe 1; Reset clears; synchronous and worker mode give identical rows
    after `finish()`.
  - `NeighborhoodLoopClosure` (reuse its replay): each keyframe's opening row
    equals `poses[k]` within 1e-9; the last row equals
    `mapFromOdom() * getTransform()` bit for bit.
  - `bench_slam` references unchanged.
- [ ] Measure the seams at keyframe boundaries on `neighboorhood`: at the
      first scan s of each keyframe,
      `se3Log((T_map(s−1)⁻¹ T_map(s)) · (T_odom(s−1)⁻¹ T_odom(s))⁻¹)`. Not
      the total correction: a correction rotation difference δθ moves a point
      at distance |p| from the map origin by δθ·|p|. Add SE(3) interpolation
      of the correction between keyframes only if the seams show against the
      map noise.

### Part B: dense reconstruction

- [ ] Baseline first, the "mslam model": a tool (or a `bench_slam` pass)
      reusing `ScanPlayer`, `deskewInto` and `writePlyPointCloud`. Per scan:
      rotation-only deskew to t_end, `T_map_scan`, drop misses `(0,0,0)`
      (they would draw a line along the trajectory) and near points, own
      intensity and range filters. This matches what the map and the loop
      verification saw.
  - Match rows to scans by recomputing t_end with the integer formula of
    `ImuScanSync.cc:32-38`, so a live export with dropped scans still matches;
    a scan without a row is skipped. Refuse repeated or backward stamps.
- [ ] Measure Δ, the translation lag: make `msim compare` interpolate the
      ground truth and sweep the time offset; on real data, the Deskew Step 0
      signature.
- [ ] Continuous variant, only once Δ is known:
  - rotation from the gyro between the scan poses, closed on both ends (the
    residual spread in the tangent space), with one hold convention chosen
    explicitly (Deskew item 3). Linear rotation interpolation is not enough:
    a 1 rad/s rate change within a scan gives α·T²/8 ≈ 6 mrad, 6 cm at 10 m
    [computed];
  - translation interpolated linearly with knots at t_end − Δ (needs rows
    k−1, k, k+1); no accelerometer double integration (a·T²/8 = 0.3 mm at
    1 m/s²);
  - gap rule: where scans are not contiguous (see above), fall back to the
    baseline for that scan;
  - keep it only if it beats the baseline on msim ground truth and on the
    plane thickness of opposite-direction passes.
- Expected quality [judgment]: about 2 cm indoors (Mid360 range noise; loop
  verification RMS 7–29 mm on `living_room_garden`), worse outdoors (54–74 mm
  RMS on the `neighboorhood` return). The translation lag alone (15–30 mm at
  walking speed) takes most of the 0.05 m of REQ-007 and REQ-009 until Deskew
  Step 1 or the continuous variant removes it.

### Stale documentation found

- AGENTS.md says `main.cc` requests a scan queue of 1; `main.cc:32` has 5
  (`SensorInput` itself keeps 1).
- `bench_slam.cc:28` says "one row per registered scan" (see Part A).
