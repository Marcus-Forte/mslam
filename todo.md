# TODO

- Map saving (dense and sparse). Dense, offline: `dense_cloud` (readme, "Dense
  point cloud from a trajectory").
- [x] Trajectory saving for offline dense reconstruction (2026-12-07:
  `bench_slam --tum`, `mslam -t`; see "Trajectory export" below)

## Deskew (2026-12-07)

A code review of `deskewInto` (`src/slam/Deskew.cc`), plus a second review of
that analysis. Tags: **[code]** read in the source, **[msensor]** read in the
driver at the pinned commit f3618da, **[computed]** from numpy models,
**[judgment]** opinion, **[measured]** run on the recordings or the simulator.

**Status (2026-12-08).**
- Implemented and measured: Step 0, Step 1 and the cheap Step 3 items. The
  translation deskew sits behind `preprocessor.deskew_translation`. Since
  2026-12-08 (the owner's decision) a config file turns it on by default
  whenever `deskew`, `imu` and `points_per_second` allow it; `false` keeps the
  rotation-only path. See the last item of Step 1.
- Step 1 meets every acceptance point below.
- Open:
  - Step 2 and the IMU time-offset sweep it depends on;
  - the msensor packet padding.
- The limitations below are the review as written. The plan's notes say what
  the measurements found.
- Figures: dev container, aarch64, GCC 16; `test/integration/mslam.jsonc`
  unless noted; one binary, switch off / on.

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

- [x] Baselines: `bench_slam --trajectory`, in odometry and pose_graph mode, on
      every recording in `test/data/` (`rooms` was removed in 1c0b5d0; the
      `rooms` references in AGENTS.md are stale).
      Done: odometry on all seven recordings, pose graph on `living_room_garden`
      and `neighboorhood` only.
- [x] Add the mean final-round point-to-plane RMS and the matched fraction per
      scan to `bench_slam`. Done:
      - the `registration:` line (`Slam::lastFit()`, `IcpWorkspace::fitAfter`);
      - the last two `--trajectory` columns.
- [x] Real-data signature: regress the high-frequency position residual
      (`x_k − (x_k−1 + x_k+1)/2`), the roll/pitch jitter and the first-round
      correction against smoothed speed. Skew predicts they grow with speed,
      are about 0 when static, and alternate from scan to scan.
      [measured] The residual grows with speed, and the translation deskew
      removes most of it:
      - at 1–1.5 m/s: 11.6 → 3.2 mm on `full-house`, 12.4 → 3.4 mm on
        `living-room-v2`;
      - above 1.5 m/s on `full-house-fast` it still grows (8.8 mm with the
        deskew).
      - Roll/pitch jitter: unchanged.
      - Alternation: not checked.
- [x] Simulator ground truth (macOS host): `two_rooms` with `--pattern rosette`
      and with the measured pattern. `msim compare` matches exact timestamps,
      so project the position error onto the ground-truth velocity rather than
      using a time offset.
      [measured] The projection and fit were a scratch script; `msim compare`
      is unchanged. Rotation-only:
      - measured pattern: 18.7 mm mean / 43.8 max position error, 18.2 of it
        along-track; fitted lag 26.3 ms; rotation 2.70 mrad;
      - rosette: 22.8 / 42.0 mm, lag 25.9 ms, rotation 3.73 mrad.
- [x] Time audit: histogram of the t0 gaps between scans (expected
      48.000 ms) and of points per scan, i.e. the packet-loss rate.
      [measured] `bench_slam`'s `scan timing:` line:
      - every scan of all seven recordings has 9600 points;
      - largest gap error 0.42 ms (`neighboorhood`), then 0.26 (`full-house-fast`),
        0.24 (`living-room-v2`), 0.20 (`full-house`), 0.14 (`outside`),
        0.06 (`living_room_garden`), 0.02 (`outdside2`);
      - gaps more than 0.1 ms off: 53 on `living-room-v2`, 31 on `full-house`,
        28 on `full-house-fast`, 6 on `outside`, 3 on `neighboorhood`, 0 on
        the others;
      - no gap reaches one packet (0.48 ms), so no packet loss is seen.
- [ ] Optional: an IMU time-offset sweep (−5 to +5 ms) on walking recordings.
      It decides item 3. Not done.
- **Go/no-go for Step 1:** an error that grows with speed in the real-data
  signature or in the simulator. **Go** (both, see above).

**Step 1: translation and bias deskew** (items 1, 2, 8, 9), behind a
`preprocessor.deskew_translation` switch, default off until accepted.

- [x] `DeskewMotion{gyro_bias, velocity_end_body, valid}`, built in
      `SlamPipeline::processScan` from `slam_.state()`. After Predict has run
      through the window and the split, that state is the IMU prediction at
      t_end, the same in live and replay.
  - Mark it invalid after seed scans, a reset, a LiDAR-only scan, or with
    imu off. Clamp |v| and count the clamps.
  - Take only velocity and bias from the state. Keep the deskew's own SO(3)
    integration so the Euler singularity does not leak in.
  - Done as `DeskewMotion{gyro_bias, velocity_end_body, translate}`
    (`SlamPipeline::makeDeskewMotion()`).
  - The IMU off case is refused by the config (`validateDeskewTranslation()`).
  - |v| is limited to 20 m/s (`kMaxDeskewSpeed`, an arbitrary bound) and
    counted.
- [x] `deskewInto`:
  - subtract the bias;
  - `q_i = (R_endᵀ R_i)·p_i − v_body_end·τ_i`;
  - leave misses at `(0,0,0)`;
  - integer time offsets.
  - Done as a new `deskewSelected()` (`Deskew.hh`). `deskewInto` is unchanged
    apart from its logging, so the switch-off path stays bit-identical.
  - Misses never reach it: they are dropped first.
- [x] Preprocessor: apply the range and miss filter to raw points first,
      carrying each point's index; the voxel filter then runs with its range
      test off. This is required: once translated, misses become ghost points
      and carrier/operator points escape the filter. Done as `selectRawPoints()`.
      [measured] About 73 % of the raw points survive it.
- [x] Config key validation in `JsonConfig` and its tests; fix the stale
      comments and `docs/arch.md` (its "Deskew" section).
- [x] Tests (`test_deskew`, `test_preprocessor`, `test_slam_pipeline`,
      `test_json_config`; integration suite `SlamIntegrationDeskewTranslation`,
      renamed `SlamIntegrationRotationOnlyDeskew` when the default flipped):
  - a translating, yawing sensor gives deskewed points equal to the landmark in
    the t_end frame;
  - a gyro reading equal to the bias leaves the points unchanged;
  - misses stay at the origin;
  - the range filter uses raw distances;
  - the pipeline's deskew velocity equals the predicted state;
  - switch off is bit-identical to today;
  - update the memo reference test and `ProcessDeskewsBeforeFiltering`.
- [x] Validation:
  - `ctest --preset gcc`;
  - `gcc-integration` with the switch on (0.1 m gate, 4-thread bit-identity,
    live == sync);
  - `bench_threads.py`;
  - an interleaved on/off A/B with one binary on all recordings, in modes A
    and B;
  - simulator ground truth.
  - Done, with three gaps:
    - `bench_threads.py` was not run. The suite's 4-thread test covers
      thread bit-identity.
    - The seven-recording A/B is single runs. Only `living_room_garden`,
      `living-room-v2` and `full-house-fast` also have minima of 3 interleaved
      runs.
    - Mode B was run on `living_room_garden`, `full-house` and
      `full-house-fast` only.
  - Switch off: on all seven recordings and both simulator runs, every
    `--trajectory` row (pose, velocity, biases, first-round correction) equals
    the pre-change binary's exactly.
- **Acceptance** [judgment] — all met [measured]:
  - simulator mean position error ≤ 1/3 of the baseline, rotation error not
    worse;
    - measured pattern 18.7 → 2.3 mm (max 43.8 → 22.9), fitted lag
      26.3 → 0.0 ms, rotation 2.70 → 0.45 mrad;
    - rosette 22.8 → 0.9 mm (max 42.0 → 4.1), rotation 3.73 → 0.79 mrad.
  - first-round translation correction and speed-related jitter lower on the
    walking recordings, and none worse beyond noise;
    - first round in mm, lower on all seven: `living_room_garden`
      9.0 → 4.5, `living-room-v2` 13.1 → 5.4, `full-house` 13.7 → 5.5,
      `full-house-fast` 17.1 → 9.4, `outside` 6.0 → 4.7, `outdside2`
      6.2 → 4.5, `neighboorhood` 4.1 → 3.3;
    - final RMS also lower on all seven (`full-house-fast` 15.5 → 12.4 mm);
    - jitter as in Step 0.
    - `full-house` ends 0.270 → 0.013 m from its start; whether that
      recording loops is not known.
  - `living_room_garden` still < 0.1 m from the origin;
    - 0.0446 m (pose `0.044527819 -0.000733203 0.001518596 -0.003633488
      0.002219126 0.487132320`).
  - pose graph: no fewer accepted loops and lower RMS ranges; on `neighboorhood`,
    check whether the default `loop_max_rms` 0.05 now closes the loop;
    - `living_room_garden`: 32 of 32 → 31 of 31. One candidate fewer is
      attempted, so no loop is rejected. RMS 10.7/13.8/36.4 → 9.2/12.5/35.5 mm.
    - `neighboorhood`, 0.08 gate: 48 of 48 both, RMS 21.4/32.1/70.3 →
      21.9/30.6/68.3 mm.
    - `neighboorhood`, default 0.05: **off 11 of 48**, all keyframe gaps 10–14,
      so no revisit is closed and the map pose stays at the odometry's.
      **On 45 of 48**, gaps 344–410, RMS 21.9/29.9/49.4 mm, map pose
      0.8976 m from the origin as with the 0.08 gate. So the translation skew
      was a cause of the failed outdoor verifications (limitation 1).
  - no new LiDAR-only scans; preprocess time not higher.
    - No LiDAR-only scans and no clamps.
    - Preprocess time on `living_room_garden` is about 4 % higher (minima
      267 → 277 ms): the selection pass, and memo misses on the gaps the
      dropped points leave.
    - On the six others it is lower, but that is from single runs.
    - The registration gets faster, and the total is lower everywhere.
- [x] Then flip the default, re-measure every reference in AGENTS.md, re-pin
      `NeighborhoodLoopClosure` and revisit its "correction > 0.5 m" assertion.
      The owner's decision. Re-pinning would also let the test use the default
      `loop_max_rms` 0.05 (see above).
  - Done 2026-12-08, on the owner's decision.
  - The rule (`JsonConfig`):
    - key absent: on exactly when `deskew`, `points_per_second` > 0 and `imu`,
      never an error (a config without the IMU loads as before);
    - `true`: validated as before;
    - `false`: the rotation-only path.
    - The struct default stays false, so configs built in code (the unit
      tests) keep the old path.
  - `config/mslam.jsonc` and `deployment/config/mslam.jsonc` set no key, so
    live runs translate. Only their comments changed.
  - [measured] A config without the key gives the explicit-on poses bit for
    bit. `living_room_garden` gives `0.044527819 -0.000733203 0.001518596
    -0.003633488 0.002219126 0.487132320` (live loop and 4 threads equal), and
    the pose graph gives 31 of 31 loops. `--deskew-translation off` still gives
    the old `0.043684327 ...`. The TUM header says `translation`.
  - Tests:
    - `SlamIntegration` runs the default and checks that 1118 of 1119 scans
      translate.
    - The translation suite became `SlamIntegrationRotationOnlyDeskew`
      (`mslam_rotation_only_deskew.jsonc` = `mslam.jsonc` plus `false`). It
      keeps the old path covered: origin gate, live and 4 threads bit for bit,
      no scan translated, and the default predicts better.
    - `NeighborhoodLoopClosure` runs at the default 0.05 gate: 45 of 48 accepted,
      first revisit at keyframe 366, correction 0.888 m (the 0.5 m assertion
      stays). It is re-pinned at map `-0.280246542 0.839715010 -0.148251595
      0.073334800 0.140536577 1.265739075`, 7.9 mm and 0.009 rad from the old
      0.08-gate pin.
    - 452 unit tests; integration 7.1 / 32.7 / 6.5 s.
  - [measured] Every reference was re-measured on 2026-12-08 and put in
    AGENTS.md, "Current references (2026-12-08, translation deskew on by
    default)". The older figures there are marked rotation-only.
    - All seven odometry poses equal the explicit-on poses above to the last
      digit.
    - The pose graph is unchanged from the explicit-on run.
    - `bench_threads.py` at 1, 4 and 0 threads: same pose, exit 0.
    - `dense_cloud` keeps the same counts.
    - `neighboorhood` seams now reach at most 29.5 mm (below).
    - Not re-measured: the x86-64 references and `register_scans` (it does
      not deskew).
- **Risks:**
  - A wrong velocity shears the scan: after a reset, in mode B (finite-difference
    velocity) and in degenerate geometry.
    - [measured] Mode B **diverges on `full-house` and `full-house-fast`
      with the switch OFF** (it ends 0.9 to 1.3 km from the start), so it is
      not caused by this change.
    - With the switch on, the 20 m/s clamp fires 262 / 248 times there and
      the run still diverges.
    - Mode B on `living_room_garden` is fine: first round 21.1 → 14.1 mm.
    - See "Found while implementing" below.
  - Velocity noise can feed back through the deskew; check v in `--trajectory`.
  - One full reference re-measure.
  - The lever arm is still ignored.

**Step 2: hold convention** (item 3), only if the time-offset sweep or the
simulator supports it. Not started: the sweep was not run, and the simulator's
gyro is the instantaneous body rate, so it cannot decide this.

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

- [x] Scan-timing counter (t0 gap against N / points_per_second) in
      `ImuSyncStats`, printed by `bench_slam`. Results: Step 0, time audit.
- [ ] msensor driver: compare each packet's timestamp with the previous one +
      0.48 ms and pad gaps with 96 misses, so that index = time still holds.
      Low priority: the audit finds no lost packet in the seven recordings.
- [x] `imu: false` with `deskew: true`: warn once, or use a constant-velocity
      fallback from the last relative motion. Done: one warning at startup,
      no fallback.
- [x] Move the per-scan deskew info log to debug, and turn the per-scan "no IMU
      samples" warning into a counter. Done:
      - the counter is `Preprocessor::Stats::scans_deskew_without_imu`, with
        one warning at the first such scan;
      - it is printed by `bench_slam` and written in the TUM header.
- Items 6 and 7 stay documented limitations unless an external IMU or a moving
  start is needed.

## Trajectory export for offline dense reconstruction (2026-12-07)

Export a loop-corrected trajectory, then rebuild a dense cloud from the raw
`.pbscan` with it. A second pass reviewed the design against the code and its
findings are folded in. Tags as in the Deskew section.

**Status (2026-12-07, later the same day).**
- Done: Part A, and Part B's baseline and its measurement of Δ.
- `dense_cloud` reads the TUM file. With `--deskew-translation` it removes the
  translation too, using the velocity of the trajectory's chord.
- The continuous variant is not built (see below).
- User docs: readme, "Trajectory export (TUM)" and "Dense point cloud from a
  trajectory".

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

- [x] Record per back-end scan: `{stamp_ns, T_odom_scan, keyframe_id}`.
      Done as `SlamPipeline::scanRecords()` (`ScanRecord`, `ScanTrajectory.hh`),
      as specified below.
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
- [x] `PoseGraphResult::poses_odom` (one per keyframe).
- [x] Pure `resolveTrajectory(records, result)` using the expression
      `(poses[k] * inverseRigid(poses_odom[k])) * T` of
      `PoseGraphBackend.cc:354-355` and `bench_slam.cc:214`, so the last row
      equals the printed map pose bit for bit once an optimization ran (before
      that, to rounding). Fallback as above.
      [measured] On `living_room_garden` and `neighboorhood` the last row
      equals the printed map pose.
- [x] TUM writer: 8 columns (`t x y z qx qy qz qw`; evo rejects more), t =
      t_end in seconds formatted from the integer ns, written once at the end
      (a later loop closure changes earlier rows). `#` header lines: t_end
      convention, `points_per_second`, strategy, config, deskew mode with the
      translation-lag caveat, keyframe and loop counts.
  - Refuse to export, or flag it in the header, where the stamp or the pose
    means something else: `points_per_second` 0 (stamp falls back to the
    header); deskew off, IMU off or no IMU sample in a scan (the pose is a
    scan average); LiDAR off (`bench_slam` would write 10 identity seed rows,
    live none).
  - Done (`TumTrajectory.hh`):
    - the header carries a stable token, `# deskew = translation |
      rotation-only | off`, which `dense_cloud` reads;
    - scans whose deskew found no IMU sample are counted in the header;
    - the export is refused for `points_per_second` 0 and for LiDAR off.
  - The reader takes the stamps as integer ns and refuses non-increasing
    stamps.
  - Not run through `evo`.
- [x] `bench_slam --poses <out.tum>` (name open), written after `finish()`.
      Fix the `--trajectory` doc comment (`bench_slam.cc:28`): it writes one
      row per processed scan, seed scans included.
      Done as `--tum <out.tum>`.
      The comment needed no fix: the CSV has NO seed rows (1119 rows for 1129
      scans on `living_room_garden`), which is what the comment says.
- [x] `mslam` flag: after `runner.run()` returns (the main thread is the SLAM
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
  - Done as `mslam -t <out.tum>`. It checks the path and the configuration at
    start.
  - Not run end to end (no live or `playback_publisher` session with
    `mslam -t` yet). It shares the resolve step and the writer with
    `bench_slam --tum`.
- [x] Tests:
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
  - Done in `test_trajectory_export` (19 tests), `SlamPipelineRecords.*` and
    `NeighborhoodLoopClosure.TheExportedTrajectoryMatchesTheGraph`.
- [x] Measure the seams at keyframe boundaries on `neighboorhood`: at the
      first scan s of each keyframe,
      `se3Log((T_map(s−1)⁻¹ T_map(s)) · (T_odom(s−1)⁻¹ T_odom(s))⁻¹)`. Not
      the total correction: a correction rotation difference δθ moves a point
      at distance |p| from the map origin by δθ·|p|. Add SE(3) interpolation
      of the correction between keyframes only if the seams show against the
      map noise.
      [measured] `bench_slam` prints a `seams:` line: count, then
      min / median / max of translation and of rotation.
      - `living_room_garden`: 74 seams, 0.35/1.16/7.30 mm, 0.11/0.61/9.77 mrad.
      - `neighboorhood`, 0.08 gate (the test config): 409 seams, 0.08/0.09/137.2
        mm, 0.03/0.08/8.75 mrad. The largest are at scan 3574 (about 171 s)
        and scan 459.
      - With translation deskew: 127.4 mm at the 0.08 gate, and only 29.5 mm at
        the default 0.05, where the loop now closes (Deskew, acceptance).
      - So the big seams come with the looser gate, probably from the poorer
        loops it accepts. The cause is not investigated.
      - Interpolation is not needed for the median seam (far below the map
        noise). It is not built.

### Part B: dense reconstruction

- [x] Baseline first, the "mslam model": a tool (or a `bench_slam` pass)
      reusing `ScanPlayer`, `deskewInto` and `writePlyPointCloud`. Per scan:
      rotation-only deskew to t_end, `T_map_scan`, drop misses `(0,0,0)`
      (they would draw a line along the trajectory) and near points, own
      intensity and range filters. This matches what the map and the loop
      verification saw.
  - Match rows to scans by recomputing t_end with the integer formula of
    `ImuScanSync.cc:32-38`, so a live export with dropped scans still matches;
    a scan without a row is skipped. Refuse repeated or backward stamps.
  - Done: `dense_cloud` (readme).
    - It reads the CSV (keyed by header stamp) or the TUM file (keyed by
      t_end). For TUM: exact match first, else the nearest unused row within
      `--max-time-diff`, and a row serves one scan.
    - Misses are never written, in any mode.
    - With `--deskew-translation on` it runs the online translation path,
      using the trajectory's chord velocity
      `R_kᵀ (p_k − p_{k−1}) / (t_k − t_{k−1})` (exact at constant velocity).
      Rotation only across a gap, and the gyro bias is zero.
    - It warns when the trajectory's header names another deskew mode.
    - The PLY is streamed, never held in memory.
  - [measured] The pipeline is reproduced exactly: every point of the
    `--save-map` map is within 2 µm of the dense cloud.
  - [measured] Plane thickness (`test/plane_thickness.py`; median / p90 mm,
    each cloud built in its trajectory's mode). Simulator `two_rooms`:
    - ground-truth poses, translation deskew: 0.04 / 0.07;
    - ground-truth poses, rotation only: 6.26 / 11.00;
    - SLAM trajectory, translation: 0.20 / 0.73;
    - SLAM trajectory, rotation only: 0.87 / 3.80.
  - Real data:
    - `full-house-fast`, on the 7305 patches planar in all three clouds:
      5.37 / 7.12 translation against 6.51 / 9.26 rotation only. A translation
      trajectory built without the offline translation gives 11.75 / 14.32
      (the mode warning).
    - `living_room_garden` (pose graph): 4.67 / 7.22 against 4.38 / 8.90. The
      median patch sits at the sensor's noise.
- [x] Measure Δ, the translation lag: make `msim compare` interpolate the
      ground truth and sweep the time offset; on real data, the Deskew Step 0
      signature.
      [measured] Δ was fitted as the along-track error over the ground-truth
      speed, with a scratch script; `msim compare` is unchanged.
      - Rotation-only deskew: 26.3 ms (measured pattern) and 25.9 ms
        (rosette).
      - With the translation deskew: 0.0 and 0.2 ms.
- [ ] Continuous variant, only once Δ is known:
  - **Not built, and not needed now** [measured, judgment]:
    - with the translation deskew Δ is about 0;
    - ground-truth poses give 0.04 mm thick walls through the current
      per-scan model, against 0.20 mm with the SLAM's own poses.
    - So the remaining error is in the poses, not in the deskew model.
    - Build it only if a recording shows otherwise. The plane-thickness test
      of opposite-direction passes is what would show it.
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
  [measured] With Step 1 on:
  - the simulator's position error is 2.3 mm mean (measured pattern), and
    the lag is gone;
  - the `neighboorhood` return verifies at 21.9–49.4 mm RMS, so it closes at
    the default 0.05 m gate;
  - real walls are 4.7–5.4 mm thick at the median (`living_room_garden`,
    `full-house-fast`).
  These are not checked against REQ-007 / REQ-009 themselves.

### Stale documentation found

- [x] AGENTS.md says `main.cc` requests a scan queue of 1; `main.cc:32` has 5
  (`SensorInput` itself keeps 1).
  - AGENTS.md and `docs/arch.md` now say 5.
  - Still open for the owner: the value or the comment. The comment above
    `k_remote_scan_queue` argues for 1 (a deeper queue is discarded on
    arrival), but the value became 5 in 8a27792 with no reason given.
- [x] `bench_slam.cc:28` says "one row per registered scan" (see Part A).
  It is right: seed scans have no row.
- [x] The `rooms` references in AGENTS.md: the recordings section now lists
  the seven recordings, and marks `rooms` as removed in 1c0b5d0 (its
  figures are history).

### Found while implementing (2026-12-07)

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
