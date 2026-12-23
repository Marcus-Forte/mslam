# Backlog

Open work only, checked against the code on 2026-12-23. Finished work and its
measurements are in `docs/engineering_notes.md` (confidence, IMU extrinsic,
camera, deskew, trajectory export) and `docs/localization_history.md`; more
known limits are in `AGENTS.md`, "Known open issues".

Tags: **[code]** read in the source, **[computed]** derived, **[judgment]**
opinion.

## Features

- [ ] Parameter server: services to get and set parameters, with an option to
  store them persistently. Not started.
- [ ] Wheel odometry in the optimization, as a new residual group beside
  `lidar` / `imu` (`docs/arch.md` "Confidence", "Adding a sensor"). Not
  started.
- [ ] GNSS in the optimization, as a new residual group; decide how it enters
  the pose graph. Not started.
- [ ] Confidence: user-assigned weights, calibration, adaptive weights
  ([below](#per-sensor-confidence-and-pose-covariance)).
- [ ] IMU extrinsic: carry it with the recordings, simulate it, time offset
  ([below](#lidarimu-extrinsics-mid360)).
- [ ] Camera: intrinsics and mounting pose, on-board camera, loop closure
  ([below](#camera)).

## Open issues

### Control and reset

- Start, Stop and Reset return OK silently when no control is attached
  (`SlamServer.cc`), and `main.cc` starts the server before `setControl`. Left
  on purpose when `SetPose` and `SetMode` were added; those two return
  UNAVAILABLE in that case.
- `Slam::ResetImuPreintegration()` resets the preintegrator with
  `previous_state_`'s biases, which `ResetPose()` never clears. After a Reset,
  the first window integrates with stale biases.
- `GetCorrespondences` has a server handler and the viewer subscribes to it,
  but nothing calls `SlamServer::updateCorrespondences`, so it never sends.
  Publish it or remove it.
- `SlamPipeline::initScan` rebuilds the map's full point copy on every seed
  scan, only to log its size (at info level, the default).
- The `GetMap` limit is given as about 300,000 points in the readme and about
  250k in `docs/engineering_notes.md`; not re-measured.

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
- Moving people and vehicles in msim (time-aware ray caster).
- Not checked: the simulator's camera on Linux (`MUJOCO_GL` egl / osmesa).

## Per-sensor confidence and pose covariance

Computing and exposing the confidence (MSLAM-REQ-007.1 and 007.2; Steps 0 and 1)
is done: log, `bench_slam`, `GetStatus` and the viewer. Model, formulas and
symbols: `docs/arch.md`, "Confidence"; measurements:
`docs/engineering_notes.md`, "Confidence". Until Step 3 the covariance is
optimistic and must not be presented as calibrated.

### Step 2: user-assigned confidence (opt-in; changes poses only when set)

- [ ] A config block (names open):

  ```jsonc
  "confidence": {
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
- [ ] `JsonConfig` rejects non-finite or non-positive values; add tests in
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
- [ ] Camera loop closure: the camera proposes a candidate and a relative pose,
  the LiDAR verification of `LoopCloser` accepts it. First with AprilTags on the
  columns, then with image features.
